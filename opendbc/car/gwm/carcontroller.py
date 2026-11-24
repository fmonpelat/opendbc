import numpy as np
from opendbc.can.packer import CANPacker
from opendbc.car import Bus, DT_CTRL, structs
from opendbc.car.lateral import apply_meas_steer_torque_limits
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.gwm import gwmcan
from opendbc.car.gwm.values import CAR, CarControllerParams

LongCtrlState = structs.CarControl.Actuators.LongControlState

MAX_USER_TORQUE = 100  # 1.0 Nm


class JolionGasBrake:
  """Gas and brake arbitration copied from the stock ACC, which never jumps between them: the gas fades out, nothing is
  requested for ~0.24 s and then the brake starts (135 of 135 transitions in 30 routes). The stock idle value (GAS_CMD -192)
  is outside the panda limits, so the pause sends GAS_CMD 0. A firm brake request skips the pause, and so does leaving a
  stop, where the brake is only holding the car."""
  GAS, NEUTRAL, BRAKE = range(3)

  def __init__(self):
    self.state = self.NEUTRAL
    self.gas = 0.
    self.neutral_time = CarControllerParams.JOLION_NEUTRAL_TIME
    self.frame_last = None

  @staticmethod
  def gas_from_accel(accel, v_ego):
    P = CarControllerParams
    gas_at_speed = [np.interp(v_ego, P.JOLION_GAS_SPEED_BP, column) for column in zip(*P.JOLION_GAS_V, strict=True)]
    return float(np.interp(accel, P.JOLION_GAS_ACCEL_BP, gas_at_speed))

  def update(self, accel, v_ego, active, stopping, frame):
    """Returns the brake accel (<= 0, m/s^2) and GAS_CMD to send."""
    P = CarControllerParams
    dt = (frame - self.frame_last) * DT_CTRL if self.frame_last is not None else 0.
    self.frame_last = frame

    if not active:
      self.state, self.gas, self.neutral_time = self.NEUTRAL, 0., P.JOLION_NEUTRAL_TIME
      return 0., 0.

    if accel < P.JOLION_BRAKE_NOW or (stopping and accel < 0):
      self.state, self.gas = self.BRAKE, 0.
    elif self.state == self.BRAKE and accel >= P.JOLION_BRAKE_EXIT:
      launching = v_ego < P.JOLION_LAUNCH_SPEED
      self.state, self.neutral_time = self.NEUTRAL, P.JOLION_NEUTRAL_TIME if launching else 0.
      if launching and accel > P.JOLION_GAS_ENTER and not stopping:
        self.state = self.GAS
    elif self.state == self.NEUTRAL:
      self.neutral_time += dt
      if self.neutral_time >= P.JOLION_NEUTRAL_TIME:
        if accel > P.JOLION_GAS_ENTER and not stopping:
          self.state = self.GAS
        elif accel < P.JOLION_BRAKE_ENTER:
          self.state = self.BRAKE

    fading = stopping or accel < P.JOLION_GAS_EXIT
    target = self.gas_from_accel(accel, v_ego) if self.state == self.GAS and not fading else 0.
    self.gas = float(np.clip(target, self.gas - P.JOLION_GAS_RATE_DOWN * dt, self.gas + P.JOLION_GAS_RATE_UP * dt))
    if self.state == self.GAS and fading and self.gas <= 0.:
      self.state, self.neutral_time = self.NEUTRAL, 0.

    return (min(accel, 0.) if self.state == self.BRAKE else 0.), self.gas


class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP, CP_SP):
    super().__init__(dbc_names, CP, CP_SP)
    self.params = CarControllerParams(self.CP)
    self.packer = CANPacker(dbc_names[Bus.main])
    self.apply_torque_last = 0
    self.steer_req_last = False
    self.eps_counter_last = None
    self.CAN = gwmcan.CanBus(CP)
    self.accel = 0.0
    self.gas_brake = JolionGasBrake()

  def update(self, CC, CC_SP, CS, now_nanos):
    can_sends = []
    actuators = CC.actuators
    lat_active = CC.latActive and abs(CS.out.steeringTorque) < MAX_USER_TORQUE

    # Increment counter so cancel is prioritized even without openpilot longitudinal
    if CC.cruiseControl.cancel:
      counter = (CS.steer_and_ap_stalk_msg['COUNTER'] + 1) % 16
      can_sends.append(gwmcan.create_buttons_command(
        self.packer,
        self.CAN,
        counter,
        CS.steer_and_ap_stalk_msg,
        cancel_command=True,
      ))

    if self.frame % 2 == 0: # 50 Hz
      # Steer command
      new_torque = int(round(actuators.torque * self.params.STEER_MAX))
      apply_torque = apply_meas_steer_torque_limits(new_torque, self.apply_torque_last, CS.out.steeringTorqueEps, self.params)
      # Prevent sending the same 'apply_torque = 1' torque repeatedly, as it can cause EPS faults.
      if abs(apply_torque) == 1:
        apply_torque = apply_torque * 2
      if not lat_active:
        apply_torque = 0
      can_sends.append(gwmcan.create_steer_command(
        self.packer,
        self.CAN,
        camera_stock_values=CS.camera_stock_values,
        steer=apply_torque,
        steer_req=lat_active,
      ))
      self.apply_torque_last = apply_torque
      self.steer_req_last = lat_active

    # EPS feedback to the camera with a simulated driver torque, to satisfy the camera's steer nudge requests.
    # Jolion: mirror each EPS frame once (new COUNTER). The EPS stops sending 0x162 for ~120 ms every ~655 s; on a fixed
    # 50 Hz tick we kept resending its last frame with the same COUNTER and, with lane assist enabled, the camera raised
    # LSS fault (stock, the camera only sees the silence and tolerates it)
    if self.CP.carFingerprint == CAR.GWM_HAVAL_JOLION_HEV:
      send_wheel_touch = CS.eps_stock_values["COUNTER"] != self.eps_counter_last
    else:
      send_wheel_touch = self.frame % 2 == 0
    if send_wheel_touch:
      self.eps_counter_last = CS.eps_stock_values["COUNTER"]
      ea_simulated_torque = float(np.clip(self.apply_torque_last * 2, -self.params.STEER_MAX, self.params.STEER_MAX))
      if abs(CS.out.steeringTorque) > abs(ea_simulated_torque):
        ea_simulated_torque = CS.out.steeringTorque
      can_sends.append(gwmcan.create_wheel_touch(
        self.packer,
        self.CAN,
        eps_stock_values=CS.eps_stock_values,
        ea_simulated_torque=ea_simulated_torque,
      ))

      # Longitudinal control
      if self.CP.openpilotLongitudinalControl:
        standstill = actuators.longControlState == LongCtrlState.stopping
        self.accel = float(np.clip(actuators.accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX))
        if self.CP.carFingerprint == CAR.GWM_HAVAL_JOLION_HEV:
          brake_accel, gas = self.gas_brake.update(self.accel, CS.out.vEgo, CC.longActive, standstill, self.frame)
          accel = brake_accel / abs(CarControllerParams.ACCEL_MIN)
        else:
          if self.accel < 0:
            accel = - abs(self.accel / CarControllerParams.ACCEL_MIN)
          else:
            accel = self.accel / CarControllerParams.ACCEL_MAX
          gas = float(np.interp(accel, *CarControllerParams.GAS_LOOKUP_DEFAULT))
        can_sends.append(gwmcan.create_longitudinal_command(
          self.packer,
          self.CAN,
          longitudinal_stock_values=CS.longitudinal_stock_values,
          accel=accel,
          gas=gas,
          active=CC.longActive,
          standstill=standstill,
          brake_mode_flags=self.CP.carFingerprint == CAR.GWM_HAVAL_JOLION_HEV,
        ))

    if self.frame % 5 == 0: # 20 Hz
      # HUD updates
      can_sends.append(gwmcan.create_hud_command(
        self.packer,
        self.CAN,
        hud_stock_values=CS.hud_stock_values,
        steer_required=CC.latActive,
      ))

    new_actuators = actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / self.params.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last
    new_actuators.accel = self.accel

    self.frame += 1
    return new_actuators, can_sends
