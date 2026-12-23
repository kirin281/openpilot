import numpy as np
import time
from opendbc.can.packer import CANPacker
from opendbc.car import Bus, apply_driver_steer_torque_limits, structs
from opendbc.car.interfaces import CarControllerBase
from opendbc.car.byd import bydcan
from opendbc.car.byd.values import CarControllerParams
from opendbc.car.byd.tuning import Tuning

VisualAlert = structs.CarControl.HUDControl.VisualAlert
ButtonType = structs.CarState.ButtonEvent.Type
LongCtrlState = structs.CarControl.Actuators.LongControlState

class CarController(CarControllerBase):
  def __init__(self, dbc_names, CP):
    super().__init__(dbc_names, CP)

    self.packer = CANPacker(dbc_names[Bus.pt])
    self.frame = 0
    self.last_steer_frame = 0
    self.last_acc_frame = 0

    self.apply_torque_last = 0

    self.mpc_lkas_counter = 0
    self.mpc_acc_counter = 0
    self.eps_fake318_counter = 0

    self.lkas_req_prepare = 0
    self.lkas_active = 0
    self.lat_safeoff = 0
    # HANDSOFF (hands-off EPS protection): track sustained hands-off + wheel motion
    self.handsoff_angle_cnt = 0
    self.handsoff_last_exit = 0.0

    self.steer_softstart_limit = 0
    self.steerRateLimActive = False
    self.steerRateLim = 1.0

    self.first_start = True
    self.rfss = 0 # resume from stand still
    self.sss = 0 #stand still state

    self.apply_accel_last = 0

  def update(self, CC, CS, now_nanos):
    can_sends = []

    # 横向控制部分 - 保持原有逻辑
    if (self.frame - self.last_steer_frame) >= CarControllerParams.STEER_STEP:
      if self.first_start:
        self.mpc_lkas_counter = int(CS.acc_mpc_state_counter + 1) & 0xF
        self.mpc_acc_counter = int(CS.acc_cmd_counter + 1) & 0xF
        self.eps_fake318_counter = int(CS.eps_state_counter + 1) & 0xF
        self.first_start = False

      apply_torque = 0

      if CC.latActive:
        # EPS 故障应急撤离（route 18a vs 18b 对照实证）：
        #   18b t=500.76s EPS 自发 P=1+err=3 时 op Act=0/Out=0 → 未升级，err 自行恢复
        #   18a t=241.42s EPS P=1+err=3 时 op Act=1/Out=-18→+40 → 500ms 后锁存 err=4
        # 唯一区别就是 op 有没有在输出扭矩。所以一旦 EPS 报任何故障码（Temporary 由
        # SteerErrorCode/SteerWarning 去抖置位，Permanent 由 TorqueFailed 置位），
        # 必须**当帧**就发出 Act=0 + ReqPrepare=0 + 扭矩 0，不做斜坡、不重试申请。
        # 斜坡（STEER_DELTA_DOWN=10）从 260 撤到 0 要 26 帧=520ms，已经超过 err=4 的窗口。
        # 实测 18b 里 op 完全未参与时 err=3 从不升级，说明"零输出"就是安全态。
        # ⚠ CS 是接口内部的 CarState（byd/carstate.py:26），字段名是 eps_steer_error /
        # eps_warning / eps_torque_failed；steerFaultTemporary/Permanent 是返给 upper 的
        # ret.* 字段，CS 上没有 → 2026-11-08 写成 CS.steerFaultTemporary 导致
        # AttributeError → card 崩溃（route 194/195 实测）。
        if CS.eps_steer_error or CS.eps_warning or CS.eps_torque_failed:
          self.lkas_active = 0
          self.lkas_req_prepare = 0   # 完全退出：不申请，避免被 EPS 当成"还在争"
          self.steer_softstart_limit = 0
          self.steerRateLimActive = False
          self.steerRateLim = 1.0
          self.lat_safeoff = 0
          self.apply_torque_last = 0
          apply_torque = 0
        elif self.lkas_active:
          steer_desire = CC.actuators.torque

          if CarControllerParams.USE_STEERING_SPEED_LIMITER:
            # rate limit based on vehicle SPEED (m/s), not acceleration
            rate_limit = np.interp(CS.out.vEgo, [8.3, 27.8], [132, 64])
            delta_rate = CS.steeringRateDegAbs - rate_limit

            if delta_rate < 0:
              self.steerRateLim -= 0.005 * delta_rate
              if delta_rate < -0.05:
                self.steerRateLimActive = False
              if self.steerRateLim > 1.0:
                self.steerRateLim = 1.0
                self.steerRateLimActive = False
            else:
              if self.steerRateLimActive:
                self.steerRateLim -= 0.005 * delta_rate
              else:
                self.steerRateLim = steer_desire
                self.steerRateLimActive = True
              if self.steerRateLim < 0:
                self.steerRateLim = 0

            new_steer_pu = np.clip(steer_desire, -self.steerRateLim, self.steerRateLim)
          else:
            new_steer_pu = steer_desire

          new_steer = int(round(new_steer_pu * CarControllerParams.STEER_MAX))

          if self.steer_softstart_limit < CarControllerParams.STEER_MAX:
            self.steer_softstart_limit = self.steer_softstart_limit + CarControllerParams.STEER_SOFTSTART_STEP
            new_steer = np.clip(new_steer, -self.steer_softstart_limit, self.steer_softstart_limit)

          new_steer = int(np.clip(new_steer, -CarControllerParams.CURVE_TORQUE_CAP, CarControllerParams.CURVE_TORQUE_CAP))
          
          if abs(CS.out.steeringAngleDeg) > CarControllerParams.CURVE_ANGLE_THRESHOLD:
            self.in_curve = True
          elif abs(CS.out.steeringAngleDeg) < CarControllerParams.CURVE_EXIT_ANGLE:
            self.in_curve = False
          
          if self.in_curve:
            apply_torque = apply_driver_steer_torque_limits(new_steer, self.apply_torque_last,
                                                          CS.out.steeringTorque, CarControllerParams)
          else:
            # 直线：收紧输出斜率（±4/-6 每帧）削平 0.8-1.3Hz 输出振荡（防 EPS err=3）
            step_up = CarControllerParams.STEER_DELTA_UP_STRAIGHT
            step_down = CarControllerParams.STEER_DELTA_DOWN_STRAIGHT
            last = self.apply_torque_last
            if last >= 0:
              new_steer = int(np.clip(new_steer, max(last - step_down, -CarControllerParams.STEER_MAX),
                                      last + step_up))
            else:
              new_steer = int(np.clip(new_steer, last - step_up,
                                      min(last + step_down, CarControllerParams.STEER_MAX)))
            apply_torque = apply_driver_steer_torque_limits(new_steer, self.apply_torque_last,
                                                            CS.out.steeringTorque, CarControllerParams)
        else:
          if CS.lkas_prepared:
            self.lkas_active = 1.0
            self.steerRateLimActive = False
            self.steerRateLim = 1.0
            self.lkas_req_prepare = 0
            self.steer_softstart_limit = 0
            self.lat_safeoff = 1
          else:
            self.lkas_req_prepare = 1

      elif self.lat_safeoff:
        if self.apply_torque_last == 0:
          self.lat_safeoff = 0
        apply_torque = apply_driver_steer_torque_limits(0, self.apply_torque_last,
                                                          CS.out.steeringTorque, CarControllerParams)
      else:
        self.lkas_req_prepare = 0
        self.steerRateLimActive = False
        self.steerRateLim = 1.0
        self.lkas_active = 0
        self.steer_softstart_limit = 0

      self.apply_torque_last = apply_torque

      self.mpc_lkas_counter = int(self.mpc_lkas_counter + 1) & 0xF
      self.eps_fake318_counter = int(self.eps_fake318_counter + 1) & 0xF
      self.last_steer_frame = self.frame

      can_sends.append(bydcan.create_steering_control(self.packer, self.CP, CS.cam_lkas,
          self.apply_torque_last, self.lkas_req_prepare, self.lkas_active, CC.hudControl, self.mpc_lkas_counter))

      can_sends.append(bydcan.create_fake_318(self.packer, self.CP, CS.esc_eps,
                                              CS.mpc_laks_output, CS.mpc_laks_reqprepare, self.lkas_active,
                                              True, self.eps_fake318_counter))

    # 纵向控制部分 - 信任MPC输出，只做安全限制
    if (self.frame + 1 - self.last_acc_frame) >= CarControllerParams.ACC_STEP:

      mpc_target_accel = CC.actuators.accel

      if CC.longActive:
        stopping = CC.actuators.longControlState == LongCtrlState.stopping
        starting = CC.actuators.longControlState == LongCtrlState.starting
        running = CC.actuators.longControlState == LongCtrlState.pid

        # 官方逻辑: 直接信任 MPC 输出的目标加速度
        scaled_accel = mpc_target_accel

        # 平滑处理 - 防止加速度突变
        if hasattr(self, 'last_final_accel'):
            # 检测MPC的极端跳跃
            if hasattr(self, 'last_mpc_accel'):
                mpc_change = abs(mpc_target_accel - self.last_mpc_accel)
                accel_change_limit = 0.1 if mpc_change > 2.0 else 0.2
            else:
                accel_change_limit = 0.25

            accel_diff = scaled_accel - self.last_final_accel
            if abs(accel_diff) > accel_change_limit:
                scaled_accel = self.last_final_accel + np.sign(accel_diff) * accel_change_limit

        self.last_mpc_accel = mpc_target_accel
        final_accel = np.clip(scaled_accel, CarControllerParams.ACCEL_MIN, CarControllerParams.ACCEL_MAX)
        self.last_final_accel = final_accel

        # 停车状态逻辑
        if stopping and final_accel < -0.1:
          self.rfss = 0
          self.sss = CS.out.standstill
        elif starting and final_accel > 0.1 and CS.out.vEgo < 0.8:
          self.rfss = CS.out.standstill
          self.sss = 0
        elif running:
          self.rfss = 0
          self.sss = 0
      else:
        final_accel = 0
        scaled_accel = 0
        self.sss = 0
        self.rfss = 0

      self.mpc_acc_counter = int(self.mpc_acc_counter + 1) & 0xF

      # 发送控制命令
      can_sends.append(bydcan.acc_cmd(self.packer, self.CP, CS.cam_acc,
                                     getattr(CS, 'mrr_leading_dist', 199),
                                     final_accel, self.rfss, self.sss, CC.longActive,))

      self.apply_accel_last = final_accel
      self.last_acc_frame = self.frame + 1

    new_actuators = CC.actuators.as_builder()
    new_actuators.torque = self.apply_torque_last / CarControllerParams.STEER_MAX
    new_actuators.torqueOutputCan = self.apply_torque_last
    new_actuators.accel = float(self.apply_accel_last)
    new_actuators.steeringAngleDeg = float(CS.out.steeringAngleDeg)

    self.frame += 1
    return new_actuators, can_sends
