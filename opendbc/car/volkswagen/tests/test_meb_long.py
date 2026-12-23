from types import SimpleNamespace

from opendbc.car import structs
from opendbc.car.volkswagen import mebcan
from opendbc.car.volkswagen.values import CAR, CarControllerParams
from opendbc.car.volkswagen.interface import CarInterface

LongCtrlState = structs.CarControl.Actuators.LongControlState


def make_cs(v_ego=0., esp_hold=False, gas=False, faulted=False, inhibit=False):
  out = SimpleNamespace(vEgo=v_ego, gasPressed=gas, accFaulted=faulted, cruiseState=SimpleNamespace(available=True))
  return SimpleNamespace(out=out, esp_hold_confirmation=esp_hold, long_control_inhibit=inhibit)


def make_cc(enabled=True, lcs=LongCtrlState.pid, override=False):
  return SimpleNamespace(enabled=enabled, actuators=SimpleNamespace(longControlState=lcs),
                         cruiseControl=SimpleNamespace(override=override))


class TestMebLong:
  def setup_method(self):
    CP = CarInterface.get_non_essential_params(CAR.VOLKSWAGEN_ID4_MK1)
    self.CCP = CarControllerParams(CP)
    self.sm = mebcan.MebLongStateMachine(CP, self.CCP)

  def test_hold_then_release(self):
    # held at a stop
    accel, status, hold, stopping, starting = self.sm.update(make_cs(esp_hold=True), make_cc(lcs=LongCtrlState.stopping), -0.5)
    assert hold == mebcan.ACC_HMS_HOLD and stopping and not starting
    assert accel == self.CCP.ACCEL_INACTIVE and status == mebcan.ACC_CTRL_ACTIVE

    # tiny accel doesn't unlatch the hold
    _, _, hold, _, starting = self.sm.update(make_cs(esp_hold=True), make_cc(), 0.1)
    assert hold == mebcan.ACC_HMS_HOLD and not starting

    # held long enough at the standstill
    for _ in range(self.CCP.HOLD_CONFIRM_STEPS):
      self.sm.update(make_cs(esp_hold=True), make_cc(lcs=LongCtrlState.stopping), -0.5)

    # the planner wants to go: drive-off, sustained after the car drops its hold confirmation
    _, _, hold, _, starting = self.sm.update(make_cs(esp_hold=True), make_cc(), 0.8)
    assert hold == mebcan.ACC_HMS_RELEASE and starting
    _, _, hold, _, starting = self.sm.update(make_cs(v_ego=0.1), make_cc(), 0.8)
    assert hold == mebcan.ACC_HMS_RELEASE and starting

    # moving: the release goes through the ramp up to HOLD_RELEASE_SPEED
    _, _, hold, _, starting = self.sm.update(make_cs(v_ego=0.5), make_cc(), 0.8)
    assert hold == mebcan.ACC_HMS_RAMP_RELEASE and not starting
    _, _, hold, _, _ = self.sm.update(make_cs(v_ego=self.CCP.HOLD_RELEASE_SPEED + 0.1), make_cc(), 0.8)
    assert hold == mebcan.ACC_HMS_NO_REQUEST

  def test_hold_confirmed_before_release(self):
    # 2026-12-23 18:46:20: the lead leaves just before the full stop, pid takes over while the car still rolls
    _, _, hold, _, _ = self.sm.update(make_cs(v_ego=0.2), make_cc(lcs=LongCtrlState.stopping), -0.5)
    assert hold == mebcan.ACC_HMS_HOLD
    for _ in range(20):
      _, _, hold, _, starting = self.sm.update(make_cs(v_ego=0.05), make_cc(), 0.3)
      assert hold == mebcan.ACC_HMS_RAMP_RELEASE and not starting

    # standing: HALTEN first, as at every other full stop, then the drive-off
    for _ in range(self.CCP.HOLD_CONFIRM_STEPS):
      accel, _, hold, _, starting = self.sm.update(make_cs(esp_hold=True), make_cc(), 0.5)
      assert hold == mebcan.ACC_HMS_HOLD and not starting and accel == self.CCP.ACCEL_INACTIVE
    accel, _, hold, _, starting = self.sm.update(make_cs(esp_hold=True), make_cc(), 0.5)
    assert hold == mebcan.ACC_HMS_RELEASE and starting and accel == 0.5

  def test_release_retried_when_the_car_stays(self):
    holds = [self.sm.update(make_cs(esp_hold=True), make_cc(), 0.5)[2] for _ in range(2 * (self.CCP.HOLD_CONFIRM_STEPS + self.CCP.HOLD_RELEASE_MAX_STEPS))]
    once = [mebcan.ACC_HMS_HOLD] * self.CCP.HOLD_CONFIRM_STEPS + [mebcan.ACC_HMS_RELEASE] * self.CCP.HOLD_RELEASE_MAX_STEPS
    assert holds == once * 2

  def test_hold_of_an_earlier_stop_does_not_count(self):
    for _ in range(20):
      self.sm.update(make_cs(esp_hold=True), make_cc(lcs=LongCtrlState.stopping), -0.5)
    self.sm.update(make_cs(esp_hold=True), make_cc(), 0.5)
    self.sm.update(make_cs(v_ego=1.), make_cc(), 0.5)  # moved off
    _, _, hold, _, starting = self.sm.update(make_cs(esp_hold=True), make_cc(), 0.5)
    assert hold == mebcan.ACC_HMS_HOLD and not starting

  def test_stop_request_ends_the_release(self):
    for _ in range(self.CCP.HOLD_CONFIRM_STEPS + 3):
      _, _, hold, _, _ = self.sm.update(make_cs(esp_hold=True), make_cc(), 0.5)
    assert hold == mebcan.ACC_HMS_RELEASE
    accel, _, hold, _, starting = self.sm.update(make_cs(esp_hold=True), make_cc(lcs=LongCtrlState.stopping), -0.1)
    assert hold == mebcan.ACC_HMS_HOLD and not starting and accel == self.CCP.ACCEL_INACTIVE

  def test_no_drive_off_while_inhibited(self):
    _, _, hold, _, starting = self.sm.update(make_cs(esp_hold=True, inhibit=True), make_cc(), 0.8)
    assert hold == mebcan.ACC_HMS_HOLD and not starting

  def test_disengage_ramp(self):
    self.sm.update(make_cs(esp_hold=True), make_cc(lcs=LongCtrlState.stopping), -0.5)
    holds = [self.sm.update(make_cs(esp_hold=True), make_cc(enabled=False, lcs=LongCtrlState.off), 0.)[2] for _ in range(7)]
    assert holds[:mebcan.MebLongStateMachine.RAMP_FRAMES - 1] == [mebcan.ACC_HMS_RAMP_RELEASE] * (mebcan.MebLongStateMachine.RAMP_FRAMES - 1)
    assert holds[-1] == mebcan.ACC_HMS_NO_REQUEST
    accel, status, _, _, starting = self.sm.update(make_cs(), make_cc(enabled=False, lcs=LongCtrlState.off), 0.)
    assert accel == self.CCP.ACCEL_INACTIVE and status == mebcan.ACC_CTRL_ENABLED and not starting

  def test_override(self):
    accel, status, hold, _, _ = self.sm.update(make_cs(v_ego=10., gas=True), make_cc(), 1.0)
    assert accel == self.CCP.ACCEL_OVERRIDE and status == mebcan.ACC_CTRL_OVERRIDE and hold == mebcan.ACC_HMS_RAMP_RELEASE
    for _ in range(5):
      _, _, hold, _, _ = self.sm.update(make_cs(v_ego=10., gas=True), make_cc(), 1.0)
    assert hold == mebcan.ACC_HMS_NO_REQUEST
