"""KOVA kova_minspeed_1227 (janpoo 2026-12-27 14:43:18 글 1586620470906589246 '상시조향과 자동크루즈의 최저 활성 속도를 사용자 설정으로',
14:47:03 글 1586621414859870249 '1. A 2. A'): the one rule of opendbc/car/kova_auto_cruise_speed.py with the choices 0..60 km/h and the
new host setting '앞차 있어도 최저 속도 지킴' (engagement.auto_cruise_min_speed_lead, off by default = as before): the choices and their
edges, odd values = 25, the lead switch (only True drops the lead), and the Tesla HW4.5 and Hyundai/Kia stock longitudinal paths with it
off and on, lead or not; the car controllers pass it.
KOVA kova_minspeed_1227: 자동 크루즈 최저 속도 0~60 · '앞차 있어도 최저 속도 지킴' 새 시험(테슬라·현대 순정 종방향).
"""
import math
import unittest
from types import SimpleNamespace

from opendbc.car import structs
from opendbc.car import kova_auto_cruise_speed as kacs
from opendbc.car.hyundai import stock_auto_cruise as hsac
from opendbc.car.hyundai import stock_hda_sync as hs
from opendbc.car.hyundai.can_main_steer import CanStockAutoCruise
from opendbc.car.hyundai.tests.test_stock_auto_cruise import Car as HyundaiCar
from opendbc.car.tesla import stock_auto_cruise as tsac
from opendbc.car.tesla.tests.test_tesla_hw45_auto_cruise_1211 import CP_with, Car as TeslaCar, fake_cs, presses, tap
from opendbc.car.tesla.values import CANBUS
from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE

GearShifter = structs.CarState.GearShifter
CHOICES = tuple(range(0, 65, 5))
SETTINGS = (0, 25, 45, 60)
SPEEDS = (0, 5, 24, 25, 44, 45, 59, 60, 61)


def expected(kph, lead, setting, keep):
  # the rule as approved (14:47:03 '2. A'): setting 0, or at or above the setting, or a lead unless '앞차 있어도 지킴' is on
  return setting == 0 or kph >= setting or (lead and not keep)


def tesla_release_press(kph, lead, setting, keep, **out):
  """TeslaAutoCruise alone (test_kova_lowspeedlead_1220 form): the accelerator held one update, released the next; the press or None."""
  ac = tsac.TeslaAutoCruise()
  cs = fake_cs()
  cs.out.vEgo = kph / 3.6
  for k, v in out.items():
    setattr(cs.out, k, v)
  idle = [(0, [(tsac.SWC_ADDR, tsac.IDLE_FRAME, CANBUS.vehicle)])]
  cs.out.gasPressed = True
  ac.observe(idle)
  ac.update(0, cs, True, False, lead, setting, keep)
  cs.out.gasPressed = False
  ac.observe(idle)
  return ac.update(1, cs, True, False, lead, setting, keep)


def hyundai_gas_starts(kph, lead, setting, keep):
  car = HyundaiCar(v_ego=kph / 3.6)
  car.lead = lead
  car.sac.no_lead_min_kph = setting
  car.sac.min_speed_lead = keep
  car.step(5)
  car.gas = True
  car.step(5)
  car.gas = False
  car.step(30)
  return car.starts()


def canfd_drive(setting, keep, kph, lead, frames=60):
  """The CAN FD Ioniq 9 car controller with both settings and the lead (test_kova_lowspeedlead_1220 _canfd_drive form)."""
  from opendbc.car.hyundai.carcontroller import CarController
  from opendbc.car.hyundai.interface import CarInterface
  from opendbc.car.hyundai.tests.test_hyundai import TestHyundaiFingerprint
  from opendbc.car.hyundai.values import CAR, DBC
  CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, TestHyundaiFingerprint._ioniq9_fingerprint(), TestHyundaiFingerprint._ioniq9_fw(),
                               False, False, False)
  controller = CarController(DBC[CP.carFingerprint], CP)
  CP.alternativeExperience = AE.STOCK_AUTO_CRUISE
  assert controller.auto_cruise_min_speed_lead is False  # the default before card sets it
  controller.auto_cruise_no_lead_min_kph = setting
  controller.auto_cruise_min_speed_lead = keep
  CS = SimpleNamespace(
    out=SimpleNamespace(steeringPressed=False, steeringAngleDeg=0.0, standstill=False, gearShifter=GearShifter.drive,
                        gasPressed=False, brakePressed=False, brakeHoldActive=False, parkingBrake=False, canValid=True,
                        cruiseState=SimpleNamespace(enabled=False, available=True), vEgo=kph / 3.6, leftBlinker=False,
                        rightBlinker=False),
    lfa_alt={}, mdps={"COUNTER": 0, "MDPS_ADASAciActvSta_Lv2": 1, "MDPS_ADAS_AciFltSig_Lv2": 0},
    cruise_info={"COUNTER": 0x20, "MainMode_ACC": 1}, ccnc_161={"LFA_ICON": 0}, ccnc_161_nanos=5_000_000_000,
    cruise_buttons=[0], main_buttons=[0], lda_button=0, buttons_counter=6)
  hud_control = SimpleNamespace(leadDistanceBars=2, setSpeed=20.0, leadVisible=lead, navigationActive=False,
                                leftLaneLineSeen=False, rightLaneLineSeen=False, leftLaneChangeAvailable=False,
                                rightLaneChangeAvailable=False)
  CC = SimpleNamespace(enabled=False, latActive=False, cruiseControl=SimpleNamespace(override=False), hudControl=hud_control)
  sent = []
  wait = hsac._frames(hsac.DRIVE_START_WAIT_S)
  for frame in range(wait + frames):
    controller.frame = frame
    CS.out.gasPressed = frame - wait >= 20
    for address, dat, bus in controller.create_canfd_msgs(True, 0, 80, 0.1, False, hud_control, CS, CC, CS.ccnc_161_nanos):
      if address == 0x1CF:
        sent.append((frame - wait, bus, bytes(dat)))
  return sent


class TestRule(unittest.TestCase):
  def test_choices_0_to_60(self):
    self.assertEqual(kacs.CHOICES_KPH, CHOICES)
    self.assertEqual(kacs.DEFAULT_KPH, 25.0)
    for value in CHOICES:
      self.assertEqual(kacs.no_lead_min_kph(value), float(value))
      self.assertEqual(kacs.no_lead_min_kph(float(value)), float(value))

  def test_edges_45_to_60(self):
    for setting in (45, 50, 55, 60):
      with self.subTest(setting=setting):
        self.assertFalse(kacs.no_lead_start_allowed(setting - 0.1, False, setting))
        self.assertTrue(kacs.no_lead_start_allowed(float(setting), False, setting))
        self.assertTrue(kacs.no_lead_start_allowed(0.0, True, setting))  # a lead, the switch off: as before

  def test_odd_values_run_25(self):
    for value in (None, -5, 62, 65, 70, 100, "abc", "60", 12, 2.5, 47.5, True, False, math.nan, math.inf, -math.inf, [], {}):
      with self.subTest(value=value):
        self.assertEqual(kacs.no_lead_min_kph(value), 25.0)
        self.assertFalse(kacs.no_lead_start_allowed(24.9, False, value))
        self.assertTrue(kacs.no_lead_start_allowed(25.0, False, value))

  def test_lead_switch(self):
    self.assertTrue(kacs.min_speed_lead_on(1))
    for value in (0, None, True, False, 1.0, "1", 2, -1, [], {}):
      with self.subTest(value=value):
        self.assertFalse(kacs.min_speed_lead_on(value))
    for lead in (False, True):
      self.assertFalse(kacs.lead_counts(lead, True))
      self.assertEqual(kacs.lead_counts(lead, False), lead)
      self.assertEqual(kacs.lead_counts(lead), lead)  # not given = off = as before
    for odd in (1, 0, None, "1", 1.0):  # only True drops the lead: anything else counts it as before
      self.assertTrue(kacs.lead_counts(True, odd))

  def test_grid(self):
    for setting in SETTINGS:
      for kph in SPEEDS:
        for lead in (False, True):
          for keep in (False, True):
            with self.subTest(setting=setting, kph=kph, lead=lead, keep=keep):
              got = kacs.no_lead_start_allowed(kph, kacs.lead_counts(lead, keep), setting)
              self.assertEqual(got, expected(kph, lead, setting, keep))


class TestTesla(unittest.TestCase):
  def test_grid_press_at_the_release(self):
    for setting in SETTINGS:
      for kph in (0, 15, 24, 30, 44, 50, 59, 61):
        for lead in (False, True):
          for keep in (False, True):
            with self.subTest(setting=setting, kph=kph, lead=lead, keep=keep):
              press = tesla_release_press(kph, lead, setting, keep)
              self.assertEqual(press == tsac.PRESS_FRAME, expected((kph / 3.6) * 3.6, lead, setting, keep))
    self.assertEqual(tesla_release_press(0, True, 25, False), tsac.PRESS_FRAME)  # standing behind a lead, the switch off: as before
    self.assertIsNone(tesla_release_press(0, True, 25, True))
    self.assertIsNone(tesla_release_press(15, True, 25, True))
    self.assertEqual(tesla_release_press(30, True, 25, True), tsac.PRESS_FRAME)
    self.assertEqual(tesla_release_press(30, False, 25, True), tsac.PRESS_FRAME)

  def test_car_controller_passes_the_switch(self):
    for setting, keep, lead, kph, want in ((25, False, True, 15.0, 1), (25, True, True, 15.0, 0), (25, True, False, 30.0, 1),
                                           (60, True, True, 55.0, 0), (60, False, True, 55.0, 1), (0, True, False, 5.0, 1)):
      with self.subTest(setting=setting, keep=keep, lead=lead, kph=kph):
        car = TeslaCar(CP_with())
        self.assertIs(car.CI.CC.auto_cruise_min_speed_lead, False)  # the default before card sets it
        car.CI.CC.auto_cruise_no_lead_min_kph = setting
        car.CI.CC.auto_cruise_min_speed_lead = keep
        cc = structs.CarControl()
        cc.hudControl.leadVisible = lead
        car.cc = cc.as_reader()
        car.run(1.5, kph=kph)
        self.assertEqual(want, presses(tap(car, kph=kph)))


class TestHyundai(unittest.TestCase):
  def test_grid_canfd(self):
    for setting in SETTINGS:
      for kph in (0, 15, 24, 30, 44, 50, 59, 61):
        for lead in (False, True):
          for keep in (False, True):
            with self.subTest(setting=setting, kph=kph, lead=lead, keep=keep):
              want = [hs.SET] if expected((kph / 3.6) * 3.6, lead, setting, keep) else []
              self.assertEqual(hyundai_gas_starts(kph, lead, setting, keep), want)

  def test_switch_default_off_and_the_can_subclass(self):
    self.assertIs(hsac.StockAutoCruise().min_speed_lead, False)
    self.assertTrue(issubclass(CanStockAutoCruise, hsac.StockAutoCruise))  # the CAN path takes the same update

  def test_main_first_with_a_lead_waits_with_the_switch(self):
    car = HyundaiCar(main_on=False, v_ego=10 / 3.6)
    car.lead = True
    car.sac.min_speed_lead = True
    car.gas = True
    car.step(300)
    self.assertEqual(car.starts(), [])
    car.v_ego = 26 / 3.6
    car.step(300)
    self.assertEqual(car.starts(), [hs.MAIN, hs.SET])  # at or above the setting: as test_main_first_below_the_setting_with_a_lead

  def test_car_controller_passes_the_switch(self):
    for setting, keep, kph, lead, want in ((25, False, 15.0, True, 3), (25, True, 15.0, True, 0), (25, True, 30.0, False, 3),
                                           (60, True, 55.0, True, 0), (60, False, 55.0, True, 3), (0, True, 15.0, False, 3)):
      with self.subTest(setting=setting, keep=keep, kph=kph, lead=lead):
        self.assertEqual(len(canfd_drive(setting, keep, kph, lead)), want)


if __name__ == "__main__":
  unittest.main()
