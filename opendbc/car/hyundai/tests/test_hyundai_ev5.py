"""KOVA EV5: the Kia EV5 (KIA_EV5, the car carrot registers).

- CAN-FD angle steering and longitudinal by the messages the car sends, like the IONIQ 9, with the buttons in 0x10B (16 bytes)
  in place of 0x1CF; an EV5 whose messages do not match is dashcam only (as the EV9)
- recognized by its platform code (camera and radar both OV or OV1), as no EV5 firmware text has been seen
- no other car is changed: 0x10B is taken on the EV5 only
No EV5 has been driven with this code: the CAN fingerprints are synthetic, the button layout is from carrot's EV5 logs.
KOVA EV5: 합성 지문 시험. 버튼 배치는 carrot 의 EV5 기록에서 나온 값. 실차 확인 전.
"""
import copy
import unittest

from opendbc.can import CANPacker
from opendbc.car import Bus, gen_empty_fingerprint, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.fingerprints import FW_VERSIONS as ALL_FW_VERSIONS, MIGRATION
from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.stock_auto_cruise import stock_auto_cruise_supported
from opendbc.car.hyundai.stock_hda_sync import driver_main_off_supported, stock_hda_sync_supported
from opendbc.car.hyundai.values import (CANFD_ANGLE_LONGITUDINAL_PROFILE, CANFD_ANGLE_STEERING_PROFILE, CAR, DBC, HyundaiFlags,
                                        HyundaiKovaFlags, HyundaiSafetyFlags, PLATFORM_CODE_FW_PATTERN)
from opendbc.car.interfaces import get_torque_params
from opendbc.car.structs import CarParams

Ecu = CarParams.Ecu
ButtonType = structs.CarState.ButtonEvent.Type
EV5 = CAR.KIA_EV5
STEP_NS = 10_000_000
CAMERA = b'\xf1\x00%s MFC  AT KOR LHD 1.00 1.00 99211-XX000 260101'  # made up, only the platform code matters
RADAR = b'\xf1\x00%s RDR -----      1.00 1.00 99110-XX000         '


def fw(radar=None, camera=None):
  return [CarParams.CarFw(ecu=ecu, address=address, subAddress=0, fwVersion=version, brand="hyundai")
          for ecu, address, version in ((Ecu.fwdRadar, 0x7d0, radar), (Ecu.fwdCamera, 0x7c4, camera)) if version is not None]


def get_params(platform, fingerprint, alpha_long=False, is_release=False):
  return CarInterface.get_params(str(platform), copy.deepcopy(fingerprint), [], alpha_long, is_release, False)


def ev5_fingerprint(std_buttons=False, alt2_buttons=True):
  fingerprint = gen_empty_fingerprint()
  CAN = CanBus(None, fingerprint)
  for config in (CANFD_ANGLE_STEERING_PROFILE, CANFD_ANGLE_LONGITUDINAL_PROFILE):
    for requirement in config.required_messages:
      fingerprint[getattr(CAN, requirement.role.value)][requirement.address] = requirement.dlc
  if not std_buttons:
    del fingerprint[CAN.ECAN][0x1CF]
  if alt2_buttons:
    fingerprint[CAN.ECAN][0x10B] = 16
  fingerprint[CAN.ECAN][0x1AA] = 16
  return fingerprint


class TestEv5Recognition(unittest.TestCase):
  def test_platform(self):
    self.assertEqual(EV5.config.flags & ~HyundaiFlags.CANFD, HyundaiFlags.EV)
    self.assertEqual((EV5.config.specs.wheelbase, EV5.config.specs.steerRatio, EV5.config.specs.tireStiffnessFactor), (2.75, 16, 0.65))
    self.assertEqual(MIGRATION["KIA EV5 (OV1)"], EV5)
    self.assertEqual(get_torque_params()[str(EV5)]["LAT_ACCEL_FACTOR"], 3.2)

  def test_platform_code_on_both_ecus(self):
    for radar in (b"OV__", b"OV1_"):
      for camera in (b"OV ", b"OV1"):
        self.assertEqual(match_fw_to_car(fw(RADAR % radar, CAMERA % camera), "", log=False), (False, {str(EV5)}))
    for car_fw in (fw(RADAR % b"OV__"), fw(camera=CAMERA % b"OV1"), fw(RADAR % b"OV__", CAMERA % b"MV "),
                   fw(RADAR % b"MV__", CAMERA % b"OV1"), fw(RADAR % b"OV1c", CAMERA % b"OV1c"), []):
      self.assertEqual(match_fw_to_car(car_fw, "", log=False), (True, set()))

  def test_no_known_car_has_the_code(self):
    for car, ecus in ALL_FW_VERSIONS.items():
      for versions in ecus.values():
        for version in versions:
          code = PLATFORM_CODE_FW_PATTERN.search(version)
          self.assertFalse(code is not None and code.group().startswith(b"OV"), car)


class TestEv5CarParams(unittest.TestCase):
  def test_angle_steering(self):
    for std_buttons in (False, True):
      for alpha_long in (False, True):
        CP = get_params(EV5, ev5_fingerprint(std_buttons), alpha_long)
        ref = get_params(CAR.HYUNDAI_IONIQ_9, ev5_fingerprint(std_buttons=True, alt2_buttons=False), alpha_long)
        self.assertFalse(CP.dashcamOnly)
        self.assertEqual(CP.steerControlType, CarParams.SteerControlType.angle)
        self.assertEqual(CP.kovaFlags, ref.kovaFlags | HyundaiKovaFlags.CANFD_ALT2_BUTTONS)
        self.assertEqual(CP.flags, ref.flags | HyundaiFlags.CANFD_ALT_BUTTONS)
        self.assertEqual(CP.safetyConfigs[-1].safetyParam, ref.safetyConfigs[-1].safetyParam | HyundaiSafetyFlags.CANFD_ALT2_BUTTONS)
        self.assertEqual(CP.openpilotLongitudinalControl, alpha_long)
        # nothing that presses 0x1CF towards the camera; the MAIN toggle is the one panda keeps
        self.assertFalse(stock_auto_cruise_supported(CP))
        self.assertFalse(stock_hda_sync_supported(CP))
        self.assertEqual(driver_main_off_supported(CP), alpha_long)
    release = get_params(EV5, ev5_fingerprint(), is_release=True)
    self.assertTrue(release.dashcamOnly)

  def test_other_messages_are_dashcam(self):
    base = ev5_fingerprint()
    CAN = CanBus(None, base)
    variants = {"no_buttons": ev5_fingerprint(alt2_buttons=False), "empty": gen_empty_fingerprint()}
    for bus, addr in ((CAN.CAM, 0xCB), (CAN.CAM, 0x1A0), (CAN.ECAN, 0x10B), (CAN.ECAN, 0x35), (CAN.ECAN, 0xA0),
                      (CAN.ECAN, 0x125), (CAN.ECAN, 0x175), (CAN.ECAN, 0xEA)):
      variants[f"length_{addr:#x}"] = fp = copy.deepcopy(base)
      fp[bus][addr] += 8
    for addr in (0x50, 0x110):
      variants[f"lka_{addr:#x}"] = fp = copy.deepcopy(base)
      fp[CAN.CAM][addr] = 16
    for name, fp in variants.items():
      with self.subTest(name):
        CP = get_params(EV5, fp, True)
        self.assertTrue(CP.dashcamOnly)
        self.assertFalse(CP.kovaFlags & (HyundaiKovaFlags.CANFD_ANGLE_STEERING | HyundaiKovaFlags.CANFD_ALT2_BUTTONS))
        self.assertFalse(CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CANFD_ALT2_BUTTONS)

  def test_no_other_car_takes_0x10b(self):
    for platform in CAR:
      if platform.config.flags & HyundaiFlags.CANFD and platform != EV5:
        for std_buttons in (False, True):
          with_alt2 = get_params(platform, ev5_fingerprint(std_buttons), True)
          without = get_params(platform, ev5_fingerprint(std_buttons, alt2_buttons=False), True)
          self.assertEqual(with_alt2.to_dict(), without.to_dict(), platform)


class Car:
  """CarState fed with the EV5 buttons at 25 Hz."""
  def __init__(self, alpha_long=True):
    self.CP = get_params(EV5, ev5_fingerprint(), alpha_long)
    self.CI = CarInterface(self.CP)
    self.packer = CANPacker(DBC[EV5][Bus.pt])
    self.step = self.counter = 0

  def press(self, button=0, lfa=0, frames=3):
    events = []
    for _ in range(frames * 4):
      msgs = []
      if self.step % 4 == 0:
        self.counter = (self.counter + 2) % 256
        msgs.append(CanData(*self.packer.make_can_msg("CRUISE_BUTTONS_ALT2", CanBus(self.CP).ECAN,
                                                       {"CRUISE_BUTTONS": button, "LDA_BTN": lfa, "COUNTER": self.counter})))
      CS = self.CI.update([(self.step * STEP_NS, msgs)])
      events += [(event.type, event.pressed) for event in CS.buttonEvents]
      self.step += 1
    return events


class TestEv5CarState(unittest.TestCase):
  def test_buttons(self):
    car = Car()
    self.assertEqual(car.press(), [])
    for kwargs, button in (({"button": 1}, ButtonType.accelCruise), ({"button": 2}, ButtonType.decelCruise),
                           ({"button": 4}, ButtonType.cancel), ({"button": 8}, ButtonType.mainCruise), ({"lfa": 1}, ButtonType.lkas)):
      with self.subTest(button=str(button)):
        self.assertEqual(car.press(**kwargs), [(button, True)])
        self.assertEqual(car.press(), [(button, False)])

  def test_main_toggle(self):
    car = Car()
    for off in (True, False, True):
      car.press(8)
      car.press()
      self.assertEqual(car.CI.CS.driver_main_off, off)

  def test_counter_by_two_is_valid(self):
    car = Car()
    car.press(frames=20)
    state = car.CI.can_parsers[Bus.pt].message_states[0x10B]
    self.assertEqual(state.counter_fail, 0)
    self.assertEqual(car.CI.CS.buttons_counter, 40)

  def test_blinkers(self):
    for signal, expected in (("LEFT_LAMP", (True, False)), ("LEFT_LAMP_ALT", (True, False)),
                             ("RIGHT_LAMP", (False, True)), ("RIGHT_LAMP_ALT", (False, True))):
      car = Car()
      for i in range(5):
        msg = car.packer.make_can_msg("BLINKERS", CanBus(car.CP).ECAN, {signal: 1})
        CS = car.CI.update([(i * STEP_NS, [CanData(*msg)])])
      self.assertEqual((CS.leftBlinker, CS.rightBlinker), expected)


if __name__ == "__main__":
  unittest.main()
