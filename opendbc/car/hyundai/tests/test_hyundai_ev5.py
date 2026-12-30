"""KOVA EV5: the Kia EV5 (KIA_EV5, the car carrot registers).

- CAN-FD angle steering and longitudinal by the messages the car sends, like the IONIQ 9, with the buttons in 0x10B (16 bytes)
  in place of 0x1CF; an EV5 whose messages do not match is dashcam only (as the EV9)
- recognized by its platform code (camera and radar both OV or OV1), as no EV5 firmware text has been seen
- no other car is changed: 0x10B is taken on the EV5 only
- CAN stays valid with what a real EV5 sends (TestEv5CanValid): the first install on an EV5 (2026-12-30) showed "Unknown Vehicle
  Variant", as doors, seatbelt and lamps come in other messages and the 0x35 and 0x2E0 counters go up by two
No EV5 has been driven with this code: the CAN fingerprints are synthetic, the button layout is from carrot's EV5 logs, the other
messages and counters from sunnypilot/opendbc pull 598 (2027 EV5 without HDA II).
KOVA EV5: 합성 지문 시험. 버튼 배치는 carrot 의 EV5 기록, 나머지 메시지·카운터는 sunnypilot EV5 PR 에서 나온 값. 실차 확인 전.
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

  def test_firmware_of_a_real_ev5(self):
    # sunnypilot/opendbc pull 598: 2027 EV5, Canada
    car_fw = fw(b'\xf1\x00OV__ RDR -----      1.00 1.01 99110-X9000         ', b'\xf1\x00OV1 MFC  AT CAN LHD 1.00 1.04 99211-X9000 251119')
    self.assertEqual(match_fw_to_car(car_fw, "", log=False), (False, {str(EV5)}))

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


class Traffic:
  """Every message the EV5 CarState needs, at its rate. ev5_body: doors, seatbelt and lamps in the EV5 messages, counters of 0x35 and
  0x2E0 up by two (the 2027 EV5 of the sunnypilot port); else as every other CAN-FD car and without 0x2E0."""
  BY_TWO = ("ACCELERATOR", "MANUAL_SPEED_LIMIT_ASSIST", "CRUISE_BUTTONS_ALT2")

  def __init__(self, ev5_body=True, alpha_long=True):
    self.CP = get_params(EV5, ev5_fingerprint(), alpha_long)
    self.CI = CarInterface(self.CP)
    self.packer = CANPacker(DBC[EV5][Bus.pt])
    CAN = CanBus(self.CP)
    self.counters = {}
    self.step = 0
    self.by_two = ev5_body
    body = {"DOORS_ALT": 20, "SEATBELTS_ALT": 20, "BLINKERS_ALT": 20, "MANUAL_SPEED_LIMIT_ASSIST": 10} if ev5_body else \
           {"DOORS_SEATBELTS": 20, "BLINKERS": 20}
    self.rates = {(name, CAN.ECAN): every for name, every in {
      "ACCELERATOR": 2, "TCS": 2, "WHEEL_SPEEDS": 1, "STEERING_SENSORS": 1, "MDPS": 1, "CRUISE_BUTTONS_ALT": 2, "CRUISE_BUTTONS_ALT2": 4,
      **body}.items()} | {(name, CAN.CAM): every for name, every in {"LFA_ALT": 1, "SCC_CONTROL": 2, "LFA": 1}.items()}
    self.values = {"ACCELERATOR": {"GEAR": 5}, "SEATBELTS_ALT": {"DRIVER_SEATBELT": 1}, "DOORS_SEATBELTS": {"DRIVER_SEATBELT": 1}}

  def run(self, seconds, without=()):
    for _ in range(round(seconds * 100)):
      msgs = []
      for (name, bus), every in self.rates.items():
        if self.step % every == 0 and name not in without:
          values = dict(self.values.get(name, {}))
          if name in self.BY_TWO and self.by_two:
            values["COUNTER"] = self.counters[name] = (self.counters.get(name, -1) + 2) % 256
          msgs.append(CanData(*self.packer.make_can_msg(name, bus, values)))
      CS = self.CI.update([(self.step * STEP_NS, msgs)])
      self.step += 1
    return CS


class TestEv5CanValid(unittest.TestCase):
  """canValid false is the "Unknown Vehicle Variant" alert (selfdrived canError)."""
  def test_can_is_valid(self):
    for ev5_body in (True, False):
      for alpha_long in (True, False):
        with self.subTest(ev5_body=ev5_body, alpha_long=alpha_long):
          car = Traffic(ev5_body, alpha_long)
          CS = car.run(3)
          self.assertTrue(CS.canValid)
          self.assertFalse(CS.canTimeout)
          self.assertEqual((CS.doorOpen, CS.seatbeltUnlatched, CS.leftBlinker, CS.rightBlinker, CS.gasPressed),
                           (False, False, False, False, False))
          self.assertEqual(CS.gearShifter, structs.CarState.GearShifter.drive)

  def test_body_signals(self):
    for ev5_body, door, belt, lamps in ((True, "DOORS_ALT", "SEATBELTS_ALT", "BLINKERS_ALT"),
                                        (False, "DOORS_SEATBELTS", "DOORS_SEATBELTS", "BLINKERS")):
      with self.subTest(ev5_body=ev5_body):
        for name, signals, field in ((door, {"DRIVER_DOOR": 1, "DRIVER_SEATBELT": 1}, "doorOpen"), (belt, {"DRIVER_SEATBELT": 0}, "seatbeltUnlatched"),
                                     (lamps, {"LEFT_LAMP": 1}, "leftBlinker"), (lamps, {"RIGHT_LAMP": 1}, "rightBlinker"),
                                     ("ACCELERATOR", {"GEAR": 5, "ACCELERATOR_PEDAL": 40}, "gasPressed")):
          car = Traffic(ev5_body)
          fields = ("doorOpen", "seatbeltUnlatched", "leftBlinker", "rightBlinker", "gasPressed")
          self.assertEqual([f for f in fields if getattr(car.run(1), f)], [])
          known = set(car.packer.dbc.name_to_msg[name].sigs)
          car.values[name] = {signal: value for signal, value in signals.items() if signal in known}
          CS = car.run(1)
          self.assertEqual([f for f in fields if getattr(CS, f)], [field])
          self.assertTrue(CS.canValid)

  def test_carrot_lamps(self):
    for signal, expected in (("LEFT_LAMP", (True, False)), ("LEFT_LAMP_ALT", (True, False)),
                             ("RIGHT_LAMP", (False, True)), ("RIGHT_LAMP_ALT", (False, True))):
      car = Traffic(ev5_body=False)
      ecan = CanBus(car.CP).ECAN
      car.rates[("BLINKERS_ALT2", ecan)] = car.rates.pop(("BLINKERS", ecan))
      CS = car.run(1)
      self.assertEqual((CS.canValid, CS.leftBlinker, CS.rightBlinker), (True, False, False))
      car.values["BLINKERS_ALT2"] = {signal: 1}
      CS = car.run(1)
      self.assertEqual((CS.canValid, CS.leftBlinker, CS.rightBlinker), (True, *expected), signal)

  def test_needs_only_what_carrot_checks_on_an_hda2_ev5(self):
    # carrot runs on EV5s with HDA II. It checks these with their counter (abbe9fa5 carstate.py: read through cp.vl, or added with the
    # default counter check), the no_counter ones without, and takes a missing 0x2E0, 0x411 or 0x413 as fine. So nothing else may make
    # CAN invalid before a door, belt or lamp message has arrived.
    CP = get_params(EV5, ev5_fingerprint(), True)
    CI = CarInterface(CP)
    CI.update([(0, [])])
    needed = {(bus, state.name): state.ignore_counter for bus, parser in CI.can_parsers.items()
              for state in parser.message_states.values() if not state.ignore_alive}
    counter = {(Bus.pt, name) for name in ("TCS", "WHEEL_SPEEDS", "STEERING_SENSORS", "MDPS", "CRUISE_BUTTONS_ALT")} | \
              {(Bus.cam, name) for name in ("LFA_ALT", "SCC_CONTROL")}
    no_counter = {(Bus.pt, name) for name in ("ACCELERATOR", "CRUISE_BUTTONS_ALT2")}
    self.assertEqual({key for key, ignored in needed.items() if not ignored}, counter)
    self.assertEqual({key for key, ignored in needed.items() if ignored}, no_counter)

  def test_manual_speed_limit_assist(self):
    car = Traffic()
    self.assertFalse(car.run(1).cruiseState.nonAdaptive)
    car.values["MANUAL_SPEED_LIMIT_ASSIST"] = {"MSLA_ENABLED": 1}
    self.assertTrue(car.run(1).cruiseState.nonAdaptive)

  def test_lost_messages_are_still_a_can_error(self):
    # after the parser has learned the rate (1 s) ten missed frames are an error; the 0x10B rate is given as 1 Hz: 10 s
    for ev5_body in (True, False):
      for name in [name for name, _ in Traffic(ev5_body).rates if name not in ("LFA", "MANUAL_SPEED_LIMIT_ASSIST")]:
        with self.subTest(name, ev5_body=ev5_body):
          car = Traffic(ev5_body)
          self.assertTrue(car.run(1.5).canValid)
          self.assertFalse(car.run(11 if name == "CRUISE_BUTTONS_ALT2" else 2.5, without=(name,)).canValid)

  def test_never_seen_messages(self):
    for name in ("ACCELERATOR", "TCS", "WHEEL_SPEEDS", "MDPS", "CRUISE_BUTTONS_ALT", "LFA_ALT", "SCC_CONTROL"):
      with self.subTest(name):
        self.assertFalse(Traffic().run(0.5, without=(name,)).canValid)

  def test_no_belt_message_reads_as_unlatched(self):
    CS = Traffic().run(3, without=("SEATBELTS_ALT",))
    self.assertTrue(CS.seatbeltUnlatched)

  def test_other_cars_keep_their_messages(self):
    CP = get_params(CAR.HYUNDAI_IONIQ_9, ev5_fingerprint(std_buttons=True, alt2_buttons=False), True)
    CI = CarInterface(CP)
    CI.update([(0, [])])
    states = CI.can_parsers[Bus.pt].message_states
    for name in ("DOORS_SEATBELTS", "BLINKERS", "MANUAL_SPEED_LIMIT_ASSIST", "ACCELERATOR"):
      state = states[CI.can_parsers[Bus.pt].dbc.name_to_msg[name].address]
      self.assertFalse(state.ignore_alive or state.ignore_counter, name)
    self.assertFalse(states.keys() & {0x35C, 0x3E0, 0x3E1, 0x3E3})


if __name__ == "__main__":
  unittest.main()
