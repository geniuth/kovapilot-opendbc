#!/usr/bin/env python3
"""KOVA EV5: CAN-FD angle steering with the steering wheel buttons in 0x10B (CRUISE_BUTTONS_ALT2, HyundaiSafetyFlags.CANFD_ALT2_BUTTONS).

Every angle steering test (limits, engagement, MAIN toggle, pedal resume, always-on lateral) runs again with the EV5 buttons.
KOVA EV5: 각도 조향 판다 시험 전부를 0x10B 버튼으로 다시 돌림 + 0x10B 만의 확인.
"""
import unittest

from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests import common, test_hyundai_canfd as canfd
from opendbc.safety.tests.hyundai_common import Buttons
from opendbc.safety.tests.libsafety import libsafety_py

ALT2 = HyundaiSafetyFlags.CANFD_ALT2_BUTTONS
MAIN = 8


class Ev5ButtonsBase:
  def _button_msg(self, buttons, main_button=0, bus=None, lfa_button=0):
    return self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT2", self.PT_BUS if bus is None else bus, {
      "CRUISE_BUTTONS": MAIN if main_button else buttons,
      "LDA_BTN": lfa_button,
    })

  def test_std_buttons_do_nothing_and_are_never_sent(self):
    for button in (Buttons.RESUME, Buttons.SET):
      for value in (button, Buttons.NONE):
        self._rx(self.packer.make_can_msg_safety("CRUISE_BUTTONS", 0, {"CRUISE_BUTTONS": value}))
        self._rx(self.packer.make_can_msg_safety("CRUISE_BUTTONS_ALT", 0, {"CRUISE_BUTTONS": value}))
      self.assertFalse(self.safety.get_controls_allowed())
    for controls_allowed in (False, True):
      for button in range(8):
        self.safety.set_controls_allowed(controls_allowed)
        self.assertFalse(self._tx(self.packer.make_can_msg_safety("CRUISE_BUTTONS", 2, {"CRUISE_BUTTONS": button, "SET_ME_1": 1})))

  def test_buttons_bus_and_checksum(self):
    good = self._button_msg(Buttons.SET)
    self.assertTrue(self._rx(good))
    dat = bytearray(bytes(good[0].data)[:16])
    for index in range(16):
      bad = bytearray(dat)
      bad[index] ^= 1
      self.assertFalse(self._rx(libsafety_py.make_CANPacket(0x10B, 0, bytes(bad))), index)


class TestHyundaiCanfdEv5(Ev5ButtonsBase, canfd.TestHyundaiCanfdAngleSteering):
  SAFETY_PARAM = canfd.TestHyundaiCanfdAngleSteering.SAFETY_PARAM | ALT2


class TestHyundaiCanfdEv5Long(Ev5ButtonsBase, canfd.TestHyundaiCanfdAngleSteeringLong):
  SAFETY_PARAM = canfd.TestHyundaiCanfdAngleSteeringLong.SAFETY_PARAM | ALT2

  def test_unknown_button_values(self):
    # the values the EV5 captures did not name neither engage nor disengage
    for button in range(16):
      if button in (Buttons.RESUME, Buttons.SET, Buttons.CANCEL):
        continue
      for controls_allowed in (False, True):
        self._rx(self._button_msg(Buttons.NONE))
        self.safety.set_controls_allowed(controls_allowed)
        self._rx(self._button_msg(button))
        self._rx(self._button_msg(Buttons.NONE))
        self.assertEqual(controls_allowed, self.safety.get_controls_allowed(), button)


class TestHyundaiCanfdEv5LongPedalResume(Ev5ButtonsBase, canfd.TestHyundaiCanfdAngleSteeringLongPedalResume):
  SAFETY_PARAM = canfd.TestHyundaiCanfdAngleSteeringLongPedalResume.SAFETY_PARAM | ALT2

  def test_main_cruise_other_button_in_press(self):
    # MAIN is a value of the cruise button field here, so another cruise button comes in frames of its own: right before the
    # MAIN frame it still counts as a MAIN press, right after it the press is over. Only LFA can be in the same frame.
    for lfa_first in (True, False):
      self._main_ready()
      for lfa in (lfa_first, not lfa_first):
        self._rx(self._button_msg(Buttons.NONE, main_button=1, lfa_button=int(lfa)))
      self._rx(self._button_msg(Buttons.NONE))
      self.assertFalse(self.safety.get_controls_allowed())
    # CANCEL or GAP straight after MAIN
    for button in (Buttons.CANCEL, self.GAP):
      self._main_ready()
      self._rx(self._button_msg(Buttons.NONE, main_button=1))
      self._rx(self._button_msg(button))
      self._rx(self._button_msg(Buttons.NONE))
      self.assertFalse(self.safety.get_controls_allowed(), button)


class TestHyundaiCanfdEv5Config(unittest.TestCase):
  def test_only_with_angle_steering_alone(self):
    safety = libsafety_py.libsafety
    base = HyundaiSafetyFlags.EV_GAS | HyundaiSafetyFlags.CAMERA_SCC
    angle = base | HyundaiSafetyFlags.CANFD_ANGLE_STEERING

    def controls_after_set(param):
      safety.set_safety_hooks(CarParams.SafetyModel.hyundaiCanfd, int(param | HyundaiSafetyFlags.LONG))
      safety.init_tests()
      packer = common.CANPackerSafety("hyundai_canfd_generated")
      for button in (Buttons.SET, Buttons.NONE):
        safety.safety_rx_hook(packer.make_can_msg_safety("CRUISE_BUTTONS_ALT2", 0, {"CRUISE_BUTTONS": button}))
      return safety.get_controls_allowed()

    self.assertTrue(controls_after_set(angle | ALT2))
    for param in (angle, base, base | ALT2, angle | ALT2 | HyundaiSafetyFlags.CANFD_ALT_BUTTONS,
                  angle | ALT2 | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG):
      self.assertFalse(controls_after_set(param), int(param))


if __name__ == "__main__":
  unittest.main()
