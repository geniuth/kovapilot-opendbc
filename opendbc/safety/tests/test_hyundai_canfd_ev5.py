#!/usr/bin/env python3
"""KOVA EV5: CAN-FD angle steering with the steering wheel buttons in 0x10B (CRUISE_BUTTONS_ALT2, HyundaiSafetyFlags.CANFD_ALT2_BUTTONS).

Every angle steering test (limits, engagement, MAIN toggle, pedal resume, always-on lateral) runs again with the EV5 buttons.
KOVA EV5: 각도 조향 판다 시험 전부를 0x10B 버튼으로 다시 돌림 + 0x10B 만의 확인.
"""
import os
import shutil
import subprocess
import unittest

from opendbc import INCLUDE_PATH
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests import common, test_hyundai_canfd as canfd
from opendbc.safety.tests.hyundai_common import Buttons
from opendbc.safety.tests.libsafety import libsafety_py

ALT2 = HyundaiSafetyFlags.CANFD_ALT2_BUTTONS
MAIN = 8


class Ev5ButtonsBase:
  """The buttons in 0x10B and, as an EV5 drive showed (sunnypilot/opendbc pull 598), an ACCELERATOR counter that goes up by two."""
  accel_counter = -1

  def _pedal_frame(self, values=None, step=2):
    self.accel_counter = (self.accel_counter + step) % 256
    return self.packer.make_can_msg_safety("ACCELERATOR", self.PT_BUS, {**(values or {}), "COUNTER": self.accel_counter})

  def _user_gas_msg(self, gas):
    return self._pedal_frame({"ACCELERATOR_PEDAL": gas})

  def _rx_check_msg(self, addr, bus, values=None):
    if addr == 0x35:
      return self._pedal_frame(values)
    return super()._rx_check_msg(addr, bus, values)

  def test_accelerator_counter(self):
    # up by two (EV5) or by one (every other car; not known for the EV5 with HDA II) is valid, a counter that stands still is not
    for step, valid in ((2, True), (1, True), (0, False)):
      with self.subTest(step=step):
        self._reset_safety_hooks()
        results = [self._rx(self._pedal_frame(step=step)) for _ in range(600)]
        self.assertEqual([valid] * 590, results[10:])
        if valid:
          self.assertTrue(all(results))

  def test_accelerator_checksum(self):
    dat = bytes(self._pedal_frame()[0].data)[:32]
    self.assertTrue(self._rx(libsafety_py.make_CANPacket(0x35, self.PT_BUS, dat)))
    for index in range(32):
      bad = bytearray(dat)
      bad[index] ^= 1
      self.assertFalse(self._rx(libsafety_py.make_CANPacket(0x35, self.PT_BUS, bytes(bad))), index)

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
    # kovapilot sets the cluster car icons on every angle steering car with the camera 0x162: it is not the EV5 bit
    self.assertTrue(controls_after_set(angle | ALT2 | HyundaiSafetyFlags.CANFD_CCNC_CAR_ICONS))
    for param in (angle, base, base | ALT2, angle | HyundaiSafetyFlags.CANFD_ALT_BUTTONS,
                  angle | HyundaiSafetyFlags.CANFD_CCNC_CAR_ICONS,
                  angle | ALT2 | HyundaiSafetyFlags.CANFD_ALT_BUTTONS,
                  angle | ALT2 | HyundaiSafetyFlags.CANFD_LKA_STEER_MSG):
      self.assertFalse(controls_after_set(param), int(param))

  def test_every_safety_flag_has_its_own_bit(self):
    flags = HyundaiSafetyFlags.__members__
    self.assertEqual(len(flags), len({int(flag) for flag in flags.values()}), "two names for one bit")
    for name, flag in flags.items():
      self.assertTrue(0 < flag < 2 ** 16 and int(flag).bit_count() == 1, name)

  @unittest.skipUnless(shutil.which("arm-none-eabi-gcc"), "needs the panda compiler")
  def test_safety_state_fits_the_panda_mpu_region(self):
    # panda board/stm32h7/stm32h7x5_flash.ld: both safety copies, the copy pointer and the fault flag in one 2048 B MPU region,
    # else the firmware does not link and openpilot does not build on the device. The host compiler has other pointer sizes.
    source = '#include "opendbc/safety/declarations.h"\n' \
             '_Static_assert((2U * sizeof(SafetyCopy)) + sizeof(SafetyCopy *) + sizeof(bool) <= 2048U, "safety state too large");\n'
    result = subprocess.run(["arm-none-eabi-gcc", "-mcpu=cortex-m7", "-mthumb", "-mhard-float", "-mfpu=fpv5-d16", "-std=gnu11",
                             "-fsyntax-only", "-I", os.fspath(INCLUDE_PATH), "-x", "c", "-"],
                            input=source, capture_output=True, text=True)
    self.assertEqual(0, result.returncode, result.stderr)


if __name__ == "__main__":
  unittest.main()
