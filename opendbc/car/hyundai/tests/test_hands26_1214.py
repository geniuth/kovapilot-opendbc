#!/usr/bin/env python3
# KOVA kova_hands26_1214 (janpoo 12/14 09:23:06 'A', 09:23:31 '난 이 26번 알림을 지우라고 했던것이거든'): the host CCNC_0x161 copy
# (create_ccnc_hands_on_cleared) with the stock LFA green flag (ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN): while openpilot steers
# (clear_hands_on = CC.latActive) the camera's ALERTS_3 26 'keep hands on steering wheel' goes 0, and with no text left the
# double chime (SOUNDS_4 2) then goes too (kova_stocklfachime_1209). Every other ALERTS_3 value and field, every copy without the
# flag or while openpilot does not steer: as before. New tests only (the one changed expectation of the old car tests is in
# test_hyundai_stock_lfa_chime_1209.py).
# KOVA kova_hands26_1214: 사본 쪽 ALERTS_3 26 새 시험(초록 켬 ∧ 조향 중 26 → 0·글 없으면 두 번 울림 0 / 그 밖 = 그대로).
import itertools
import math
import random
import unittest
from unittest import mock

from opendbc.can import CANPacker, CANParser
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.hyundaicanfd import create_ccnc_hands_on_cleared, hkg_can_fd_checksum
from opendbc.car.hyundai.tests import test_hyundai

DBC_NAME = "hyundai_canfd_generated"
KEEP_HANDS_ON = 26
# the camera frame at the lane change start (rlog 00000819 seg66 08:30:40.45): LFA green, ALERTS_3 26, the double chime
CAMERA = {"COUNTER": 7, "LFA_ICON": 2, "HDA_ICON": 2, "LKA_ICON": 1, "SETSPEED": 3, "SETSPEED_HUD": 2, "DISTANCE_CAR": 2,
          "SETSPEED_SPEED": 60, "ALERTS_1": 0, "ALERTS_2": 0, "ALERTS_3": KEEP_HANDS_ON, "ALERTS_4": 0, "ALERTS_5": 0,
          "SOUNDS_1": 0, "SOUNDS_2": 0, "SOUNDS_3": 0, "SOUNDS_4": 2, "LANELINE_LEFT": 2, "LANELINE_RIGHT": 2}
TEXTS_LEFT = ({"ALERTS_1": 1}, {"ALERTS_2": 9}, {"ALERTS_4": 3}, {"ALERTS_5": 2})
OTHER_VALUES = (0, 1, 2, 8, 10, 17, 18, 19, 25, 27, 28, 31)


class TestHands26Copy(unittest.TestCase):
  def setUp(self):
    self.controller, _, _ = test_hyundai.TestHyundaiCanFDAngleCommand._angle_controller(10 / 3.6)
    self.CAN = self.controller.CAN
    self.packer = CANPacker(DBC_NAME)

  def _copy(self, ccnc, steering=True, green=True, long=False, **kwargs):
    """The cluster copy as carcontroller makes it (lateral_active = the green LFA icon, clear_hands_on = CC.latActive)."""
    args = dict(lateral_active=steering, clear_hands_on=steering, clear_lane_change_prompt=steering, clear_adas_texts=long,
                stock_lfa_green=green)
    args.update(kwargs)
    _, dat, _ = create_ccnc_hands_on_cleared(self.packer, self.CAN, dict(ccnc), **args)
    self.assertEqual(int.from_bytes(dat[0:2], "little"), hkg_can_fd_checksum(0x161, None, bytearray(dat)))
    return dat

  def _old(self, ccnc, **kwargs):
    """The copy without the kova_hands26_1214 block (its value made impossible): the function as in 825fa941."""
    with mock.patch.object(hyundaicanfd, "CCNC_KEEP_HANDS_ON_ALERT", -1, create=True):
      return self._copy(ccnc, **kwargs)

  @staticmethod
  def _signals(dat):
    parser = CANParser(DBC_NAME, [("CCNC_0x161", math.nan)], 0)
    parser.update([(1, [(0x161, dat, 0)])])
    return parser.vl["CCNC_0x161"]

  def _text_sound(self, dat):
    values = self._signals(dat)
    return values["ALERTS_3"], values["SOUNDS_4"]

  def test_value(self):
    self.assertEqual(hyundaicanfd.CCNC_KEEP_HANDS_ON_ALERT, KEEP_HANDS_ON)

  def test_cleared_while_steering(self):
    # (1) green flag and openpilot steers: 26 goes 0; the copy is the old copy of the same frame without the text, byte for byte;
    # only byte 17 bits 3-7 and the checksum differ from the old copy of the frame with 26
    for long in (False, True):
      ccnc = {**CAMERA, "SOUNDS_4": 0}
      new = self._copy(ccnc, long=long)
      self.assertEqual(self._text_sound(new), (0, 0))
      self.assertEqual(new, self._old({**ccnc, "ALERTS_3": 0}, long=long))
      old = self._old(ccnc, long=long)
      self.assertEqual(self._text_sound(old), (KEEP_HANDS_ON, 0))
      self.assertLessEqual({i for i in range(32) if new[i] != old[i]}, {0, 1, 17})
      self.assertEqual(new[17] ^ old[17], KEEP_HANDS_ON << 3)

  def test_double_chime_cleared_with_the_text(self):
    # (2) 26 with the double chime: both 0 (no text left for the kova_stocklfachime_1209 check); the old copy kept both
    for long in (False, True):
      new = self._copy(CAMERA, long=long)
      self.assertEqual(self._text_sound(new), (0, 0))
      self.assertEqual(new, self._old({**CAMERA, "ALERTS_3": 0}, long=long))
      self.assertEqual(self._text_sound(self._old(CAMERA, long=long)), (KEEP_HANDS_ON, 2))

  def test_chime_stays_with_a_text_left(self):
    # (3) another text stays: 26 goes, the double chime stays
    for text, long in itertools.product(TEXTS_LEFT, (False, True)):
      new = self._copy({**CAMERA, **text}, long=long)
      self.assertEqual(self._text_sound(new), (0, 2), text)
      self.assertEqual(new, self._old({**CAMERA, **text, "ALERTS_3": 0}, long=long), text)

  def test_not_steering_as_before(self):
    # (4)(10) openpilot does not steer, or clear_hands_on alone off: 26 and the chime as before, byte for byte
    for long, sound in itertools.product((False, True), (0, 2)):
      ccnc = {**CAMERA, "SOUNDS_4": sound}
      # (CC.latActive without the green icon the copy clears 26 but panda keeps the camera's: the panda test (8))
      for kwargs in (dict(steering=False), dict(clear_hands_on=False)):
        new = self._copy(ccnc, long=long, **kwargs)
        self.assertEqual(new, self._old(ccnc, long=long, **kwargs), kwargs)
        self.assertEqual(self._text_sound(new), (KEEP_HANDS_ON, sound), kwargs)

  def test_other_values_as_before(self):
    # (5) every other ALERTS_3 value: the copy as before (also the listed ADAS texts with openpilot longitudinal)
    for value, green, steering, long in itertools.product(OTHER_VALUES, (True, False), (True, False), (False, True)):
      ccnc = {**CAMERA, "ALERTS_3": value}
      self.assertEqual(self._copy(ccnc, green=green, steering=steering, long=long),
                       self._old(ccnc, green=green, steering=steering, long=long), (value, green, steering, long))

  def test_flag_off_as_before(self):
    # (9) without the flag every copy as before, also while openpilot steers
    for steering, long, sound in itertools.product((True, False), (False, True), (0, 2)):
      ccnc = {**CAMERA, "SOUNDS_4": sound}
      new = self._copy(ccnc, green=False, steering=steering, long=long)
      self.assertEqual(new, self._old(ccnc, green=False, steering=steering, long=long))
      self.assertEqual(self._text_sound(new), (KEEP_HANDS_ON, sound))

  def test_only_this_change(self):
    # random frames and arguments: the copy is the old copy, or (flag, clear_hands_on and 26) the old copy without the text
    rng = random.Random(1214)
    texts = [0, 0, 0, 1, 2, 3, 6, 8, 17, 21, 26, 26]
    for _ in range(400):
      ccnc = {**CAMERA, "COUNTER": rng.randrange(256), "LFA_ICON": rng.randrange(4), "SOUNDS_4": rng.choice((0, 2, 2, 3)),
              "SOUNDS_2": rng.choice((0, 3)), "ALERTS_1": rng.choice((0, 0, 0, 1)), "ALERTS_2": rng.choice(texts),
              "ALERTS_3": rng.choice(texts), "ALERTS_4": rng.choice((0, 0, 1, 16, 3)), "ALERTS_5": rng.choice((0, 0, 3, 2))}
      kwargs = dict(green=rng.random() < 0.7, steering=rng.random() < 0.7, long=rng.random() < 0.5,
                    clear_hands_on=rng.random() < 0.8, stock_hands_off=rng.random() < 0.3)
      new = self._copy(ccnc, **kwargs)
      if kwargs["green"] and kwargs["clear_hands_on"] and ccnc["ALERTS_3"] == KEEP_HANDS_ON:
        self.assertEqual(new, self._old({**ccnc, "ALERTS_3": 0}, **kwargs), (ccnc, kwargs))
        self.assertEqual(self._signals(new)["ALERTS_3"], 0)
      else:
        self.assertEqual(new, self._old(ccnc, **kwargs), (ccnc, kwargs))


if __name__ == "__main__":
  unittest.main()
