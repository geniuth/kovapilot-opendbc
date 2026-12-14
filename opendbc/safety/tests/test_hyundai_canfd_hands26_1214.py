#!/usr/bin/env python3
# KOVA kova_hands26_1214 (janpoo 12/14 09:23:06 'A', 09:23:31 '난 이 26번 알림을 지우라고 했던것이거든'): panda CCNC_0x161 with
# ALT_EXP_STOCK_LFA_GREEN (Hyundai CAN FD angle steering). While openpilot steers by the green LFA_ICON condition (lateral control,
# a fresh kept host copy and that copy's LFA_ICON green) the camera's ALERTS_3 26 'keep hands on steering wheel' (139|5, byte 17
# bits 3-7) goes to the cluster as 0; with no text left the double chime (SOUNDS_4 2) then goes by the kova_stocklfachime_1209
# rule. Every other ALERTS_3 value, every other bit, and every frame without the flag, lateral control, a fresh copy or a green
# copy: as before (26 like any text panda never clears, e.g. 17), the camera counter, the checksum redone. New tests only (the one
# changed expectation of the old tests is in opendbc/car/hyundai/tests/test_hyundai_stock_lfa_chime_1209.py).
# KOVA kova_hands26_1214: 판다 0x161 ALERTS_3 26 새 시험(코바 조향 중 = 사본 LFA 초록 → 26 0·글 없으면 두 번 울림 0 / 그 밖 = 그대로).
import itertools
import types
import unittest

from opendbc.can import CANPacker
from opendbc.car.hyundai.hyundaicanfd import CCNC_ADAS_TEXTS, create_ccnc_hands_on_cleared, hkg_can_fd_checksum
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.test_hyundai_canfd as base_tests

KEEP_HANDS_ON = 26
# the camera frame at the lane change start (rlog 00000819 seg66 08:30:40.45): LFA green, ALERTS_3 26, the double chime
CAMERA = {"SETSPEED": 3, "SETSPEED_HUD": 2, "DISTANCE_CAR": 2, "SETSPEED_SPEED": 60, "LFA_ICON": 2, "HDA_ICON": 2,
          "LKA_ICON": 1, "FCA_ICON": 0, "ALERTS_1": 0, "ALERTS_2": 0, "ALERTS_3": KEEP_HANDS_ON, "ALERTS_4": 0, "ALERTS_5": 0,
          "SOUNDS_1": 0, "SOUNDS_2": 0, "SOUNDS_3": 0, "SOUNDS_4": 2}
# its host copy while openpilot steers (hyundaicanfd.py create_ccnc_hands_on_cleared): LFA green, the text and the chime 0
COPY = {**CAMERA, "ALERTS_3": 0, "SOUNDS_4": 0}
# other bits in the camera frame (lane lines, gap, NAV and LCA icons, sounds and MUTE that no rule here changes)
OTHERS = ({}, {"LANELINE_LEFT": 2, "LANELINE_RIGHT": 3, "DISTANCE": 3, "NAV_ICON": 2, "LCA_LEFT_ICON": 1, "SOUNDS_1": 3, "MUTE": 1})
# texts that stay on the cluster with 26 (panda clears none of them: ALERTS_1 1, ALERTS_2 9 from the copy, ALERTS_4 3, ALERTS_5 2)
TEXTS_LEFT = ({"ALERTS_1": 1}, {"ALERTS_4": 3}, {"ALERTS_5": 2}, {"ALERTS_2": 9})
OTHER_VALUES = (1, 2, 8, 10, 17, 18, 19, 25, 27, 28, 31)
FIELDS = {"ALERTS_1": (128, 6), "ALERTS_2": (134, 5), "ALERTS_3": (139, 5), "ALERTS_4": (144, 8), "ALERTS_5": (152, 5),
          "SOUNDS_2": (164, 4), "SOUNDS_4": (172, 3)}
# panda states: (lateral control at the copy, copy LFA_ICON or None = no copy, copy age us, lateral control at the frame)
STATES = {
  "steering": (True, 2, 20_000, True),
  "steering_age_limit": (True, 2, base_tests.TestHyundaiCanfdAngleSteering.CCNC_HOST_MAX_AGE_US - 1, True),
  "host_gray": (True, 1, 20_000, True),  # (8) control and a fresh copy, but openpilot does not steer: gray
  "host_white": (True, 3, 20_000, True),
  "host_hidden": (True, 0, 20_000, True),
  "no_host": (True, None, 20_000, True),
  "host_old": (True, 2, base_tests.TestHyundaiCanfdAngleSteering.CCNC_HOST_MAX_AGE_US, True),
  "control_ended": (True, 2, 20_000, False),
  "never_allowed": (False, 2, 20_000, False),
}
STEERING = ("steering", "steering_age_limit")
NOT_GREEN = ("host_gray", "host_white", "host_hidden")
NOT_STEERING = NOT_GREEN + ("no_host", "host_old", "control_ended", "never_allowed")


def field(dat, name):
  start, size = FIELDS[name]
  return (int.from_bytes(dat, "little") >> start) & ((1 << size) - 1)


def with_alerts_3(dat, value):
  """dat with ALERTS_3 = value and the checksum redone: the frame the cluster got before for value, from the frame of a value
  that no rule changes (17)."""
  out = bytearray(dat)
  out[17] = (out[17] & 0x07) | ((value & 0x1F) << 3)
  chk = hkg_can_fd_checksum(0x161, None, out)
  out[0], out[1] = chk & 0xFF, (chk >> 8) & 0xFF
  return bytes(out)


class Hands26Base:
  GREEN = True
  LONG = False

  def setUp(self):
    super().setUp()
    if self.GREEN:
      self.safety.set_alternative_experience(ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN)

  def _out(self, state, camera=None, copy=None, counter=3, copy_msg=None):
    """A fresh panda in that state: a camera frame, the host copy (kept like the firmware), then the next camera frame on its way
    to the cluster. Returns (bytes the cluster gets, copy accepted)."""
    allowed, icon, age, forward_allowed = STATES[state]
    self.setUp()
    self.safety.set_controls_allowed(allowed)
    cam = {**CAMERA, **(camera or {})}
    self._ccnc_frame(1_000_000, 1, 2, **cam)
    accepted = None
    if icon is not None:
      msg = copy_msg if copy_msg is not None else self._ccnc_stock_msg(2, 0, **{**COPY, "LFA_ICON": icon, **(copy or {})})
      accepted = self._ccnc_keep(1_010_000, msg)
    self.safety.set_controls_allowed(forward_allowed)
    dat, _, _ = self._ccnc_frame(1_010_000 + age, counter, 2, **cam)
    self.assertEqual(int.from_bytes(dat[0:2], "little"), hkg_can_fd_checksum(0x161, None, bytearray(dat)))
    return dat, accepted

  def _before(self, state, camera=None, copy=None, value=KEEP_HANDS_ON, counter=3):
    """The frame the cluster got before for ALERTS_3 value (any value but 26 is as before here; 26 was kept like 17)."""
    cam = {**CAMERA, **(camera or {})}
    if self.LONG and value in CCNC_ADAS_TEXTS["ALERTS_3"]:
      return self._out(state, {**cam, "ALERTS_3": 0}, copy, counter)[0]
    return with_alerts_3(self._out(state, {**cam, "ALERTS_3": 17}, copy, counter)[0], value)


class Hands26OnCases(Hands26Base):
  def test_cleared_while_steering(self):
    # (1) while openpilot steers 26 goes as 0: the frame is the one of the same camera frame without the text, byte for byte; only
    # byte 17 bits 3-7 and the checksum differ from before; the counter stays
    for state, sound, others in itertools.product(STEERING, (0, 2), OTHERS):
      camera = {**others, "SOUNDS_4": sound}
      dat, accepted = self._out(state, camera)
      self.assertTrue(accepted, state)
      self.assertEqual(field(dat, "ALERTS_3"), 0, (state, sound))
      self.assertEqual(dat, self._out(state, {**camera, "ALERTS_3": 0})[0], (state, sound))
      before = self._before(state, camera)
      self.assertEqual(field(before, "ALERTS_3"), KEEP_HANDS_ON)
      self.assertEqual(field(before, "SOUNDS_4"), sound)
      diff = {i for i in range(32) if dat[i] != before[i]}
      self.assertTrue(diff <= ({0, 1, 17} if sound == 0 else {0, 1, 17, 21}), (state, sound, diff))
      self.assertEqual(dat[17] ^ before[17], KEEP_HANDS_ON << 3, (state, sound))

  def test_double_chime_cleared_with_the_text(self):
    # (2) 26 and the double chime, the copy took the chime down: both 0 (kova_stocklfachime_1209 rule after the text)
    for state, counter in itertools.product(STEERING, (0, 1, 128, 255)):
      dat, _ = self._out(state, counter=counter)
      self.assertEqual((field(dat, "ALERTS_3"), field(dat, "SOUNDS_4")), (0, 0), (state, counter))
      self.assertEqual(dat[2], counter)
    # a copy with the chime keeps it (the host can never make or keep down a sound by itself)
    dat, _ = self._out("steering", copy={"SOUNDS_4": 2})
    self.assertEqual((field(dat, "ALERTS_3"), field(dat, "SOUNDS_4")), (0, 2))

  def test_chime_stays_with_a_text_left(self):
    # (3) another text stays: 26 goes, the double chime stays
    for state, text in itertools.product(STEERING, TEXTS_LEFT):
      copy = text if "ALERTS_2" in text else None
      dat, _ = self._out(state, text, copy)
      self.assertEqual((field(dat, "ALERTS_3"), field(dat, "SOUNDS_4")), (0, 2), (state, text))
      self.assertEqual(dat, self._out(state, {**text, "ALERTS_3": 0}, copy)[0], (state, text))

  def test_not_steering_as_before(self):
    # (4)(6) openpilot does not steer (no copy, an old copy, control ended or never allowed, or a copy not green): 26 and the
    # chime as before, byte for byte
    for state, sound, others in itertools.product(NOT_STEERING, (0, 2), OTHERS):
      camera = {**others, "SOUNDS_4": sound}
      dat, _ = self._out(state, camera)
      self.assertEqual(dat, self._before(state, camera), (state, sound))
      self.assertEqual((field(dat, "ALERTS_3"), field(dat, "SOUNDS_4")), (KEEP_HANDS_ON, sound), (state, sound))

  def test_copy_not_green_keeps_text_and_chime(self):
    # (8) lateral control and a fresh copy, but its LFA_ICON gray, white or hidden (the host does not steer): the camera 26 and
    # double chime go as before, with the copy of openpilot not steering (text and chime as the camera's) and with a copy that
    # took both down (CC.latActive without the green icon)
    for state, copy in itertools.product(NOT_GREEN, ({"ALERTS_3": KEEP_HANDS_ON, "SOUNDS_4": 2}, {})):
      dat, accepted = self._out(state, copy=copy)
      self.assertTrue(accepted, (state, copy))
      self.assertEqual((field(dat, "ALERTS_3"), field(dat, "SOUNDS_4")), (KEEP_HANDS_ON, 2), (state, copy))
      self.assertEqual(dat, self._before(state, copy=copy), (state, copy))

  def test_other_values_as_before(self):
    # (5) every other ALERTS_3 value goes as before (with openpilot longitudinal a listed one 0, the others stay)
    for state, value, sound in itertools.product(STEERING + NOT_STEERING, OTHER_VALUES, (0, 2)):
      camera = {"ALERTS_3": value, "SOUNDS_4": sound}
      dat, _ = self._out(state, camera)
      self.assertEqual(dat, self._before(state, {"SOUNDS_4": sound}, value=value), (state, value, sound))

  def test_copy_and_panda_pair(self):
    # (7) the copy kovapilot makes (create_ccnc_hands_on_cleared, as carcontroller: lateral_active = the green LFA_ICON,
    # clear_hands_on = CC.latActive) and the frame the cluster gets from panda have the same texts and sounds
    packer = CANPacker("hyundai_canfd_generated")
    can = types.SimpleNamespace(ECAN=0)
    for steering, sound, text in itertools.product((True, False), (0, 2), ({}, ) + TEXTS_LEFT + ({"ALERTS_2": 1, "SOUNDS_2": 3},)):
      camera = {**CAMERA, "SOUNDS_4": sound, **text}
      ccnc = self._ccnc_values(1, **camera)
      _, copy, _ = create_ccnc_hands_on_cleared(packer, can, dict(ccnc), lateral_active=steering, clear_hands_on=steering,
                                                clear_lane_change_prompt=steering, clear_adas_texts=self.LONG,
                                                stock_lfa_green=True)
      self.assertEqual(copy[28] & 0xF, 2 if steering else 1)
      dat, accepted = self._out("steering", camera, copy_msg=libsafety_py.make_CANPacket(0x161, 0, bytes(copy)))
      self.assertTrue(accepted, (steering, sound, text))
      for name in FIELDS:
        self.assertEqual(field(dat, name), field(copy, name), (steering, sound, text, name))
      self.assertEqual(field(dat, "ALERTS_3"), 0 if steering else KEEP_HANDS_ON)

  def test_follows_steering(self):
    # 26 while openpilot steers, then a gray copy, then lateral control ends: the camera's 26 again
    self._out("steering")
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._ccnc_keep(1_040_000, self._ccnc_stock_msg(4, 0, **{**COPY, "LFA_ICON": 1})))
    dat, _, _ = self._ccnc_frame(1_060_000, 5, 2, **CAMERA)
    self.assertEqual((field(dat, "ALERTS_3"), field(dat, "SOUNDS_4")), (KEEP_HANDS_ON, 2))
    self.assertTrue(self._ccnc_keep(1_080_000, self._ccnc_stock_msg(6, 0, **COPY)))
    dat, _, _ = self._ccnc_frame(1_100_000, 7, 2, **CAMERA)
    self.assertEqual((field(dat, "ALERTS_3"), field(dat, "SOUNDS_4")), (0, 0))
    self.safety.set_controls_allowed(False)
    dat, _, _ = self._ccnc_frame(1_120_000, 8, 2, **CAMERA)
    self.assertEqual((field(dat, "ALERTS_3"), field(dat, "SOUNDS_4")), (KEEP_HANDS_ON, 2))


class Hands26OffCases(Hands26Base):
  GREEN = False

  def test_flag_off_as_before(self):
    # (9) without ALT_EXP_STOCK_LFA_GREEN 26 and the chime go as before in every state, also with a green copy and control
    for state, sound in itertools.product(STEERING + NOT_STEERING, (0, 2)):
      camera = {"SOUNDS_4": sound}
      dat, _ = self._out(state, camera)
      self.assertEqual(dat, self._before(state, camera), (state, sound))
      self.assertEqual((field(dat, "ALERTS_3"), field(dat, "SOUNDS_4")), (KEEP_HANDS_ON, sound), (state, sound))


class TestHands26On(Hands26OnCases, base_tests.TestHyundaiCanfdAngleSteering):
  pass


class TestHands26LongOn(Hands26OnCases, base_tests.TestHyundaiCanfdAngleSteeringLong):
  LONG = True


class TestHands26Off(Hands26OffCases, base_tests.TestHyundaiCanfdAngleSteering):
  pass


class TestHands26LongOff(Hands26OffCases, base_tests.TestHyundaiCanfdAngleSteeringLong):
  LONG = True


# only the cases above run here; the inherited safety tests run in test_hyundai_canfd.py
for _cls, _cases in ((TestHands26On, Hands26OnCases), (TestHands26LongOn, Hands26OnCases), (TestHands26Off, Hands26OffCases),
                     (TestHands26LongOff, Hands26OffCases)):
  for _name in dir(_cls):
    if _name.startswith("test") and _name not in _cases.__dict__:
      setattr(_cls, _name, None)
del _cls, _cases, _name


if __name__ == "__main__":
  unittest.main()
