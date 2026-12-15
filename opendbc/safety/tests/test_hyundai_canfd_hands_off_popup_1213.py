#!/usr/bin/env python3
# KOVA kova_handsoffpop_1213 (janpoo 12/13 23:46:07 'ㄱ만 적용해도 될것같은데?', 12/14 00:02:27 '좋아', 00:40:51 '추천대로하자' = decision 3 B):
# panda LFAHDA_CLUSTER 0x1E0 with ALT_EXP_STOCK_LFA_GREEN (Hyundai CAN FD angle steering). While openpilot steers (a fresh host green
# copy with lateral control, the green LFA_ICON condition) the camera hands-off popup HDA_InfoPUDis (32|3) 5 and 6 goes as 0, and
# HDA_LFA_WrnSnd (49|2) always as 0, with or without the popup. Every other value and field, and every frame while openpilot does not
# steer: as before (the LFA_ICON rule of kova_lfamatch2_1209, the camera counter, the checksum redone). Flag off: as before. New tests
# only (the one changed expectation of the old tests, decision 2 A, is in test_hyundai_canfd_stock_lfa_1208.py).
# KOVA kova_handsoffpop_1213: 판다 0x1E0 손 놓음 팝업 새 시험(조향 중 5·6 → 0·추가 경고음 늘 0 / 그 밖 값·조향 아닐 때·비트 끔 = 그대로).
import itertools
import unittest

from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.test_hyundai_canfd as base_tests
import opendbc.safety.tests.test_hyundai_canfd_stock_lfa_1208 as lfa1208

HOST_MAX_AGE_US = lfa1208.LFAHDA_HOST_MAX_AGE_US
lfahda_icon = lfa1208.lfahda_icon
POPUPS = (5, 6)
FILLS = (0x00, 0xFF, 0xA5)


def popup(dat):
  return dat[4] & 0x7


def wrn_snd(dat):
  return (dat[6] >> 1) & 0x3


def with_checksum(dat):
  dat = bytearray(dat)
  chk = hkg_can_fd_checksum(0x1E0, None, dat)
  dat[0], dat[1] = chk & 0xFF, (chk >> 8) & 0xFF
  return bytes(dat)


def camera_bytes(counter, popup_value, wrn, icon, fill=0x00):
  """A camera LFAHDA_CLUSTER from its bits (bit 50 of HDA_LFA_WrnSnd has no field in our DBC): the counter (byte 2), HDA_InfoPUDis
  (byte 4 bits 0-2), LFA_ICON (byte 5 bit 7, byte 6 bit 0), HDA_LFA_WrnSnd (byte 6 bits 1-2), every other bit from fill."""
  dat = bytearray([fill] * 16)
  dat[2] = counter & 0xFF
  dat[4] = (dat[4] & 0xF8) | (popup_value & 0x7)
  dat[5] = (dat[5] & 0x7F) | ((icon & 1) << 7)
  dat[6] = (dat[6] & 0xF8) | ((wrn & 0x3) << 1) | ((icon >> 1) & 1)
  return with_checksum(dat)


def old_rule(dat, steering):
  """The cluster frame before (kova_lfamatch2_1209): only LFA_ICON, green while openpilot steers, else green and blink gray."""
  icon = lfahda_icon(dat)
  shown = 2 if steering else (1 if icon in (2, 3) else icon)
  if shown == icon:
    return bytes(dat)
  out = bytearray(dat)
  out[5] = (out[5] & 0x7F) | ((shown & 1) << 7)
  out[6] = (out[6] & 0xFE) | ((shown >> 1) & 1)
  return with_checksum(out)


def new_rule(dat, steering):
  """kova_handsoffpop_1213: the old rule, and while openpilot steers the popup 5 and 6 as 0 and the chime always as 0."""
  out = bytearray(old_rule(dat, steering))
  if steering and (popup(dat) in POPUPS or wrn_snd(dat) != 0):
    if popup(dat) in POPUPS:
      out[4] &= 0xF8
    out[6] &= 0xF9
    return with_checksum(out)
  return bytes(out)


class HandsOffPopupBase(lfa1208.StockLfaGreenBase):
  def _forward_raw(self, t_us, dat):
    """A camera LFAHDA_CLUSTER (raw bytes) on its way to the cluster: (bytes the cluster gets, replaced)."""
    self.safety.set_timer(t_us)
    msg = libsafety_py.make_CANPacket(0x1E0, 2, dat)
    self.assertEqual(self.safety.safety_fwd_hook(2, 0x1E0), 0)
    self._rx(msg)
    out = libsafety_py.make_CANPacket(0x1E0, 2, dat)
    replaced = self.safety.safety_fwd_replace(msg, out)
    return bytes(out[0].data[0:16]), replaced

  def _state(self, name):
    """Sets up one panda state, returns (time of the camera frame, openpilot steers)."""
    self.setUp()
    if name == "steering":
      self.safety.set_controls_allowed(True)
      self.assertTrue(self._lfahda_keep(1_000_000, 1, LFA_ICON=2))
      return 1_010_000, True
    if name == "steering_age_limit":
      self.safety.set_controls_allowed(True)
      self.assertTrue(self._lfahda_keep(1_000_000, 1, LFA_ICON=2))
      return 1_000_000 + HOST_MAX_AGE_US - 1, True
    if name == "host_gray":
      self.safety.set_controls_allowed(True)
      self.assertTrue(self._lfahda_keep(1_000_000, 1, LFA_ICON=1))
      return 1_010_000, False
    if name == "no_host":
      self.safety.set_controls_allowed(True)
      return 1_010_000, False
    if name == "host_old":
      self.safety.set_controls_allowed(True)
      self.assertTrue(self._lfahda_keep(1_000_000, 1, LFA_ICON=2))
      return 1_000_000 + HOST_MAX_AGE_US, False
    if name == "control_ended":
      self.safety.set_controls_allowed(True)
      self.assertTrue(self._lfahda_keep(1_000_000, 1, LFA_ICON=2))
      self.safety.set_controls_allowed(False)
      return 1_010_000, False
    if name == "never_allowed":
      self.safety.set_controls_allowed(False)
      self.assertFalse(self._lfahda_keep(1_000_000, 1, LFA_ICON=2))
      return 1_010_000, False
    raise ValueError(name)


STEERING = ("steering", "steering_age_limit")
NOT_STEERING = ("host_gray", "no_host", "host_old", "control_ended", "never_allowed")


class TestHandsOffPopupOn(HandsOffPopupBase):
  """ALT_EXP_STOCK_LFA_GREEN set."""

  def _check(self, state, popup_value, wrn, icon, fill, counter=7):
    t_us, steering = self._state(state)
    dat = camera_bytes(counter, popup_value, wrn, icon, fill)
    out, replaced = self._forward_raw(t_us, dat)
    msg = f"{state} popup {popup_value} wrn {wrn} icon {icon} fill {fill:#x}"
    self.assertEqual(out, new_rule(dat, steering), msg)
    self.assertEqual(replaced, out != dat, msg)
    # (6) the checksum is right, the camera counter stays, only the checksum, popup, icon and chime bytes may change
    self.assertEqual(int.from_bytes(out[0:2], "little"), hkg_can_fd_checksum(0x1E0, None, bytearray(out)), msg)
    self.assertEqual(out[2], dat[2], msg)
    self.assertTrue({i for i in range(16) if out[i] != dat[i]} <= {0, 1, 4, 5, 6}, msg)
    for i, mask in ((4, 0xF8), (5, 0x7F), (6, 0xF8)):
      self.assertEqual(out[i] & mask, dat[i] & mask, msg)
    return out, steering

  def test_popup_cleared_while_steering(self):
    # (1) while openpilot steers HDA_InfoPUDis 5 and 6 go as 0, the LFA_ICON green as before
    for state, value, icon, fill in itertools.product(STEERING, POPUPS, range(4), FILLS):
      out, _ = self._check(state, value, 0, icon, fill)
      self.assertEqual(popup(out), 0)
      self.assertEqual(lfahda_icon(out), 2)

  def test_chime_cleared_while_steering(self):
    # (2) decision 3 B: while openpilot steers HDA_LFA_WrnSnd 1, 2 and 3 go as 0 with every HDA_InfoPUDis (also 0), the popup
    # values other than 5 and 6 stay; while openpilot does not steer the chime stays
    for state, wrn, icon in itertools.product(STEERING, (1, 2, 3), range(4)):
      for value in range(8):
        out, _ = self._check(state, value, wrn, icon, 0x00)
        self.assertEqual(wrn_snd(out), 0, (state, value, wrn))
        self.assertEqual(popup(out), 0 if value in POPUPS else value, (state, value, wrn))
    for state, value, wrn in itertools.product(NOT_STEERING, range(8), (1, 2, 3)):
      out, _ = self._check(state, value, wrn, 1, 0x00)
      self.assertEqual((popup(out), wrn_snd(out)), (value, wrn), (state, value, wrn))

  def test_not_steering_bytes_as_before(self):
    # (3) openpilot does not steer: every value goes as before, byte for byte (the LFA_ICON rule only)
    for state, value, wrn, icon in itertools.product(NOT_STEERING, range(8), range(4), range(4)):
      t_us, steering = self._state(state)
      self.assertFalse(steering)
      dat = camera_bytes(3, value, wrn, icon, 0xA5)
      out, _ = self._forward_raw(t_us, dat)
      self.assertEqual(out, old_rule(dat, False), (state, value, wrn, icon))
      self.assertEqual((popup(out), wrn_snd(out)), (value, wrn), (state, value, wrn, icon))

  def test_other_popup_values_as_before(self):
    # (4) while openpilot steers HDA_InfoPUDis 0-4 and 7 go as before (byte for byte without the chime; the chime is (2))
    for state, value, wrn, icon, fill in itertools.product(STEERING, (0, 1, 2, 3, 4, 7), range(4), range(4), FILLS):
      t_us, steering = self._state(state)
      dat = camera_bytes(5, value, wrn, icon, fill)
      out, _ = self._forward_raw(t_us, dat)
      self.assertEqual(out, new_rule(dat, steering), (state, value, wrn, icon, fill))
      self.assertEqual(popup(out), value, (state, value, wrn, icon, fill))
      if wrn == 0:
        self.assertEqual(out, old_rule(dat, steering), (state, value, wrn, icon, fill))

  def test_lfa_icon_rule_as_before(self):
    # (5) the LFA_ICON of every frame is the one of the old rule, with or without the popup
    for state, value, icon in itertools.product(STEERING + NOT_STEERING, range(8), range(4)):
      t_us, steering = self._state(state)
      dat = camera_bytes(9, value, 1, icon, 0x00)
      out, _ = self._forward_raw(t_us, dat)
      self.assertEqual(lfahda_icon(out), lfahda_icon(old_rule(dat, steering)), (state, value, icon))

  def test_checksum_counter_and_other_bytes(self):
    # (6) every counter, the camera green already shown green: only the popup bits change, a new checksum
    for counter, value, fill in itertools.product((0, 1, 2, 127, 128, 254, 255), POPUPS, FILLS):
      out, _ = self._check("steering", value, 1, 2, fill, counter=counter)
      dat = camera_bytes(counter, value, 1, 2, fill)
      self.assertEqual({i for i in range(16) if out[i] != dat[i]} - {0, 1}, {4, 6})

  def test_popup_follows_steering(self):
    # a popup frame while openpilot steers, then lateral control ends: the next popup frame goes as the camera sent it
    self._state("steering")
    out, _ = self._forward_raw(1_010_000, camera_bytes(1, 6, 1, 1))
    self.assertEqual((popup(out), wrn_snd(out)), (0, 0))
    self.safety.set_controls_allowed(False)
    dat = camera_bytes(2, 6, 1, 1)
    out, _ = self._forward_raw(1_020_000, dat)
    self.assertEqual(out, old_rule(dat, False))
    # a gray copy (openpilot stopped steering): the camera's popup again
    self.safety.set_controls_allowed(True)
    self.assertTrue(self._lfahda_keep(1_030_000, 3, LFA_ICON=1))
    dat = camera_bytes(4, 5, 0, 2)
    out, _ = self._forward_raw(1_040_000, dat)
    self.assertEqual(out, old_rule(dat, False))
    self.assertEqual(popup(out), 5)


class TestHandsOffPopupOff(HandsOffPopupBase):
  """Without ALT_EXP_STOCK_LFA_GREEN the camera frames go as they are."""
  GREEN = False

  def test_flag_off_camera_unchanged(self):
    for allowed, value, wrn, icon in itertools.product((True, False), range(8), range(4), range(4)):
      self.setUp()
      self.safety.set_controls_allowed(allowed)
      self.assertFalse(self._lfahda_keep(1_000_000, 1, LFA_ICON=2))
      dat = camera_bytes(2, value, wrn, icon, 0xA5)
      out, replaced = self._forward_raw(1_010_000, dat)
      self.assertFalse(replaced, (allowed, value, wrn, icon))
      self.assertEqual(out, dat, (allowed, value, wrn, icon))


# only the classes above run here; the inherited safety tests run in test_hyundai_canfd.py
for _cls in (HandsOffPopupBase, TestHandsOffPopupOn, TestHandsOffPopupOff):
  for _name in dir(base_tests.TestHyundaiCanfdAngleSteering):
    if _name.startswith("test") and _name not in _cls.__dict__:
      setattr(_cls, _name, None)
del _cls, _name


if __name__ == "__main__":
  unittest.main()
