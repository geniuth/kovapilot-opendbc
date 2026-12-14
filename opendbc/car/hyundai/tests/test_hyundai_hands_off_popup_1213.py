#!/usr/bin/env python3
# KOVA kova_handsoffpop_1213 (janpoo 12/13 23:46:07 'ㄱ만 적용해도 될것같은데?', 12/14 00:02:27 '좋아', 00:40:51 '추천대로하자' = decision 3 B):
# the host LFAHDA_CLUSTER 0x1E0 copy (create_lfahda_cluster_copy, ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN): while openpilot steers
# (clear_hands_off = CC.latActive, the CCNC_0x161 ALERTS_2 condition) the camera hands-off popup HDA_InfoPUDis (32|3, our DBC
# NEW_SIGNAL_1) 5 and 6 as 0, and HDA_LFA_WrnSnd (49|2, our DBC NEW_SIGNAL_3 = bit 49) always as 0; otherwise the copy as before.
# New tests only; the old car tests are unchanged.
# KOVA kova_handsoffpop_1213: 0x1E0 사본 새 시험(조향 중 팝업 5·6 → 0·추가 경고음 늘 0 / 그 밖 = 그대로).
import itertools
import math
import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car.hyundai.hyundaicanfd import LFAHDA_HANDS_OFF_POPUPS, create_lfahda_cluster_copy, hkg_can_fd_checksum
from opendbc.car.hyundai.tests import test_hyundai
from opendbc.safety import ALTERNATIVE_EXPERIENCE

DBC_NAME = "hyundai_canfd_generated"
CAMERA = {"COUNTER": 17, "HDA_ICON": 1, "NEW_SIGNAL_2": 1, "NEW_SIGNAL_4": 1, "NEW_SIGNAL_5": 0}


def popup(dat):
  return dat[4] & 0x7


def wrn_snd(dat):
  return (dat[6] >> 1) & 0x3


def lfahda_icon(dat):
  return ((dat[5] >> 7) & 1) | ((dat[6] & 1) << 1)


class TestHandsOffPopupCopy(unittest.TestCase):
  def setUp(self):
    self.controller, self.CS, self.CC = test_hyundai.TestHyundaiCanFDAngleCommand._angle_controller(10 / 3.6)
    self.CAN = self.controller.CAN
    self.packer = CANPacker(DBC_NAME)

  def _values(self, dat):
    parser = CANParser(DBC_NAME, [("LFAHDA_CLUSTER", math.nan)], 0)
    parser.update([(1, [(0x1E0, dat, 0)])])
    return parser.vl["LFAHDA_CLUSTER"]

  def _copy(self, camera, steering, clear):
    address, dat, bus = create_lfahda_cluster_copy(self.packer, self.CAN, camera, steering, clear_hands_off=clear)
    self.assertEqual((address, bus), (0x1E0, self.CAN.ECAN))
    # (6) the checksum is right
    self.assertEqual(int.from_bytes(dat[0:2], "little"), hkg_can_fd_checksum(0x1E0, None, bytearray(dat)))
    return dat

  def test_popups(self):
    self.assertEqual(LFAHDA_HANDS_OFF_POPUPS, (5, 6))

  def test_popup_cleared_while_steering(self):
    # (1) HDA_InfoPUDis 5 and 6 as 0 with clear_hands_off, LFA_ICON as before
    for value, wrn, icon, steering in itertools.product(LFAHDA_HANDS_OFF_POPUPS, (0, 1), range(4), (True, False)):
      camera = CAMERA | {"NEW_SIGNAL_1": value, "NEW_SIGNAL_3": wrn, "LFA_ICON": icon}
      dat = self._copy(camera, steering, True)
      self.assertEqual((popup(dat), wrn_snd(dat)), (0, 0), (value, wrn, icon, steering))
      before = create_lfahda_cluster_copy(self.packer, self.CAN, camera, steering)[1]
      self.assertEqual(lfahda_icon(dat), lfahda_icon(before), (value, wrn, icon, steering))

  def test_chime_cleared_while_steering(self):
    # (2) decision 3 B: NEW_SIGNAL_3 (HDA_LFA_WrnSnd bit 49) as 0 with clear_hands_off for every HDA_InfoPUDis (also 0), the popup
    # values other than 5 and 6 stay; without clear_hands_off (openpilot does not steer) it stays 1
    for value, icon, steering in itertools.product(range(8), range(4), (True, False)):
      camera = CAMERA | {"NEW_SIGNAL_1": value, "NEW_SIGNAL_3": 1, "LFA_ICON": icon}
      dat = self._copy(camera, steering, True)
      self.assertEqual(wrn_snd(dat), 0, (value, icon, steering))
      self.assertEqual(popup(dat), 0 if value in LFAHDA_HANDS_OFF_POPUPS else value, (value, icon, steering))
      self.assertEqual(wrn_snd(self._copy(camera, steering, False)), 1, (value, icon, steering))

  def test_not_steering_as_before(self):
    # (3) clear_hands_off off (openpilot does not steer): the copy byte for byte as before, also the default argument
    for value, wrn, icon, steering in itertools.product(range(8), (0, 1), range(4), (True, False)):
      camera = CAMERA | {"NEW_SIGNAL_1": value, "NEW_SIGNAL_3": wrn, "LFA_ICON": icon}
      before = create_lfahda_cluster_copy(self.packer, self.CAN, camera, steering)
      self.assertEqual(create_lfahda_cluster_copy(self.packer, self.CAN, camera, steering, clear_hands_off=False), before)
      self.assertEqual((popup(before[1]), wrn_snd(before[1])), (value, wrn))

  def test_other_popup_values_as_before(self):
    # (4) HDA_InfoPUDis 0-4 and 7 stay with clear_hands_off (byte for byte without the chime; the chime is (2))
    for value, wrn, icon in itertools.product((0, 1, 2, 3, 4, 7), (0, 1), range(4)):
      camera = CAMERA | {"NEW_SIGNAL_1": value, "NEW_SIGNAL_3": wrn, "LFA_ICON": icon}
      before = create_lfahda_cluster_copy(self.packer, self.CAN, camera, True)[1]
      dat = self._copy(camera, True, True)
      self.assertEqual(popup(dat), value, (value, wrn, icon))
      self.assertEqual(dat, create_lfahda_cluster_copy(self.packer, self.CAN, camera | {"NEW_SIGNAL_3": 0}, True)[1], (value, wrn, icon))
      if wrn == 0:
        self.assertEqual(dat, before, (value, wrn, icon))

  def test_icon_and_other_fields_as_before(self):
    # (5) and (6) only NEW_SIGNAL_1 and NEW_SIGNAL_3 differ from the copy before; the counter and every other field stay
    for value, icon, steering in itertools.product(LFAHDA_HANDS_OFF_POPUPS, range(4), (True, False)):
      camera = CAMERA | {"NEW_SIGNAL_1": value, "NEW_SIGNAL_3": 1, "LFA_ICON": icon}
      new = self._values(self._copy(camera, steering, True))
      old = self._values(create_lfahda_cluster_copy(self.packer, self.CAN, camera, steering)[1])
      changed = {name for name in old if name != "CHECKSUM" and old[name] != new[name]}
      self.assertEqual(changed, {"NEW_SIGNAL_1", "NEW_SIGNAL_3"}, (value, icon, steering))
      self.assertEqual(new["COUNTER"], CAMERA["COUNTER"])

  def _update(self, now_nanos):
    self.CS.out.steeringAngleDeg = self.controller.apply_angle_last
    self.CC.actuators.steeringAngleDeg = 0.0
    _, msgs = self.controller.update(self.CC.as_reader(), self.CS, now_nanos)
    return [m for m in msgs if m[0] == 0x1E0]

  def test_controller_clears_while_lat_active(self):
    # the controller passes CC.latActive (like CCNC_0x161 ALERTS_2): popup 0 while openpilot steers, the camera's otherwise
    self.controller.CP.alternativeExperience |= ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN
    self.controller.stock_lfa_green = None
    self.CS.lfahda_cam = CAMERA | {"NEW_SIGNAL_1": 6, "NEW_SIGNAL_3": 1, "LFA_ICON": 1}
    self.CS.lfahda_cam_nanos = 1_000
    sends = self._update(2_000)
    self.assertEqual(len(sends), 1)
    self.assertEqual((popup(sends[0][1]), wrn_snd(sends[0][1]), lfahda_icon(sends[0][1])), (0, 0, 2))
    self.CC.latActive = False
    self.CS.lfahda_cam = CAMERA | {"COUNTER": 18, "NEW_SIGNAL_1": 6, "NEW_SIGNAL_3": 1, "LFA_ICON": 2}
    self.CS.lfahda_cam_nanos = 3_000
    sends = self._update(4_000)
    self.assertEqual(len(sends), 1)
    self.assertEqual((popup(sends[0][1]), wrn_snd(sends[0][1]), lfahda_icon(sends[0][1])), (6, 1, 1))


if __name__ == "__main__":
  unittest.main()
