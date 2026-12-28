#!/usr/bin/env python3
# KOVA kova_ioniq5fcw2_1228 (janpoo 12/28 23:02:10 글 1587108405619859490 'A', 23:10:26 글 1587110483633377425 'A'): panda side of the car
# MDPS frame (0xEA, bus 0, 24 bytes) that goes to the camera on Hyundai CAN FD without angle steering, now both ways: the copy says
# 'LKA steering active' (MDPS_LkaToiActvSta, byte 6 bits 0-1) as the camera asks. kova_ioniq5mdpslka_1226 made 1 -> 0 without a camera
# request; this adds 0 -> 1 while the newest camera LFA 0x12A (bus 2, 16 bytes, valid checksum, less than 0.1 s old) asks steering
# (ActToiSta, byte 6 bits 4-5, 1, 2 or 3) and the car frame has a valid checksum and MDPS_LkaFailSta (byte 6 bits 6-7) 0. Checksum
# redone, the counter and every other byte stay the car's. Cause: IONIQ 5 rlogs 12/28 0000000a/0000000b, the LFA button also turns the
# camera's own LFA on, it asks steering that panda blocks, the copy says 0 and the camera shows its check 0.55-0.58 s later (3 of 3).
# Every non-angle safety param of the old tests; angle steering does not forward this frame. Helpers here, not imported from the 1226 test.
# KOVA kova_ioniq5fcw2_1228: 판다 새 시험 — 각도 아닌 모든 꼴에서 카메라로 가는 차 MDPS 'LKA 조향 중' 0 → 1(카메라 0x12A 맞는 장·0.1초 안·
# 요청 있음 ∧ 차 장 검사값 맞음·MDPS 고장 0 일 때만, 검사값 다시, 카운터·다른 바이트 그대로). 1 → 0(12/26) 그대로, 그 밖엔 차 것 그대로.
import unittest

from opendbc.car.hyundai.hyundaicanfd import hkg_can_fd_checksum
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from opendbc.car.structs import CarParams
from opendbc.safety.tests.libsafety import libsafety_py
import opendbc.safety.tests.test_hyundai_canfd as base_tests

F = HyundaiSafetyFlags
MODE = CarParams.SafetyModel.hyundaiCanfd
MAX_AGE_US = 100_000  # HYUNDAI_CANFD_MDPS_CAM_LFA_MAX_AGE_US
PERIOD_US = 10_000  # MDPS and camera LFA at 100 Hz
MDPS_LEN = 24
LFA_LEN = 16

# every non-angle safety param the old tests use (test_hyundai_canfd.py): radar/camera SCC x gas/hybrid/EV, with and without
# openpilot longitudinal and the alt buttons, and the HDA2 LKA steering message classes
_EXTRAS = [int(c["EXTRA_SAFETY_PARAM"]) for c in base_tests.ALL_GAS_EV_HYBRID_COMBOS]
TORQUE_PARAMS = []
for _e in _EXTRAS:
  TORQUE_PARAMS += [_e, int(F.CANFD_ALT_BUTTONS) | _e, int(F.LONG) | _e, int(F.LONG) | int(F.CANFD_ALT_BUTTONS) | _e]
TORQUE_PARAMS += [int(base_tests.TestHyundaiCanfdLKASteeringEV.SAFETY_PARAM), int(base_tests.TestHyundaiCanfdLKASteeringHybrid.SAFETY_PARAM),
                  int(base_tests.TestHyundaiCanfdLKASteeringAltEV.SAFETY_PARAM), int(base_tests.TestHyundaiCanfdLKASteeringLongEV.SAFETY_PARAM)]
ANGLE_PARAMS = [int(base_tests.TestHyundaiCanfdAngleSteering.SAFETY_PARAM), int(base_tests.TestHyundaiCanfdAngleSteeringLong.SAFETY_PARAM)]
IONIQ5_PARAM = int(F.EV_GAS) | int(F.LONG) | int(F.CAMERA_SCC)  # 13, IONIQ 5 rlogs 12/28 carParams (panda hyundaiCanfd 13)

# IONIQ 5 rlog 0000000a--47fee3f8d7 segment 13, drive time 819.369~819.619 s (12/28 06:16:43, A1: the LFA button at 819.08 s turned
# openpilot steering off): the camera LFA (bus 2) and the car MDPS (bus 0) in their order. The camera asks steering (ActToiSta 1) from
# 819.4795 s on, the MDPS reports 0 all the time (openpilot no longer steers, fault 0); the camera got 0 then (rlog bus 130).
REAL_1228 = [
  (819.3688, 2, 0x12A, "4915281a800008000000010000640000"), (819.3688, 0, 0xEA, "77e51e10414300000008b30ff3ff0001f3ff000000000000"),
  (819.3792, 2, 0x12A, "6dbd291a800008000000010000640000"), (819.3792, 0, 0xEA, "d03d1f1041430000ff07b30ff3ff0001f3ff000000000000"),
  (819.3882, 2, 0x12A, "20552a1a800008000000010000640000"), (819.3882, 0, 0xEA, "79c62010414300000008b80ff3ff0001f3ff000000000000"),
  (819.3989, 2, 0x12A, "04fd2b1a800008000000010000640000"), (819.3989, 0, 0xEA, "7af12110414300000008b80ff3ff0001f3ff000000000000"),
  (819.4089, 2, 0x12A, "9b952c1a800008000000010000640000"), (819.4089, 0, 0xEA, "7fa82210414300000008b80ff3ff0001f3ff000000000000"),
  (819.4206, 2, 0x12A, "bf3d2d1a800008000000010000640000"), (819.4206, 0, 0xEA, "58372310414300000008b90ff3ff0001f3ff000000000000"),
  (819.4284, 2, 0x12A, "f2d52e1a800008000000010000640000"), (819.4284, 0, 0xEA, "1c5a2410414300000008ba0ff3ff0001f3ff000000000000"),
  (819.4392, 2, 0x12A, "d67d2f1a800008000000010000640000"), (819.4392, 0, 0xEA, "d2c2251041430000ff07b80ff3ff0001f3ff000000000000"),
  (819.4489, 2, 0x12A, "c627301a800008000000010000640000"), (819.4489, 0, 0xEA, "fc12261041430000fe07b70ff3ff0001f3ff000000000000"),
  (819.4593, 2, 0x12A, "e28f311a800008000000010000640000"), (819.4593, 0, 0xEA, "ced5271041430000ff07b70ff3ff0001f3ff000000000000"),
  (819.4691, 2, 0x12A, "af67321a800008000000010000640000"), (819.4691, 0, 0xEA, "97b8281041430000ff07b50ff3ff0001f3ff000000000000"),
  (819.4795, 2, 0x12A, "81fc331a800018000000010000740000"), (819.4795, 0, 0xEA, "584d291041430000fd07ad0ff3ff0001f3ff000000000000"),
  (819.4891, 2, 0x12A, "1e94341a800018000000010000740000"), (819.4891, 0, 0xEA, "94d42a1041430000fe07ab0ff3ff0001f3ff000000000000"),
  (819.4988, 2, 0x12A, "3a3c351a800018000000010000740000"), (819.4988, 0, 0xEA, "8ca32b1041430000fd07a90ff3ff0001f3ff000000000000"),
  (819.5086, 2, 0x12A, "77d4361a800018000000010000740000"), (819.5086, 0, 0xEA, "9f5f2c1041430000fd07a60ff3ff0001f3ff000000000000"),
  (819.5193, 2, 0x12A, "537c371a800018000000010000740000"), (819.5193, 0, 0xEA, "d1802d1041430000fd07a50ff3ff0001f3ff000000000000"),
  (819.5298, 2, 0x12A, "4905381a800018000000010000740000"), (819.5298, 0, 0xEA, "a6d92e1041430000fe07a50ff3ff0001f3ff000000000000"),
  (819.5386, 2, 0x12A, "6dad391a800018000000010000740000"), (819.5386, 0, 0xEA, "e8062f1041430000fe07a60ff3ff0001f3ff000000000000"),
  (819.5486, 2, 0x12A, "20453a1a800018000000010000740000"), (819.5486, 0, 0xEA, "fe1b301041430000fa07a20ff3ff0001f3ff000000000000"),
  (819.5583, 2, 0x12A, "04ed3b1a800018000000010000740000"), (819.5583, 0, 0xEA, "28dc311041430000fd07a20ff3ff0001f3ff000000000000"),
  (819.5691, 2, 0x12A, "9b853c1a800018000000010000740000"), (819.5691, 0, 0xEA, "181a3210414300000008a60ff3ff0001f3ff000000000000"),
  (819.5796, 2, 0x12A, "bf2d3d1a800018000000010000740000"), (819.5796, 0, 0xEA, "a5bb331041430000ff07a90ff3ff0001f3ff000000000000"),
  (819.5886, 2, 0x12A, "f2c53e1a800018000000010000740000"), (819.5886, 0, 0xEA, "ac3e341041430000ff07a90ff3ff0001f3ff000000000000"),
  (819.5987, 2, 0x12A, "d66d3f1a800018000000010000740000"), (819.5987, 0, 0xEA, "e2e1351041430000ff07aa0ff3ff0001f3ff000000000000"),
  (819.6085, 2, 0x12A, "fafd401a800018000000010000740000"), (819.6085, 0, 0xEA, "e7b8361041430000ff07aa0ff3ff0001f3ff000000000000"),
  (819.6192, 2, 0x12A, "de55411a800018000000010000740000"), (819.6192, 0, 0xEA, "fba03710414300000008ac0ff3ff0001f3ff000000000000"),
]


def lka(dat):
  return dat[6] & 0x3


def fail_sta(dat):
  return (dat[6] >> 6) & 0x3


def checksum_ok(addr, dat):
  return int.from_bytes(dat[0:2], "little") == hkg_can_fd_checksum(addr, None, bytearray(dat))


def mdps(value=0, counter=0, seed=5, valid=True, size=MDPS_LEN, fail=0, mid=None):
  """Raw car MDPS bytes: a payload, the counter (byte 2), MDPS_LkaToiActvSta (byte 6 bits 0-1), MDPS_LkaFailSta (byte 6 bits 6-7),
  byte 6 bits 2-5 from the payload unless mid is given, and the checksum (bytes 0-1)."""
  d = bytearray((i * 11 + seed) & 0xFF for i in range(size))
  d[2] = counter & 0xFF
  bits = (d[6] & 0x3C) if mid is None else ((mid & 0xF) << 2)
  d[6] = ((fail & 0x3) << 6) | bits | (value & 0x3)
  chk = hkg_can_fd_checksum(0xEA, None, d) ^ (0 if valid else 0x0100)
  d[0], d[1] = chk & 0xFF, (chk >> 8) & 0xFF
  return bytes(d)


def lfa(act=1, counter=0, seed=9, valid=True, size=LFA_LEN):
  """Raw camera LFA 0x12A bytes: a payload, the counter (byte 2), ActToiSta (byte 6 bits 4-5) and the checksum (bytes 0-1)."""
  d = bytearray((i * 13 + seed) & 0xFF for i in range(size))
  d[2] = counter & 0xFF
  d[6] = (d[6] & 0xCF) | ((act & 0x3) << 4)
  chk = hkg_can_fd_checksum(0x12A, None, d) ^ (0 if valid else 0x0100)
  d[0], d[1] = chk & 0xFF, (chk >> 8) & 0xFF
  return bytes(d)


class MdpsMirrorBase(unittest.TestCase):

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self._hooks(IONIQ5_PARAM)

  def _hooks(self, param, mode=MODE):
    self.assertEqual(self.safety.set_safety_hooks(mode, int(param)), 0)
    self.safety.init_tests()

  def _camera(self, t_us, dat, bus=2, addr=0x12A):
    """A camera frame like panda (fdcan.h): the forwarding decision, then the RX hook."""
    self.safety.set_timer(t_us)
    self.safety.safety_fwd_hook(bus, addr)
    self.safety.safety_rx_hook(libsafety_py.make_CANPacket(addr, bus, dat))

  def _car(self, t_us, dat, bus=0, addr=0xEA):
    """A car frame like panda: the forwarding decision, the RX hook, then the copy it forwards (safety_fwd_replace).
    Returns (destination bus, bytes the other side gets, replaced)."""
    self.safety.set_timer(t_us)
    dest = self.safety.safety_fwd_hook(bus, addr)
    msg = libsafety_py.make_CANPacket(addr, bus, dat)
    self.safety.safety_rx_hook(msg)
    out = libsafety_py.make_CANPacket(addr, bus, dat)
    replaced = bool(self.safety.safety_fwd_replace(msg, out))
    sent = bytes(out[0].data[0:len(dat)])
    if not replaced:
      self.assertEqual(sent, dat)
    return dest, sent, replaced

  def _assert_set(self, dat, sent):
    self.assertEqual(lka(dat), 0)
    self.assertEqual(lka(sent), 1)
    self.assertEqual(sent[6] & 0xFC, dat[6] & 0xFC)  # the other bits of byte 6, the fault bits too
    self.assertEqual(sent[2:6] + sent[7:], dat[2:6] + dat[7:])  # counter and every other byte
    self.assertTrue(checksum_ok(0xEA, sent))
    self.assertFalse(self.safety.safety_redundancy_fault)

  def _pair(self, act=1, value=0, fail=0, cam_age_us=5_000, cam_valid=True, cam_size=LFA_LEN, t_us=1_000_000, mid=None):
    """One camera LFA frame, then one car MDPS frame cam_age_us later. Returns (car bytes, (dest, sent, replaced))."""
    self._camera(t_us, lfa(act, valid=cam_valid, size=cam_size))
    dat = mdps(value, fail=fail, mid=mid)
    return dat, self._car(t_us + cam_age_us, dat)


class TestMdpsMirrorTorqueParams(MdpsMirrorBase):

  def test_param_list(self):
    self.assertEqual(len(TORQUE_PARAMS), 28)
    self.assertEqual(len(set(TORQUE_PARAMS)), 28)
    for param in TORQUE_PARAMS:
      self.assertFalse(param & int(F.CANFD_ANGLE_STEERING), param)
    self.assertIn(IONIQ5_PARAM, TORQUE_PARAMS)

  def test_set_with_a_fresh_camera_request(self):
    # 1: LKA active 0, no MDPS fault and a fresh valid camera LFA asking steering (1, 2, 3) -> 1, checksum redone, the rest the car's
    for param in TORQUE_PARAMS:
      for act in (1, 2, 3):
        with self.subTest(param=param, act=act):
          self._hooks(param)
          dat, (dest, sent, replaced) = self._pair(act=act, value=0)
          self.assertEqual(dest, 2)
          self.assertTrue(replaced)
          self._assert_set(dat, sent)

  def test_no_camera_request_keeps_the_car_value(self):
    # 2: value 0 and the camera asks no steering -> the car's bytes
    for param in TORQUE_PARAMS:
      with self.subTest(param=param):
        self._hooks(param)
        dat, (dest, sent, replaced) = self._pair(act=0, value=0)
        self.assertEqual(dest, 2)
        self.assertFalse(replaced)
        self.assertEqual(sent, dat)

  def test_no_old_or_invalid_camera_frame_keeps_the_car_value(self):
    # 3: value 0 with a request, but no camera frame, one 0.1 s old or older, an invalid checksum or another length -> the car's bytes
    for param in TORQUE_PARAMS:
      with self.subTest(param=param, case="none"):
        self._hooks(param)
        self.assertFalse(self._car(1_000_000, mdps(0))[2])
      for age, want in ((MAX_AGE_US - 1, True), (MAX_AGE_US, False), (MAX_AGE_US + 1, False), (1_000_000, False)):
        with self.subTest(param=param, age=age):
          self._hooks(param)
          self.assertEqual(self._pair(cam_age_us=age)[1][2], want)
      with self.subTest(param=param, case="checksum"):
        self._hooks(param)
        self.assertFalse(self._pair(cam_valid=False)[1][2])
      for size in (8, 12, 20, 24, 32):
        with self.subTest(param=param, size=size):
          self._hooks(param)
          self.assertFalse(self._pair(cam_size=size)[1][2])

  def test_an_invalid_camera_frame_ends_the_valid_one(self):
    for param in TORQUE_PARAMS:
      for bad in (lfa(1, valid=False), lfa(1, size=24)):
        with self.subTest(param=param, size=len(bad)):
          self._hooks(param)
          self._camera(1_000_000, lfa(1))
          self.assertTrue(self._car(1_005_000, mdps(0))[2])
          self._camera(1_010_000, bad)
          self.assertFalse(self._car(1_015_000, mdps(0, counter=1))[2])
          self._camera(1_020_000, lfa(1, counter=2))
          self.assertTrue(self._car(1_025_000, mdps(0, counter=2))[2])

  def test_the_newest_camera_frame_counts(self):
    for param in TORQUE_PARAMS:
      with self.subTest(param=param):
        self._hooks(param)
        self._camera(1_000_000, lfa(1))
        self._camera(1_010_000, lfa(0, counter=1))
        self.assertFalse(self._car(1_015_000, mdps(0))[2])
        self._camera(1_020_000, lfa(2, counter=2))
        self.assertTrue(self._car(1_025_000, mdps(0, counter=1))[2])

  def test_mdps_fault_keeps_the_car_value(self):
    # 4: value 0 with a fresh camera request but MDPS_LkaFailSta 1, 2 or 3 -> the car's bytes; its other byte 6 bits do not count
    for param in TORQUE_PARAMS:
      for fail in (1, 2, 3):
        with self.subTest(param=param, fail=fail):
          self._hooks(param)
          dat, (_, sent, replaced) = self._pair(act=1, value=0, fail=fail)
          self.assertEqual(fail_sta(dat), fail)
          self.assertFalse(replaced)
          self.assertEqual(sent, dat)
      for mid in (0x0, 0x5, 0xA, 0xF):
        with self.subTest(param=param, mid=mid):
          self._hooks(param)
          dat, (_, sent, replaced) = self._pair(act=1, value=0, fail=0, mid=mid)
          self.assertTrue(replaced)
          self._assert_set(dat, sent)

  def test_other_values_keep_the_car_value(self):
    # 5: MDPS_LkaToiActvSta 2 or 3 -> the car's bytes, with or without a camera request
    for param in TORQUE_PARAMS:
      for value in (2, 3):
        for act in (0, 1):
          with self.subTest(param=param, value=value, act=act):
            self._hooks(param)
            dat, (_, sent, replaced) = self._pair(act=act, value=value)
            self.assertFalse(replaced)
            self.assertEqual(sent, dat)

  def test_value_one(self):
    # 6: value 1 with a camera request -> the car's bytes; value 1 without one -> 0 (kova_ioniq5mdpslka_1226 as it was, fault or not)
    for param in TORQUE_PARAMS:
      for act in (1, 2, 3):
        with self.subTest(param=param, act=act):
          self._hooks(param)
          dat, (_, sent, replaced) = self._pair(act=act, value=1)
          self.assertFalse(replaced)
          self.assertEqual(sent, dat)
      for fail in (0, 1):
        with self.subTest(param=param, fail=fail):
          self._hooks(param)
          dat, (_, sent, replaced) = self._pair(act=0, value=1, fail=fail)
          self.assertTrue(replaced)
          self.assertEqual(lka(sent), 0)
          self.assertEqual(sent[6] & 0xFC, dat[6] & 0xFC)
          self.assertEqual(sent[2:6] + sent[7:], dat[2:6] + dat[7:])
          self.assertTrue(checksum_ok(0xEA, sent))

  def test_the_copy_follows_the_request_every_frame(self):
    # 7: 100 Hz for 2 s, the camera request goes 0 <-> 1 and the car value 0 <-> 1: while the camera frame is fresh the copy is
    # the request; the camera stops for 0.2 s in between (frames 120-139): after 0.1 s the car's value
    for param in TORQUE_PARAMS:
      with self.subTest(param=param):
        self._hooks(param)
        last_cam = None
        followed = kept = 0
        for k in range(200):
          t = 1_000_000 + k * PERIOD_US
          act = 1 if (k // 17) % 2 == 0 else 0
          if not 120 <= k < 140:
            self._camera(t, lfa(act, counter=k))
            last_cam = (t, act)
          value = 1 if (k // 23) % 2 == 1 else 0
          dat = mdps(value, counter=k, seed=k)
          t_car = t + 3_000
          dest, sent, replaced = self._car(t_car, dat)
          self.assertEqual(dest, 2)
          fresh = t_car - last_cam[0] < MAX_AGE_US
          want = (1 if last_cam[1] else 0) if fresh else value
          self.assertEqual(lka(sent), want, k)
          self.assertEqual(replaced, want != value, k)
          self.assertTrue(checksum_ok(0xEA, sent), k)
          self.assertEqual(sent[2:6] + sent[7:], dat[2:6] + dat[7:], k)
          followed += fresh
          kept += not fresh
        self.assertEqual((followed, kept), (189, 11))  # frames 129-139 are 0.1 s or more after the camera frame 119
        self.assertFalse(self.safety.safety_redundancy_fault)

  def test_camera_stops_then_the_car_value(self):
    for param in TORQUE_PARAMS:
      with self.subTest(param=param):
        self._hooks(param)
        self._camera(1_000_000, lfa(1))
        results = [self._car(1_000_000 + k * PERIOD_US + 5_000, mdps(0, counter=k))[2] for k in range(15)]
        # frames at 5, 15, ..., 95 ms are less than 0.1 s after the camera frame, the later ones not
        self.assertEqual(results, [True] * 10 + [False] * 5)

  def test_safety_mode_set_again_forgets_the_camera(self):
    for param in TORQUE_PARAMS:
      with self.subTest(param=param):
        self._hooks(param)
        self._camera(1_000_000, lfa(1))
        self._hooks(param)
        self.assertFalse(self._car(1_005_000, mdps(0))[2])

  def test_other_ids_buses_lengths_and_an_invalid_car_frame(self):
    # another id, bus or length, or a car frame with an invalid checksum -> the car's bytes
    for param in TORQUE_PARAMS:
      with self.subTest(param=param):
        self._hooks(param)
        self._camera(1_000_000, lfa(1))
        t = 1_002_000
        for bus in (1, 2):
          self.assertFalse(self._car(t, mdps(0), bus=bus)[2], bus)
        for addr in (0xEB, 0xE9, 0x1EA, 0x12A):
          msg = libsafety_py.make_CANPacket(addr, 0, mdps(0))
          out = libsafety_py.make_CANPacket(addr, 0, mdps(0))
          self.assertFalse(self.safety.safety_fwd_replace(msg, out), hex(addr))
          self.assertEqual(bytes(out[0].data[0:MDPS_LEN]), mdps(0))
        for size in (8, 16, 32):
          self.assertFalse(self._car(t, mdps(0, size=size))[2], size)
        self.assertFalse(self._car(t, mdps(0, valid=False))[2])
        self.assertTrue(self._car(t + 1_000, mdps(0, counter=1))[2])

  def test_relay_malfunction_keeps_the_car_value(self):
    # 8: a relay malfunction -> nothing forwarded and nothing changed
    for param in TORQUE_PARAMS:
      with self.subTest(param=param):
        self._hooks(param)
        self._camera(1_000_000, lfa(1))
        self.safety.set_relay_malfunction(True)
        dest, sent, replaced = self._car(1_005_000, mdps(0))
        self.assertEqual(dest, -1)
        self.assertFalse(replaced)

  def test_real_ioniq5_1228_frames(self):
    # 9: IONIQ 5 rlog 0000000a frames after the LFA button turned openpilot steering off: every car frame while the newest camera
    # frame asks steering goes to the camera as 1 (15), the ones before stay 0 (11)
    t_first = REAL_1228[0][0]
    for param in (IONIQ5_PARAM, *TORQUE_PARAMS):
      with self.subTest(param=param):
        self._hooks(param)
        set_cnt = kept = 0
        cam_act = None
        for t, bus, addr, hx in REAL_1228:
          dat = bytes.fromhex(hx)
          self.assertTrue(checksum_ok(addr, dat), (t, hex(addr)))
          t_us = 2_000_000 + int(round((t - t_first) * 1e6))
          if addr == 0x12A:
            cam_act = (dat[6] >> 4) & 0x3
            self._camera(t_us, dat, bus=bus)
            continue
          self.assertEqual((lka(dat), fail_sta(dat)), (0, 0), t)
          dest, sent, replaced = self._car(t_us, dat, bus=bus)
          self.assertEqual(dest, 2)
          self.assertEqual(replaced, cam_act != 0, t)
          if replaced:
            self._assert_set(dat, sent)
            set_cnt += 1
          else:
            kept += 1
        self.assertEqual((set_cnt, kept), (15, 11))  # the camera asks steering from 819.4795 s on


class TestMdpsMirrorOtherModes(MdpsMirrorBase):

  def test_angle_steering_does_not_forward_or_change(self):
    # angle steering sends its own camera MDPS mirror: the car frame is not forwarded and never changed here
    for param in ANGLE_PARAMS:
      for act, value in ((1, 0), (0, 1), (2, 0)):
        with self.subTest(param=param, act=act, value=value):
          self._hooks(param)
          for k in range(20):
            t = 1_000_000 + k * PERIOD_US
            self._camera(t, lfa(act, counter=k))
            dest, sent, replaced = self._car(t + 3_000, mdps(value, counter=k))
            self.assertEqual(dest, -1)
            self.assertFalse(replaced)

  def test_other_modes_do_not_change(self):
    for mode, param in ((CarParams.SafetyModel.allOutput, 0), (CarParams.SafetyModel.hyundai, 0), (CarParams.SafetyModel.toyota, 0),
                        (CarParams.SafetyModel.noOutput, 0), (CarParams.SafetyModel.tesla, 0)):
      for value in (0, 1):
        with self.subTest(mode=mode, value=value):
          self._hooks(param, mode=mode)
          self._camera(1_000_000, lfa(1 - value))
          dat = mdps(value)
          msg = libsafety_py.make_CANPacket(0xEA, 0, dat)
          out = libsafety_py.make_CANPacket(0xEA, 0, dat)
          self.safety.set_timer(1_005_000)
          self.assertFalse(self.safety.safety_fwd_replace_wanted(msg))
          self.assertFalse(self.safety.safety_fwd_replace(msg, out))
          self.assertEqual(bytes(out[0].data[0:MDPS_LEN]), dat)


if __name__ == "__main__":
  unittest.main()
