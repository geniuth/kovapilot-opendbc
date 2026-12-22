"""KOVA kova_hudcurve_1222 (janpoo 12/22 09:28 'A', 09:52 approved): while openpilot steers with the stock HDA sync, the
cluster lane curvature (CCNC_0x161 LANELINE_CURVATURE: byte 12 bits 4-7 size, byte 13 bit 0 direction) is the camera's
whenever the camera size is not 0 or was not 0 within 2 s (hyundaicanfd.LaneCurvatureSource); only when it has been 0 for
longer (or never was other than 0 since the start) the openpilot curvature (kova_hdaset_1202, hyundaicanfd.ccnc_curvature).

KOVA: 콤마 조향 중 계기판 차선 굽음 = 카메라 굽음 크기가 0 아니면 카메라 값, 0 이 2초 넘게(켠 뒤 늘 0 포함)면 콤마 값."""
import random
import unittest
from unittest import mock

from opendbc.can import CANPacker
from opendbc.car import DT_CTRL
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.carcontroller import CarController
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests import test_hyundai
from opendbc.car.hyundai.tests.test_hyundai_blindspot import STEP_NS
from opendbc.car.hyundai.tests.test_hyundai_hands_on import CHECKSUM_BITS, DBC_NAME, bits, random_ccnc
from opendbc.car.hyundai.tests.test_hyundai_lane_curvature_1202 import CURVATURE_BITS, car_control, raw_curvature
from opendbc.car.hyundai.values import CAR
from opendbc.safety import ALTERNATIVE_EXPERIENCE

LEFT_7 = -0.0021  # the openpilot curvature for (7, 0), raw 7 (test_hyundai_lane_curvature_1202)
OURS = 7


def stock_value(raw):
  """The DBC value of LANELINE_CURVATURE for its raw 5 bits (size + 16 * direction)."""
  return (raw - 32 if raw >= 16 else raw) + 15


def ioniq9(alt_exp, alpha_long=True):
  helper = test_hyundai.TestHyundaiFingerprint
  CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, helper._ioniq9_fingerprint(), helper._ioniq9_fw(), alpha_long, False, False)
  CI = CarInterface(CP)
  CP.alternativeExperience = alt_exp  # card sets the flags after the controller exists
  return CP, CI


def controller(CI) -> CarController:
  assert isinstance(CI.CC, CarController)
  return CI.CC


def old_source(CI):
  """kova_hdaset_1202 before this change: the openpilot curvature whenever openpilot steers (never the camera's)."""
  controller(CI).lane_curvature_source = hyundaicanfd.LaneCurvatureSource(DT_CTRL, hold=-1.0)


def drive(CP, CI, camera, frames, lat_active=True, curvature=LEFT_7, rng=None):
  """camera: {controller frame: camera raw curvature}; returns [(frame, sends)] (with rng the other camera fields random)."""
  packer = CANPacker(DBC_NAME)  # the CAN FD DBC also for the CAN cars (their parser does not read CCNC_0x161)
  out = []
  n = 0
  for frame in range(frames):
    msgs = []
    if frame in camera:
      bus = CanBus(CP).CAM
      fixed = {"COUNTER": n % 256, "LANELINE_CURVATURE": stock_value(camera[frame])}
      if rng is None:
        msgs.append(CanData(*packer.make_can_msg("CCNC_0x161", bus, dict(fixed, LKA_ICON=4))))
      else:
        msgs.append(CanData(*random_ccnc(packer, rng, bus, **fixed)))
      n += 1
    t = (frame + 1) * STEP_NS
    CI.update([(t, msgs)])
    lat = lat_active(frame) if callable(lat_active) else lat_active
    k = curvature(frame) if callable(curvature) else curvature
    _, sends = CI.apply(car_control(True, lat, k), t)
    out.append((frame, sends))
  return out


def copies(out):
  return {frame: raw_curvature(s[1]) for frame, sends in out for s in sends if s[0] == 0x161}


class TestLaneCurvatureSource(unittest.TestCase):
  def test_hold_and_switch(self):
    # kova_hudcurve_1222_lc (janpoo 12/22 16:04 B): the hold is for ever (None; before 2.0 s, 200 frames)
    self.assertIsNone(hyundaicanfd.LANE_CURVATURE_CAMERA_HOLD)
    self.assertTrue(hyundaicanfd.DRAW_LANE_CURVATURE)
    self.assertIsNone(hyundaicanfd.LaneCurvatureSource(DT_CTRL).hold_frames)

  def test_size_of_the_value(self):
    for size in range(16):
      for direction in (0, 1):
        self.assertEqual(hyundaicanfd.ccnc_curvature_size(hyundaicanfd.ccnc_curvature_value(size, direction)), size)

  def test_times(self):
    src = hyundaicanfd.LaneCurvatureSource(DT_CTRL)
    self.assertEqual(src.lane_curvature(0, LEFT_7, 20.0), (7, 0))  # never other than 0 since the start: ours at once
    src.update(100, 5)
    for frame in (101, 150, 299):
      src.update(frame, 0)
    # kova_hudcurve_1222_lc (B): once the camera drew one (frame 100) the camera's in every later frame (before ours from 301)
    for frame, camera in ((100, True), (199, True), (299, True), (300, True), (301, True), (1000, True)):
      self.assertEqual(src.lane_curvature(frame, LEFT_7, 20.0), None if camera else (7, 0), frame)
    src.update(1000, 1)
    self.assertIsNone(src.lane_curvature(1000, LEFT_7, 20.0))
    self.assertIsNone(src.lane_curvature(1200, LEFT_7, 20.0))
    self.assertIsNone(src.lane_curvature(1201, LEFT_7, 20.0))  # kova_hudcurve_1222_lc (B): the camera's (before (7, 0))

  def test_hold_0_switches_at_once(self):
    # hold 0 (the replay's plan 'a' only): the camera's only in the frame of a camera size other than 0
    src = hyundaicanfd.LaneCurvatureSource(DT_CTRL, hold=0.0)
    src.update(100, 5)
    self.assertIsNone(src.lane_curvature(100, LEFT_7, 20.0))
    self.assertEqual(src.lane_curvature(101, LEFT_7, 20.0), (7, 0))


class TestLaneCurvatureController(unittest.TestCase):
  def setUp(self):
    # no wheel speed frames here (vEgo 0): the speed gate is tested in test_hyundai_lane_curvature_1202
    p = mock.patch.object(hyundaicanfd, "CCNC_CURVATURE_MIN_SPEED", -1.0)
    p.start()
    self.addCleanup(p.stop)

  def _copies(self, camera, frames=None, **kwargs):
    alt_exp = kwargs.pop("alt_exp", ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC)
    CP, CI = ioniq9(alt_exp, kwargs.pop("alpha_long", True))
    return copies(drive(CP, CI, camera, max(camera) + 1 if frames is None else frames, **kwargs))

  def test_camera_curvature_kept(self):
    for raw in (9, 19, 15, 31):  # size 9 left, 3 right, 15 left, 15 right: the camera's bits as they are
      out = self._copies({f: raw for f in range(5, 300, 5)})
      self.assertEqual(len(out), 59)
      self.assertEqual(set(out.values()), {raw}, raw)

  def test_camera_zero_held_2_s_then_ours(self):
    for zero in (0, 16):  # size 0, also with the right bit (the camera sends both)
      camera = {f: 9 for f in range(5, 101, 5)}  # the newest camera size other than 0 at frame 100
      camera.update({f: zero for f in (105, 150, 200, 250, 299, 300, 301, 350, 600)})
      out = self._copies(camera)
      for f in (105, 150, 200, 250, 299, 300):  # up to 1.99 s and 2.00 s after: the camera's 0
        self.assertEqual(out[f], zero, (zero, f))
      for f in (301, 350, 600):  # 2.01 s after and later: kova_hudcurve_1222_lc (B) still the camera's 0 (before ours)
        self.assertEqual(out[f], zero, (zero, f))

  def test_camera_never_drew_one(self):
    out = self._copies({f: 0 for f in range(5, 300, 5)})
    self.assertEqual(set(out.values()), {OURS})
    out = self._copies({f: 16 for f in range(5, 300, 5)})
    self.assertEqual(set(out.values()), {OURS})

  def test_back_to_the_camera_in_the_same_frame(self):
    camera = {f: 0 for f in range(5, 600, 5)}
    camera[255] = 19
    out = self._copies(camera)
    self.assertEqual({out[f] for f in range(5, 255, 5)}, {OURS})
    self.assertEqual(out[255], 19)
    self.assertEqual({out[f] for f in range(260, 456, 5)}, {0})  # within 2 s of frame 255
    self.assertEqual({out[f] for f in range(460, 600, 5)}, {0})  # kova_hudcurve_1222_lc (B): also later (before {OURS})

  def test_record_kept_while_not_steering(self):
    # openpilot cruise engaged without steering up to frame 150 (copies keep the camera's), the camera size 9 up to frame 100,
    # then steering with the camera size 0: the camera's 0 until 2 s after frame 100, then ours
    camera = {f: 9 for f in range(5, 101, 5)}
    camera.update({f: 0 for f in range(105, 500, 5)})
    out = self._copies(camera, lat_active=lambda f: f >= 150)
    self.assertEqual({out[f] for f in range(5, 101, 5)}, {9})
    self.assertEqual({out[f] for f in range(105, 301, 5)}, {0})
    self.assertEqual({out[f] for f in range(305, 500, 5)}, {0})  # kova_hudcurve_1222_lc (B): the camera's 0 (before {OURS})

  def test_camera_when_not_steering_or_without_sync(self):
    camera = {f: 0 for f in range(5, 500, 5)}
    self.assertEqual(set(self._copies(camera, lat_active=False).values()), {0})
    # no stock HDA sync: without its flag, or with openpilot longitudinal off (the sync needs it)
    out = self._copies(camera, alt_exp=ALTERNATIVE_EXPERIENCE.DEFAULT)
    self.assertGreater(len(out), 50)
    self.assertEqual(set(out.values()), {0})
    out = self._copies(camera, alpha_long=False)
    self.assertGreater(len(out), 50)
    self.assertEqual(set(out.values()), {0})
    with mock.patch.object(hyundaicanfd, "DRAW_LANE_CURVATURE", False):
      self.assertEqual(set(self._copies(camera).values()), {0})

  def test_only_the_curvature_bits_differ(self):
    # random camera frames (all other fields random, curvature size 0 in runs), steering on and off, a random openpilot
    # curvature: our sends against the ones before this change (the openpilot curvature whenever openpilot steers) differ only
    # in the CCNC_0x161 curvature bits (and its checksum), and only where the camera draws one or drew one within 2 s
    rng = random.Random(0x1222)
    camera, raw = {}, 9
    for f in range(5, 3000, 5):
      if rng.random() < 0.05:
        raw = rng.choice((0, 16, 0, 3, 9, 19, 31))
      camera[f] = raw
    lat = {f: rng.random() < 0.9 for f in range(3000)}
    ks = {f: rng.uniform(-0.004, 0.004) for f in range(3000)}
    runs = []
    for old in (False, True):
      CP, CI = ioniq9(ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC)
      if old:
        old_source(CI)
      runs.append(drive(CP, CI, camera, 3000, lat_active=lat.__getitem__, curvature=ks.__getitem__, rng=random.Random(7)))
    new, base = runs
    differ = camera_kept = 0
    last_drawn = None
    for (frame, sends_new), (_, sends_base) in zip(new, base, strict=True):
      if frame in camera and camera[frame] & 0xF:
        last_drawn = frame
      self.assertEqual([s for s in sends_new if s[0] != 0x161], [s for s in sends_base if s[0] != 0x161], frame)
      c_new = [s for s in sends_new if s[0] == 0x161]
      c_base = [s for s in sends_base if s[0] == 0x161]
      self.assertEqual(len(c_new), len(c_base), frame)
      for a, b in zip(c_new, c_base, strict=True):
        self.assertEqual((a[0], a[2], len(a[1])), (b[0], b[2], len(b[1])))
        before, after = bits(b[1]), bits(a[1])
        changed = {i for i in range(len(before)) if before[i] != after[i]}
        self.assertTrue(changed <= (CURVATURE_BITS | CHECKSUM_BITS), (frame, changed - CURVATURE_BITS - CHECKSUM_BITS))
        steering_sync = frame >= 1 and lat[frame]
        kept = steering_sync and last_drawn is not None  # kova_hudcurve_1222_lc (B): for ever (before frame - last_drawn <= 200)
        if kept:
          camera_kept += 1
          self.assertEqual(raw_curvature(a[1]), camera[frame], frame)
        else:
          self.assertEqual(raw_curvature(a[1]), raw_curvature(b[1]), frame)
        differ += a[1] != b[1]
    self.assertGreater(camera_kept, 300)
    self.assertGreater(differ, 100)


class TestOtherCars(unittest.TestCase):
  def test_sends_unchanged(self):
    # cars without angle steering (CAN FD torque, CAN): the curvature source is not used, the same sends as before
    rng = random.Random(1222)
    for car in (CAR.KIA_EV6, CAR.HYUNDAI_IONIQ_5, CAR.HYUNDAI_SONATA, CAR.KIA_K5_2021):
      lat = {f: rng.random() < 0.8 for f in range(400)}
      ks = {f: rng.uniform(-0.004, 0.004) for f in range(400)}
      camera = {f: rng.choice((0, 9, 19)) for f in range(5, 400, 5)}
      runs = []
      for old in (False, True):
        CP = CarInterface.get_non_essential_params(car)
        CI = CarInterface(CP)
        CP.alternativeExperience = ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC
        if old:
          old_source(CI)
        runs.append(drive(CP, CI, camera, 400, lat_active=lat.__getitem__, curvature=ks.__getitem__))
        self.assertIsNone(controller(CI).lane_curvature_source.camera_frame, car)
      self.assertEqual(runs[0], runs[1], car)


if __name__ == "__main__":
  unittest.main()
