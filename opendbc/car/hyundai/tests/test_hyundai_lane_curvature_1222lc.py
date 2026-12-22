"""KOVA kova_hudcurve_1222_lc (janpoo 12/22 16:04 '모든 상황에서 순정 카메라 값을 쓰는데 정보가 안들어올때만 콤마 값', plan B):
while openpilot steers with the stock HDA sync, the cluster lane curvature of our CCNC_0x161 copy is the camera's in every case
once the camera drew a curvature (LANELINE_CURVATURE size other than 0) since the controller started, its 0 as well however
long it lasts (a lane change, a straight road); only while the camera never drew one, the openpilot curvature (ccnc_curvature).

KOVA: 시동 뒤 카메라 굽음을 한 번이라도 봤으면 그 뒤로는 늘 카메라 값(0 이 몇 초든), 한 번도 없을 때만 콤마 값."""
import random
import unittest
from unittest import mock

from opendbc.can import CANPacker
from opendbc.car import DT_CTRL, structs
from opendbc.car.can_definitions import CanData
from opendbc.car.hyundai import hyundaicanfd
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests.test_hyundai_blindspot import STEP_NS
from opendbc.car.hyundai.tests.test_hyundai_hands_on import CHECKSUM_BITS, DBC_NAME, bits, random_ccnc
from opendbc.car.hyundai.tests.test_hyundai_lane_curvature_1202 import CURVATURE_BITS, raw_curvature
from opendbc.car.hyundai.tests.test_hyundai_lane_curvature_1222 import LEFT_7, OURS, controller, ioniq9, stock_value
from opendbc.car.hyundai.values import CAR
from opendbc.safety import ALTERNATIVE_EXPERIENCE


def f0_source(CI):
  """The f0c630bbe body (kova_hudcurve_1222: the camera's within 2 s of its last curvature, else ours)."""
  controller(CI).lane_curvature_source = hyundaicanfd.LaneCurvatureSource(DT_CTRL, hold=2.0)


def car_control(lat_active, curvature, left=False, right=False):
  CC = structs.CarControl()
  CC.enabled = True
  CC.latActive = lat_active
  CC.actuators.curvature = curvature
  CC.leftBlinker = left
  CC.rightBlinker = right
  return CC.as_reader()


def drive(CP, CI, camera, frames, lat_active=True, curvature=LEFT_7, blinker=None, rng=None):
  """test_hyundai_lane_curvature_1222.drive with blinkers: blinker(frame) -> (left, right) on CarState (the lamp, set on
  CarState.out after the CAN update) and CarControl (the openpilot lane change)."""
  packer = CANPacker(DBC_NAME)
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
    left = right = False
    if blinker is not None:
      left, right = blinker(frame)
      CI.CS.out.leftBlinker, CI.CS.out.rightBlinker = left, right
    lat = lat_active(frame) if callable(lat_active) else lat_active
    k = curvature(frame) if callable(curvature) else curvature
    _, sends = CI.apply(car_control(lat, k, left, right), t)
    out.append((frame, sends))
  return out


def copies(out):
  return {frame: raw_curvature(s[1]) for frame, sends in out for s in sends if s[0] == 0x161}


class TestBody(unittest.TestCase):
  def test_for_ever(self):
    self.assertIsNone(hyundaicanfd.LANE_CURVATURE_CAMERA_HOLD)
    src = hyundaicanfd.LaneCurvatureSource(DT_CTRL)
    self.assertIsNone(src.hold_frames)
    self.assertEqual(src.lane_curvature(0, LEFT_7, 20.0), (7, 0))  # never drew one: ours
    src.update(10, 0)
    self.assertEqual(src.lane_curvature(10, LEFT_7, 20.0), (7, 0))
    src.update(20, 3)  # the first curvature: the camera's from this frame on, for ever
    for frame in (20, 21, 221, 1020, 6020, 100000):
      src.update(frame, 0)
      self.assertIsNone(src.lane_curvature(frame, LEFT_7, 20.0), frame)
    # hold 2.0 (the f0c630bbe body, the replay's plan 'b'): ours 2.01 s after
    src = hyundaicanfd.LaneCurvatureSource(DT_CTRL, hold=2.0)
    src.update(20, 3)
    self.assertIsNone(src.lane_curvature(220, LEFT_7, 20.0))
    self.assertEqual(src.lane_curvature(221, LEFT_7, 20.0), (7, 0))

  def test_random_against_the_rule(self):
    # random 3,000 frames: before the first camera curvature ours (ccnc_curvature), from it on always the camera's (None)
    rng = random.Random(0x1222B)
    src = hyundaicanfd.LaneCurvatureSource(DT_CTRL)
    seen = False
    raw = 0
    for f in range(3000):
      if f % 5 == 0:
        if rng.random() < (0.002 if f < 1500 else 0.05):
          raw = rng.choice((0, 16, 3, 9, 19, 31))
        src.update(f, raw & 0xF)
        seen = seen or bool(raw & 0xF)
      k, v = rng.uniform(-0.004, 0.004), rng.choice((3.0, 20.0))
      self.assertEqual(src.lane_curvature(f, k, v), None if seen else hyundaicanfd.ccnc_curvature(k, v), f)
    self.assertTrue(seen)


class TestController(unittest.TestCase):
  def setUp(self):
    p = mock.patch.object(hyundaicanfd, "CCNC_CURVATURE_MIN_SPEED", -1.0)
    p.start()
    self.addCleanup(p.stop)

  def _copies(self, camera, frames=None, alt_exp=ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC, alpha_long=True, **kwargs):
    CP, CI = ioniq9(alt_exp, alpha_long)
    return copies(drive(CP, CI, camera, max(camera) + 1 if frames is None else frames, **kwargs))

  def test_camera_curvature_kept(self):
    for raw in (9, 19, 15, 31):
      out = self._copies({f: raw for f in range(5, 300, 5)})
      self.assertEqual(set(out.values()), {raw}, raw)

  def test_camera_zero_after_a_curvature_stays_the_camera(self):
    # the camera size 9 up to frame 100, then 0 (or 0 with the right bit) for 2.01 s, 10 s, 60 s: the camera's 0, never ours
    for zero in (0, 16):
      camera = {f: 9 for f in range(5, 101, 5)}
      camera.update({f: zero for f in list(range(105, 6105, 5)) + [301]})
      out = self._copies(camera)
      self.assertEqual({out[f] for f in range(5, 101, 5)}, {9})
      for f in (105, 301, 1100, 6100):  # 0.05 s, 2.01 s, 10 s, 60 s after
        self.assertEqual(out[f], zero, (zero, f))
      self.assertEqual({out[f] for f in range(105, 6105, 5)}, {zero}, zero)

  def test_camera_never_drew_one(self):
    for zero in (0, 16):
      out = self._copies({f: zero for f in range(5, 1000, 5)})
      self.assertEqual(set(out.values()), {OURS}, zero)

  def test_from_the_first_curvature_always_the_camera(self):
    camera = {f: 0 for f in range(5, 1500, 5)}
    camera[505] = 19  # the first camera curvature (right 3)
    out = self._copies(camera)
    self.assertEqual({out[f] for f in range(5, 505, 5)}, {OURS})
    self.assertEqual(out[505], 19)
    self.assertEqual({out[f] for f in range(510, 1500, 5)}, {0})

  def test_seen_while_not_steering(self):
    # openpilot cruise engaged without steering up to frame 600, the camera size 4 at frame 100 only: the camera's 0 from 600 on
    camera = {f: 0 for f in range(5, 1500, 5)}
    camera[100] = 4
    out = self._copies(camera, lat_active=lambda f: f >= 600)
    self.assertEqual({out[f] for f in range(5, 600, 5)} - {4}, {0})
    self.assertEqual({out[f] for f in range(600, 1500, 5)}, {0})

  def test_lane_change_keeps_the_camera(self):
    # a lane change (the car's lamp and the openpilot lane change both on, 5 s) with the camera size 0 for 5 s after a curvature
    camera = {f: 6 for f in range(5, 200, 5)}
    camera.update({f: 0 for f in range(200, 1400, 5)})
    for side in ((True, False), (False, True)):
      out = self._copies(camera, blinker=lambda f, side=side: side if 300 <= f < 800 else (False, False))
      self.assertEqual({out[f] for f in range(200, 1400, 5)}, {0}, side)

  def test_camera_when_not_steering_or_without_sync(self):
    camera = {f: 0 for f in range(5, 500, 5)}
    self.assertEqual(set(self._copies(camera, lat_active=False).values()), {0})
    out = self._copies(camera, alt_exp=ALTERNATIVE_EXPERIENCE.DEFAULT)
    self.assertGreater(len(out), 50)
    self.assertEqual(set(out.values()), {0})
    out = self._copies(camera, alpha_long=False)
    self.assertGreater(len(out), 50)
    self.assertEqual(set(out.values()), {0})
    with mock.patch.object(hyundaicanfd, "DRAW_LANE_CURVATURE", False):
      self.assertEqual(set(self._copies(camera).values()), {0})

  def test_random_invariants(self):
    # random 3,000 frames (other camera fields random, no curvature for the first 8 s, then curvature sizes with runs of 0,
    # random steering, curvature and blinkers) against the f0c630bbe body: only the curvature bits (and checksum) differ, before
    # the first camera curvature ours, from it on always the camera's raw bits; the other sends the same
    rng = random.Random(0x1222D)
    camera, raw = {}, 0
    for f in range(5, 3000, 5):
      if f > 800 and rng.random() < 0.03:
        raw = rng.choice((0, 16, 0, 16, 3, 9, 19, 31))
      camera[f] = raw
    lat = {f: rng.random() < 0.95 for f in range(3000)}
    ks = {f: rng.uniform(-0.004, 0.004) for f in range(3000)}
    blink = {f: (1000 <= f < 1300, 2000 <= f < 2200) for f in range(3000)}
    runs = []
    for old in (False, True):
      CP, CI = ioniq9(ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC)
      if old:
        f0_source(CI)
      runs.append(drive(CP, CI, camera, 3000, lat_active=lat.__getitem__, curvature=ks.__getitem__, blinker=blink.__getitem__,
                        rng=random.Random(7)))
    new, base = runs
    seen = False
    n_camera = n_ours = differ = 0
    for (frame, sends_new), (_, sends_base) in zip(new, base, strict=True):
      if frame in camera and camera[frame] & 0xF:
        seen = True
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
        if steering_sync and not seen:
          n_ours += 1
          self.assertEqual(raw_curvature(a[1]), raw_curvature(b[1]), frame)  # ours, as f0c630bbe before any curvature
        else:
          n_camera += steering_sync
          self.assertEqual(raw_curvature(a[1]), camera[frame], frame)
        differ += a[1] != b[1]
    self.assertGreater(n_ours, 100)
    self.assertGreater(n_camera, 150)
    self.assertGreater(differ, 10)


class TestOtherCars(unittest.TestCase):
  def test_sends_unchanged(self):
    # cars without angle steering (CAN FD torque, CAN): the curvature source is not used, the same sends as f0c630bbe
    rng = random.Random(0x1222E)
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
          f0_source(CI)
        runs.append(drive(CP, CI, camera, 400, lat_active=lat.__getitem__, curvature=ks.__getitem__))
        self.assertIsNone(controller(CI).lane_curvature_source.camera_frame, car)
      self.assertEqual(runs[0], runs[1], car)


if __name__ == "__main__":
  unittest.main()
