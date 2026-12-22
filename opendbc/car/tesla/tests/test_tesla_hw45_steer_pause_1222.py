#!/usr/bin/env python3
"""KOVA kova_ilusteer_1222 (janpoo 12/22 18:47:13, 1584869917650456627 '2.A 3.A 4.A'): Tesla Gen2 steering pause, car side.
The resume is |torque| < 1.0 Nm (|raw| < 100, like panda tesla.h) with hands-on < 3 and EAC_AVAILABLE held 0.5 s (50 updates);
below 30 km/h (carState.vEgo) |torque| >= 2.0 Nm (|raw| >= 200) held 0.2 s (20 updates in a row, counted only while not paused)
pauses first: the same pause as a hands-on level 3 override (NONE at the measured angle, no disengage, no cruise cancel, fault
grace, resume ramp). Without the pause bit and on the other Teslas nothing changes.
KOVA kova_ilusteer_1222: 테슬라 Gen2 쉼 차 쪽 — 다시 잡음 = 손 감지 < 3 ∧ EAC_AVAILABLE ∧ 비틀림 1.0 Nm 밑(raw < 100, 판다와 같음) 0.5 s(50 갱신) ·
시속 30 km 밑(carState.vEgo) 비틀림 2.0 Nm 이상(raw 200 이상) 0.2 s(쉼 아닐 때 20 갱신 이어짐) = 먼저 쉼 = 손 감지 3 과 같은 쉼(NONE·지금 각·해제 0·
TACC 끄기 0·고장 유예·되잡기) · 쉼 비트 없음·다른 테슬라 = 그대로."""
import unittest

from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.tests.test_gen2_layout import gen1_fingerprint, get_params
from opendbc.car.tesla.tests.test_tesla_hw45_steer_pause_1211 import CLEAR, HANDS_ON_3, Drive, hw45_CP
from opendbc.car.tesla.values import (CAR, GEN2_LOW_SPEED_PAUSE_SPEED, GEN2_LOW_SPEED_PAUSE_TIME, GEN2_LOW_SPEED_PAUSE_TORQUE,
                                      GEN2_PAUSE_FAULT_GRACE, GEN2_PAUSE_RESUME_ANGLE_ACCEL, GEN2_PAUSE_RESUME_TIME,
                                      GEN2_PAUSE_RESUME_TORQUE, TeslaSafetyFlags)

PAUSE = TeslaSafetyFlags.GEN2_STEER_PAUSE
RESUME_UPDATES = 50
LOW_SPEED_UPDATES = 20
GRACE_UPDATES = round(GEN2_PAUSE_FAULT_GRACE / 0.01)
INHIBITED = dict(CLEAR, EPAS3S_eacStatus=0, EPAS3S_eacErrorCode=3)


def epas(nm, level=1, **kw):
  """EPAS3S_sysStatus with this torsion bar torque (carState.steeringTorque = -this), hands-on level 1, EAC_AVAILABLE"""
  return dict(CLEAR, EPAS3S_torsionBarTorque=nm, EPAS3S_handsOnLevel=level, **kw)


def types(rows):
  return {t for row in rows for t in row[2]}


def drive(kph, CP=None):
  """steering at this speed, carState.vEgo settled"""
  d = Drive(CP, kph=kph)
  d.run(100, CLEAR)
  return d


class TestValues1222(unittest.TestCase):
  def test_values(self):
    self.assertEqual(GEN2_PAUSE_RESUME_TORQUE, 1.0)
    self.assertEqual(GEN2_PAUSE_RESUME_TIME, 0.5)
    self.assertEqual(round(GEN2_PAUSE_RESUME_TIME / 0.01), RESUME_UPDATES)
    self.assertAlmostEqual(GEN2_LOW_SPEED_PAUSE_SPEED * 3.6, 30.0)
    self.assertEqual(GEN2_LOW_SPEED_PAUSE_TORQUE, 2.0)
    self.assertEqual(round(GEN2_LOW_SPEED_PAUSE_TIME / 0.01), LOW_SPEED_UPDATES)
    self.assertEqual(GEN2_PAUSE_FAULT_GRACE, 1.0)  # unchanged / 그대로
    self.assertEqual(GEN2_PAUSE_RESUME_ANGLE_ACCEL, 300.0)  # unchanged / 그대로


class TestResume1222(unittest.TestCase):
  def paused(self, kph=60.0):
    d = drive(kph)
    rows = d.run(5, HANDS_ON_3)
    assert all(row[1] for row in rows)
    return d

  def test_0_99_nm_50_updates_resumes(self):
    for nm in (0.99, -0.99, 0.5, 0.0):
      with self.subTest(nm=nm):
        d = self.paused()
        rows = d.run(RESUME_UPDATES - 1, epas(nm, level=2))
        self.assertTrue(all(row[1] for row in rows))  # 49 updates: still paused / 49 갱신 = 아직 쉼
        self.assertEqual(types(rows), {0})
        rows = d.run(10, epas(nm, level=2))
        self.assertFalse(rows[0][1])  # the 50th ends it / 50번째에 풂
        self.assertEqual(types(rows), {1})
        self.assertFalse(any(row[0].steeringDisengage for row in rows))

  def test_1_00_nm_stays_paused(self):
    for nm in (1.0, -1.0, 1.3, 4.9):
      with self.subTest(nm=nm):
        d = self.paused()
        rows = d.run(300, epas(nm, level=2))
        self.assertTrue(all(row[1] for row in rows))
        self.assertEqual(types(rows), {0})
        self.assertFalse(any(row[0].steeringDisengage for row in rows))

  def test_one_break_counts_again(self):
    breaks = {"1.00nm": epas(1.0), "-1.00nm": epas(-1.0), "inhibited": INHIBITED, "active": dict(CLEAR, EPAS3S_eacStatus=2),
              "hands_on_3": dict(CLEAR, EPAS3S_handsOnLevel=3)}
    for name, brk in breaks.items():
      with self.subTest(break_=name):
        d = self.paused()
        self.assertTrue(all(row[1] for row in d.run(RESUME_UPDATES - 10, epas(0.8))))
        d.run(1, brk)  # one frame breaks the 0.5 s / 한 장이 깨면
        rows = d.run(RESUME_UPDATES - 1, epas(0.8))
        self.assertTrue(all(row[1] for row in rows))  # counted again from 0 / 0 부터 다시
        self.assertFalse(d.run(1, epas(0.8))[0][1])


class TestLowSpeedPause1222(unittest.TestCase):
  def test_29_9_kph_2_nm_20_updates_pauses(self):
    for nm in (2.0, -2.0, 3.0, 4.99):
      with self.subTest(nm=nm):
        d = drive(29.9)
        rows = d.run(LOW_SPEED_UPDATES - 1, epas(nm, level=2))
        self.assertLess(rows[0][0].vEgo, GEN2_LOW_SPEED_PAUSE_SPEED)
        self.assertFalse(any(row[1] for row in rows))  # 19 updates: steering / 19 갱신 = 아직 조향
        self.assertEqual(types(rows), {1})
        rows = d.run(30, epas(nm, level=2))
        self.assertTrue(rows[0][1])  # the 20th pauses / 20번째에 쉼
        for cs, paused, sent, das, _ in rows:
          self.assertTrue(paused)
          self.assertTrue(cs.kovaSteerPause)  # the same alert path / 같은 알림 길
          self.assertFalse(cs.steeringDisengage)
          self.assertFalse(cs.steerFaultTemporary)
          self.assertTrue(set(sent) <= {0})
          self.assertEqual(das, [])  # no cruise cancel / TACC 끄기 0
        self.assertEqual(types(rows), {0})
        self.assertEqual(rows[-1][4], 0.0)  # the angle sent is the measured one / 보낸 각 = 지금 각

  def test_no_pause(self):
    cases = {"19_updates": (29.9, 2.0, LOW_SPEED_UPDATES - 1), "1.99nm": (29.9, 1.99, 300), "-1.99nm": (29.9, -1.99, 300),
             "30.1kph": (30.1, 2.0, 300), "30.1kph_4.99nm": (30.1, 4.99, 300), "60kph": (60.0, 3.0, 300)}
    for name, (kph, nm, n) in cases.items():
      with self.subTest(case=name):
        d = drive(kph)
        rows = d.run(n, epas(nm, level=2))
        self.assertEqual(rows[0][0].vEgo < GEN2_LOW_SPEED_PAUSE_SPEED, kph < 30.0)
        self.assertFalse(any(row[1] for row in rows))
        self.assertEqual(types(rows), {1})
        self.assertFalse(any(row[0].steeringDisengage for row in rows))
        self.assertFalse(any(row[0].kovaSteerPause for row in rows))

  def test_a_break_counts_again(self):
    for name, brk in {"1.99nm": epas(1.99), "0nm": epas(0.0)}.items():
      with self.subTest(break_=name):
        d = drive(20.0)
        self.assertFalse(any(row[1] for row in d.run(LOW_SPEED_UPDATES - 1, epas(2.5))))
        self.assertFalse(d.run(1, brk)[0][1])
        self.assertFalse(any(row[1] for row in d.run(LOW_SPEED_UPDATES - 1, epas(2.5))))  # from 0 again / 0 부터 다시
        self.assertTrue(d.run(1, epas(2.5))[0][1])

  def test_resume_by_the_new_rule(self):
    d = drive(20.0)
    self.assertTrue(d.run(LOW_SPEED_UPDATES, epas(2.5))[-1][1])
    # the driver keeps holding 1.0-2.5 Nm: paused, not counted again / 1.0~2.5 Nm 로 잡는 동안 쉼, 다시 안 셈
    for nm in (2.5, 1.5, 1.0):
      rows = d.run(100, epas(nm))
      self.assertTrue(all(row[1] for row in rows))
      self.assertEqual(d.h.CI.CS.steer_low_speed_frames, 0)
    rows = d.run(RESUME_UPDATES - 1, epas(0.9))
    self.assertTrue(all(row[1] for row in rows))
    rows = d.run(60, epas(0.9), angle=30.0)
    self.assertFalse(rows[0][1])
    self.assertEqual(types(rows), {1})
    # the resume ramp from the measured angle (0.12 deg first, growing) like the override's / 세게 잡음 뒤와 같은 되잡기
    sent = [row[4] for row in rows if row[2]]
    step = GEN2_PAUSE_RESUME_ANGLE_ACCEL * 0.02 * 0.02
    self.assertAlmostEqual(sent[0], step, places=6)
    self.assertAlmostEqual(sent[1] - sent[0], 2 * step, places=6)
    # after the resume the low speed pause counts again / 풀린 뒤엔 다시 셈
    d.run(5, epas(0.0))
    self.assertFalse(any(row[1] for row in d.run(LOW_SPEED_UPDATES - 1, epas(2.0))))
    self.assertTrue(d.run(1, epas(2.0))[0][1])

  def test_hands_on_3_during_it_is_the_override_pause(self):
    """the frames from a hands-on level 3 on read the same as a pause the level 3 started / 손 감지 3 부터는 손 감지 3 쉼과 같은 장"""
    script = [HANDS_ON_3] * 30 + [INHIBITED] * 20 + [epas(0.5)] * 60 + [epas(0.0)] * 20
    a = drive(20.0)
    self.assertTrue(a.run(LOW_SPEED_UPDATES, epas(2.5))[-1][1])
    a.run(10, epas(1.5))
    b = drive(20.0)
    b.run(10, HANDS_ON_3)
    b.run(10, epas(1.5))
    for k, values in enumerate(script):
      ra, rb = a.run(1, values)[0], b.run(1, values)[0]
      with self.subTest(update=k):
        self.assertEqual(ra[1], rb[1])
        self.assertEqual(ra[2], rb[2])
        self.assertEqual(ra[0].steeringDisengage, rb[0].steeringDisengage)
        self.assertEqual(ra[0].steerFaultTemporary, rb[0].steerFaultTemporary)
        self.assertEqual(ra[0].kovaSteerPause, rb[0].kovaSteerPause)
        self.assertEqual(ra[4], rb[4])
    self.assertFalse(ra[1])  # resumed 50 updates into the 0.5 Nm part / 0.5 Nm 50 갱신 뒤 풂

  def test_fault_grace_like_the_override(self):
    d = drive(20.0)
    self.assertTrue(d.run(LOW_SPEED_UPDATES, epas(2.5))[-1][1])
    rows = d.run(GRACE_UPDATES + 10, INHIBITED)
    self.assertEqual([row[0].steerFaultTemporary for row in rows], [False] * (GRACE_UPDATES - 1) + [True] * 11)
    self.assertTrue(all(row[1] for row in rows))
    self.assertFalse(any(row[0].steeringDisengage for row in rows))

  def test_fast_override_still_disengages(self):
    d = drive(20.0)
    self.assertTrue(d.run(LOW_SPEED_UPDATES, epas(2.5))[-1][1])
    rows = d.run(3, dict(CLEAR, EPAS3S_eacStatus=0, EPAS3S_eacErrorCode=9))
    self.assertTrue(all(row[0].steeringDisengage for row in rows))


class TestUnchanged1222(unittest.TestCase):
  def test_bit_off_as_before(self):
    CP = hw45_CP()
    CP.safetyConfigs[0].safetyParam &= ~int(PAUSE)
    d = drive(20.0, CP)
    self.assertFalse(d.h.CI.CS.gen2_steer_pause_enabled)
    rows = d.run(300, epas(2.5, level=2))
    self.assertFalse(any(row[1] for row in rows))
    self.assertEqual(types(rows), {1})
    self.assertFalse(any(row[0].steeringDisengage or row[0].kovaSteerPause for row in rows))
    rows = d.run(5, HANDS_ON_3)  # disengages as before, no pause / 지금처럼 해제
    self.assertTrue(all(row[0].steeringDisengage for row in rows))
    self.assertFalse(any(row[1] for row in rows))
    self.assertEqual(types(d.run(3, CLEAR)), {1})  # no wait / 기다림 0

  def test_other_tesla_never_runs_the_pause(self):
    for candidate in (CAR.TESLA_MODEL_3, CAR.TESLA_MODEL_Y):
      for alpha_long in (False, True):
        with self.subTest(candidate=candidate, alpha_long=alpha_long):
          CP = get_params(candidate, gen1_fingerprint(), alpha_long)
          self.assertEqual(CP.safetyConfigs[0].safetyParam & PAUSE, 0)
          self.assertFalse(CarInterface(CP).CS.gen2_steer_pause_enabled)


if __name__ == "__main__":
  unittest.main()
