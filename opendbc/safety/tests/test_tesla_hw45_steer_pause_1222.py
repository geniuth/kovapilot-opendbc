#!/usr/bin/env python3
"""KOVA kova_ilusteer_1222 (janpoo 12/22 18:47:13, 1584869917650456627 '2.A 3.A 4.A'): panda tesla.h Gen2 steering pause (param 4 + 8)
now ends on the first frame with hands-on < 3, EAC_AVAILABLE and |torque| < 1.0 Nm (|raw| <= 99, was 49); |raw| 100 stays paused.
Panda does not know the python low speed pause (below 30 km/h, 2.0 Nm held 0.2 s): it allows ANGLE and NONE then, python sends NONE.
carcontroller and panda fed the same CAN at 100 Hz (hands-on level 3, 5 Nm, the low speed pause, resumes): no blocked frame, panda
stays engaged - python resumes 50 clear updates after the first clear frame, panda already on that first frame.
KOVA kova_ilusteer_1222: 판다 tesla.h Gen2 쉼(param 4+8) 풂 = 손 감지 < 3 ∧ EAC_AVAILABLE ∧ 비틀림 1.0 Nm 밑(raw 99 이하, 전엔 49) 첫 장 · raw 100 = 쉼 ·
판다는 파이썬 저속 먼저 쉼을 모름(그때 ANGLE·NONE 둘 다 허락, 파이썬이 NONE) · carcontroller ↔ 판다 같은 CAN(100 Hz, 손 감지 3·5 Nm·저속 먼저 쉼·풂)
막힘 0·허락 그대로 — 파이썬은 첫 풂 장부터 50 갱신 뒤, 판다는 그 첫 장에 풂."""
import unittest

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.can import CANPacker
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.tests.test_gen2_layout import CLOSED_DOORS, gen2_fingerprint, get_params, merge
from opendbc.car.tesla.values import CAR, TeslaSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.safety.tests.test_tesla_hw45_steer_pause_1211 import OVERRIDES, TeslaHW45SteerPauseBase

PAUSE = TeslaSafetyFlags.GEN2_STEER_PAUSE
GEN2 = TeslaSafetyFlags.GEN2_LAYOUT
LEVEL_3 = OVERRIDES["hands_on_level_3"]


class TestTeslaHW45SteerPauseResume1222(TeslaHW45SteerPauseBase):
  def test_raw_99_ends_the_pause(self):
    for torque in (0.99, -0.99, 0.5, -0.5, 0.0):
      with self.subTest(torque=torque):
        self._start()
        self._engage()
        self.assertEqual(0, self._ours(5, epas=LEVEL_3))
        self.assertEqual(10, self._ours(10, epas=dict(hands_on_level=2, torque=torque, eac_status=1)))
        self.assertTrue(self.safety.get_controls_allowed())

  def test_raw_100_stays_paused(self):
    for torque in (1.0, -1.0, 1.5, -4.99):
      with self.subTest(torque=torque):
        self._start()
        self._engage()
        self.assertEqual(0, self._ours(5, epas=LEVEL_3))
        self.assertEqual(0, self._ours(30, epas=dict(hands_on_level=2, torque=torque, eac_status=1)))
        self.assertEqual(5, self._none(5, epas=dict(hands_on_level=2, torque=torque, eac_status=1)))
        self.assertTrue(self.safety.get_controls_allowed())
        self.assertEqual(10, self._ours(10, epas=dict(hands_on_level=1, torque=0.99, eac_status=1)))

  def test_the_low_speed_torque_is_no_pause_on_panda(self):
    for torque in (2.0, -2.5, 4.99):
      with self.subTest(torque=torque):
        self._start()
        self._engage()
        self.assertEqual(40, self._ours(40, speed=5.0, epas=dict(hands_on_level=2, torque=torque, eac_status=2)))
        self.assertEqual(40, self._none(40, speed=5.0, epas=dict(hands_on_level=2, torque=torque, eac_status=1)))
        self.assertEqual(10, self._ours(10, speed=5.0))
        self.assertTrue(self.safety.get_controls_allowed())


class TestTeslaHW45SteerPauseCarControllerAndPanda1222(unittest.TestCase):
  """carcontroller and panda (the CarParams panda param, 4 + 8) fed the same CAN at 100 Hz like card"""

  def setUp(self):
    self.safety = libsafety_py.libsafety
    self.CI = CarInterface(get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint()))
    cfg = self.CI.CP.safetyConfigs[0]
    self.assertEqual(cfg.safetyParam, GEN2 | PAUSE)
    self.safety.set_safety_hooks(cfg.safetyModel.raw, int(cfg.safetyParam))
    self.safety.init_tests()
    self.parsers = self.CI.can_parsers
    self.CI.update([])
    self.packers = {key: CANPacker(parser.dbc_name) for key, parser in self.parsers.items()}
    self.frame = 0
    self.t = 0
    self.blocked = []
    self.types = {}
    self.paused = {}
    self.allowed = []

  def step(self, kph, lat_active, cruise, torque=0.0, hands_on_level=0, eac_status=1):
    values = merge(CLOSED_DOORS, {"EPAS3S_sysStatus": {"EPAS3S_torsionBarTorque": torque, "EPAS3S_eacStatus": eac_status,
                                                       "EPAS3S_handsOnLevel": hands_on_level, "EPAS3S_internalSAS": 0.0},
                                  "DI_state": {"DI_cruiseState": 2 if cruise else 1},
                                  "ESP_B": {"ESP_wheelSpeedsQF": 1, "ESP_vehicleSpeed": kph}, "ESP_status": {"ESP_driverBrakeApply": 1},
                                  "DI_speed": {"DI_vehicleSpeed": kph},
                                  "ID3A1VCFRONT_vehicleStatus": {"VCFRONT_vehicleStatusPage": self.frame % 2,
                                                                 "VCFRONT_driverBuckleStatus": 1 - self.frame % 2}})
    frames = []
    for key, parser in self.parsers.items():
      for state in parser.message_states.values():
        msg_values = dict(values.get(state.name, {}))
        for sig in state.signals:
          if sig.name.endswith("Counter"):
            msg_values[sig.name] = self.frame % (1 << sig.size)
        frames.append(CanData(*self.packers[key].make_can_msg(state.name, parser.bus, msg_values)))
    self.frame += 1
    self.t += 10_000_000  # 100 Hz, like card
    self.safety.set_timer(self.t // 1000)
    for f in frames:
      self.safety.safety_rx_hook(libsafety_py.make_CANPacket(f.address, f.src, f.dat))
    self.allowed.append(self.safety.get_controls_allowed())
    self.CI.update([(self.t, frames)])
    self.paused[self.frame] = self.CI.CS.steer_pause
    CC = structs.CarControl()
    CC.enabled = lat_active
    CC.latActive = lat_active
    CC.actuators.steeringAngleDeg = 0.0
    _, sends = self.CI.apply(CC.as_reader(), self.t)
    for addr, dat, bus in sends:
      if addr == 0x488:
        self.types[self.frame] = dat[2] >> 5
      if not self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)):
        self.blocked.append((self.frame, hex(addr), dat[2] >> 5 if addr == 0x488 else None))

  def run_script(self, kph, segments):
    """segments: (n, torque, hands_on_level, eac_status); returns each segment's first frame (card update number)"""
    for row in [(False, False)] * 20 + [(False, True)] * 5 + [(True, True)] * 40:
      self.step(kph, *row)
    starts = []
    for n, torque, level, eac in segments:
      starts.append(self.frame + 1)
      for _ in range(n):
        self.step(kph, True, True, torque, level, eac)
    return starts

  def sent(self, first, last):
    return {t for f, t in self.types.items() if first <= f <= last}

  def check_clean(self):
    self.assertEqual(self.blocked, [])
    self.assertTrue(all(self.allowed[25:]))

  def test_low_speed_20_kph(self):
    s = self.run_script(20.0, [(30, 2.5, 1, 1), (40, 1.5, 1, 1), (70, 0.8, 1, 1),           # low speed pause, hand on, resume
                               (30, 3.0, 3, 0), (20, 0.3, 1, 0), (80, 0.0, 0, 1),            # hands-on level 3
                               (10, -5.5, 0, 1), (80, 0.0, 0, 1),                            # above 5 Nm
                               (25, 2.2, 2, 1), (20, 3.2, 3, 0), (20, 0.4, 1, 0), (80, 0.6, 1, 1),  # low speed then level 3
                               (30, 6.0, 3, 0), (50, 0.9, 1, 1), (30, 3.0, 3, 0), (60, 0.0, 0, 1)])  # exactly 50 clear, again
    self.check_clean()
    self.assertEqual(self.sent(s[0], s[0] + 18), {1})          # 19 updates at 2.5 Nm: steering / 19 갱신 조향
    self.assertTrue(self.paused[s[0] + 19])                      # the 20th pauses / 20번째 쉼
    self.assertFalse(self.paused[s[0] + 18])
    self.assertEqual(self.sent(s[0] + 20, s[2] + 48), {0})      # paused through 1.5 Nm and 49 updates of 0.8 Nm
    self.assertFalse(self.paused[s[2] + 49])                     # the 50th 0.8 Nm update resumes / 0.8 Nm 50번째 풂
    self.assertEqual(self.sent(s[2] + 51, s[3] - 1), {1})
    self.assertEqual(self.sent(s[3], s[5] + 48), {0})            # level 3, inhibited, 49 clear
    self.assertFalse(self.paused[s[5] + 49])
    self.assertEqual(self.sent(s[5] + 51, s[6] - 1), {1})
    self.assertEqual(self.sent(s[6], s[7] + 48), {0})            # 5 Nm
    self.assertEqual(self.sent(s[7] + 51, s[8] + 18), {1})
    self.assertTrue(self.paused[s[8] + 19])
    self.assertEqual(self.sent(s[8] + 20, s[11] + 48), {0})      # low speed pause, then level 3 in it
    self.assertFalse(self.paused[s[11] + 49])
    self.assertEqual(self.sent(s[11] + 51, s[12] - 1), {1})
    self.assertEqual(self.sent(s[12], s[13] + 48), {0})
    self.assertFalse(self.paused[s[13] + 49])                    # resumes on the 50th of exactly 50 / 딱 50 장째 풂
    self.assertTrue(self.paused[s[14]])
    self.assertFalse(self.paused[s[15] + 49])

  def test_60_kph_no_low_speed_pause(self):
    s = self.run_script(60.0, [(60, 2.5, 1, 1), (60, 4.9, 2, 2), (30, 3.0, 3, 0), (80, 0.8, 1, 1), (10, 5.5, 0, 1), (80, 0.9, 1, 1)])
    self.check_clean()
    self.assertEqual(self.sent(s[0], s[2] - 1), {1})            # 2.5 and 4.9 Nm at 60 km/h: still steering / 계속 조향
    self.assertFalse(any(self.paused[f] for f in range(s[0], s[2])))
    self.assertEqual(self.sent(s[2], s[3] + 48), {0})
    self.assertFalse(self.paused[s[3] + 49])
    self.assertEqual(self.sent(s[3] + 51, s[4] - 1), {1})
    self.assertEqual(self.sent(s[4], s[5] + 48), {0})
    self.assertFalse(self.paused[s[5] + 49])


if __name__ == "__main__":
  unittest.main()
