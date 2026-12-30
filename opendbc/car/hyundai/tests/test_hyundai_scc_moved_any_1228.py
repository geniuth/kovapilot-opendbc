"""KOVA kova_palimoved_1228 (janpoo 2026-12-28 14:31:34 글 1586979908402544641 '1. A 2. B 3.A 배선 개조됨', 15:15:10 글 1586990878914912349
'A 근데 차량을 한정짓지마, 이후 더 많은 차량이 같은 구조일 수 잇어', 17:16:40 글 1587021454765989939 'A'): the Seltos path of the radar
rewiring check (radar_scc_moved.py BOUND_CARS, RX_HINT_CARS) on every Hyundai/Kia/Genesis CAN platform of its structure, no car names.

- the rule: BOUND_CARS = RX_HINT_CARS = the platforms whose config flags have none of CANFD, LEGACY, CAMERA_SCC, UNSUPPORTED_LONGITUDINAL
  (bound_platform): 33 of the 78 platforms of this opendbc (RULE_1228 - a new platform of this structure joins by itself, this pin then
  fails on purpose so its cells are looked at); the 12/07 path (5, test_radar_scc_moved_1207 RANGE_A), CAN-FD (26), LEGACY (12) and
  camera SCC (2) platforms are out. Each rule platform fits the Seltos path (FCA11 from its fingerprint, alpha longitudinal, panda's
  hyundai mode, the moved path's messages in its DBC).
- the cells: every Hyundai platform x {no keyword (comma's default call), no record, this vehicle's stock, its moved, another table's moved
  (clean window)} x the longitudinal setting off / on, as card passes the record to get_car (this start's ECU answers: 10), CarParams and
  the radar disable at init. Against the base lists ({KIA_SELTOS}, the code of 04c8ae0b2 - the change is these two values): every platform
  outside the rule has the same cells and CarParams bytes, the Seltos too, and each rule platform has the Seltos's base pattern (each start
  against the same car's 'stock' start; its 'stock' start is as before).
- the Palisade of the 12/28 logs: its fingerprint (SCC11, SCC12, SCC14, FCA11 on bus 2 only) and an ECU answer table of its shape (10
  entries, made-up versions): with this vehicle's moved record the camera SCC path (CAMERA_SCC, panda param + 8 (+ LONG), the cruise
  read on bus 2, no radar disable), openpilot longitudinal with the setting; without a record it rests (the bytes of the setting off).
- panda (the firmware as it is): every rule platform's unconfirmed / stock / moved starts, the setting off and on: the param has only
  panda's existing bits and panda takes it, the forwarding of the radar messages, comma's sends of a drive allowed (but the tester
  present on the camera SCC path) and an accel command refused where openpilot longitudinal rests or is off.
KOVA: 구조 규칙 33종(차 이름 0) · 현대 플랫폼 전부 × 경우 5 × 롱컨 끔·켬: 규칙 밖 바뀜 0·규칙 차 = 셀토스 꼴 · 팰리세이드 지문·표 · 판다.
"""
import copy
import hashlib
import itertools
import unittest
from unittest import mock

from opendbc.can import CANPacker
from opendbc.car import Bus, car_helpers, structs
from opendbc.car.car_helpers import get_car
from opendbc.car.hyundai import interface as hyundai_interface
from opendbc.car.hyundai import radar_scc_moved as M
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.radar_scc_moved import (BOUND_CARS, NOT_BOUND_FLAGS, RX_HINT_CARS, FwTable, RadarSccKept, bound_platform,
                                                 car_fw_table, radar_scc_check_candidate, radar_scc_move_candidate, radar_scc_moved)
from opendbc.car.hyundai.tests.test_radar_scc_moved_1207 import FINGERPRINTS, RANGE_A, can_fingerprint
from opendbc.car.hyundai.tests.test_radar_scc_seltos_1220 import CAM, FCA_TX, FRT_RADAR11, LONG, SCC_TX, SELTOS, UDS, drive, frames
from opendbc.car.hyundai.tests.test_radar_scc_seltosfw_1224 import cheol_fw
from opendbc.car.hyundai.values import CAR, DBC, HyundaiFlags, HyundaiSafetyFlags
from opendbc.safety.tests.libsafety import libsafety_py

F = HyundaiFlags
SafetyModel = structs.CarParams.SafetyModel
PALISADE = str(CAR.HYUNDAI_PALISADE)
RADAR = (0, 0x7D0)  # the radar disable (bus, address)
# the rule platforms of this opendbc (04c8ae0b2's platform list)
RULE_1228 = frozenset({
  "GENESIS_G70_2020", "GENESIS_G90", "HYUNDAI_AZERA_6TH_GEN", "HYUNDAI_AZERA_HEV_6TH_GEN", "HYUNDAI_CUSTIN_1ST_GEN", "HYUNDAI_ELANTRA_2021",
  "HYUNDAI_ELANTRA_HEV_2021", "HYUNDAI_IONIQ", "HYUNDAI_IONIQ_EV_2020", "HYUNDAI_IONIQ_PHEV", "HYUNDAI_IONIQ_PHEV_2019", "HYUNDAI_KONA",
  "HYUNDAI_KONA_EV", "HYUNDAI_KONA_HEV", "HYUNDAI_NEXO_1ST_GEN", "HYUNDAI_PALISADE", "HYUNDAI_SANTA_FE", "HYUNDAI_SANTA_FE_2022",
  "HYUNDAI_SANTA_FE_HEV_2022", "HYUNDAI_SANTA_FE_PHEV_2022", "HYUNDAI_SONATA", "HYUNDAI_SONATA_HYBRID", "HYUNDAI_TUCSON", "KIA_FORTE",
  "KIA_K5_2021", "KIA_K5_HEV_2020", "KIA_K7_2017", "KIA_NIRO_EV", "KIA_NIRO_HEV_2021", "KIA_NIRO_PHEV_2022", "KIA_SELTOS", "KIA_STINGER",
  "KIA_STINGER_2022",
})
BASE_LISTS = frozenset({SELTOS})  # 04c8ae0b2: BOUND_CARS = RX_HINT_CARS = {KIA_SELTOS}
CASES = ("default", "none", "stock", "moved", "moved_other")
CAR_FW = cheol_fw()  # this start's ECU answers (10)
TABLE = car_fw_table(CAR_FW)
OTHER = FwTable(hashlib.sha256(b"kova_palimoved_1228 another table").hexdigest(), TABLE.count)
PANDA_BITS = sum(f.value for f in HyundaiSafetyFlags.__members__.values())
# the Seltos's cells against its own 'stock' start with the base lists (the pattern every rule platform takes now)
SELTOS_PATTERN = {
  ("default", False): {}, ("none", False): {}, ("stock", False): {}, ("stock", True): {},
  ("default", True): {"opLong": (True, False), "pcmCruise": (False, True), "param^": (int(LONG),), "radar": ([RADAR], [])},
  ("none", True): {"opLong": (True, False), "pcmCruise": (False, True), "param^": (int(LONG),), "radar": ([RADAR], [])},
  ("moved", False): {"flags^": F.CAMERA_SCC.value, "param^": (int(CAM),)},
  ("moved", True): {"flags^": F.CAMERA_SCC.value, "param^": (int(CAM),), "radar": ([RADAR], [])},
  ("moved_other", False): {"flags^": F.CAMERA_SCC.value, "param^": (int(CAM),)},
  ("moved_other", True): {"flags^": F.CAMERA_SCC.value, "opLong": (True, False), "pcmCruise": (False, True), "param^": (int(CAM | LONG),),
                          "radar": ([RADAR], [])},
}
# the ECU answers of the 12/28 Palisade logs, their shape only (ECU, address, bus, logging; the versions made up, none of the car's)
PALISADE_SHAPE = (("combinationMeter", 0x7C6, 0, True), ("combinationMeter", 0x7C6, 0, True), ("eps", 0x7D4, 0, False), ("eps", 0x7D4, 0, True),
                  ("fwdCamera", 0x7C4, 0, False), ("fwdCamera", 0x7C4, 2, False), ("fwdRadar", 0x7D0, 0, False), ("fwdRadar", 0x7D0, 0, False),
                  ("fwdRadar", 0x7D0, 0, True), ("fwdRadar", 0x7D0, 0, True))


def palisade_fw(order=None, entries=PALISADE_SHAPE):
  out = []
  for i in (range(len(entries)) if order is None else order):
    ecu, addr, bus, logging = entries[i]
    request = bytes.fromhex("22f18b" if logging else "22f100")
    out.append(structs.CarParams.CarFw(ecu=ecu, fwVersion=b"\xf1\x00LX2 made-up %02d" % i, address=addr, subAddress=0, request=[request],
                                       brand="hyundai", bus=bus, logging=logging, obdMultiplexing=True))
  return out


def palisade_fp():
  """The 12/28 Palisade logs: SCC11, SCC12, SCC14 and FCA11 on bus 2 only (none on bus 0), the rest as test_radar_scc_moved_1207's."""
  fp = can_fingerprint((2,))
  for addr in (0x420, 0x421):
    del fp[0][addr]
  for addr in (0x420, 0x421, 0x389, 0x38D):
    fp[2][addr] = 8
  return fp


def passed(car, case, table=TABLE):
  """What card passes get_car for a record of this car (kovapilot radar_scc_check.read_radar_scc_moved): a bound car's record as it is
  (RadarSccKept: its table, a clean bus 2 window when moved), every other car's as the 12/07 bool."""
  if case == "none":
    return False
  moved = case != "stock"
  if car in M.BOUND_CARS:
    return RadarSccKept(car, OTHER if case == "moved_other" else table, moved, rx_clean=moved)
  return moved


def start(car, alpha_long, kw, fp=None, car_fw=CAR_FW):
  """One start through get_car (the fingerprint mocked: this car, fp, these ECU answers) and CarInterface.init (the radar disable)."""
  with mock.patch.object(car_helpers, "fingerprint", return_value=(car, copy.deepcopy(fp if fp is not None else FINGERPRINTS["fca_bus2"]), "",
                                                                 list(car_fw), structs.CarParams.FingerprintSource.fw, True)):
    CP = get_car(lambda *a, **k: [], lambda msgs: None, lambda obd: None, alpha_long, False, **kw).CP
  with mock.patch.object(hyundai_interface, "disable_ecu") as disable:
    CarInterface.init(CP, lambda *a, **k: [], lambda msgs: None)
  return CP, sorted((c.kwargs.get("bus"), c.kwargs.get("addr")) for c in disable.call_args_list)


def case_start(car, case, alpha_long):
  return start(car, alpha_long, {} if case == "default" else {"kova_radar_scc_moved": passed(car, case)})


def cell(CP, radar):
  return {"opLong": CP.openpilotLongitudinalControl, "alphaLong": CP.alphaLongitudinalAvailable, "pcmCruise": CP.pcmCruise,
          "flags": int(CP.flags), "models": [str(c.safetyModel) for c in CP.safetyConfigs], "params": [int(c.safetyParam) for c in CP.safetyConfigs],
          "radar": radar, "bytes": CP.to_bytes()}


def table():
  return {car: {(case, a): cell(*case_start(car, case, a)) for case in CASES for a in (False, True)} for car in sorted(map(str, CAR))}


def pattern(t, car):
  """Each start against the same car's 'stock' start (the setting as it is): the flags / panda param bits that differ, the other cells
  as (stock, this)."""
  out = {}
  for (case, a), c in t[car].items():
    ref, d = t[car][("stock", a)], {}
    if c["flags"] != ref["flags"]:
      d["flags^"] = c["flags"] ^ ref["flags"]
    if c["params"] != ref["params"]:
      d["param^"] = tuple(x ^ y for x, y in zip(c["params"], ref["params"], strict=True))
    for k in ("opLong", "alphaLong", "pcmCruise", "radar", "models"):
      if c[k] != ref[k]:
        d[k] = (ref[k], c[k])
    out[(case, a)] = d
  return out


def groups():
  flags = {str(p): int(p.config.flags) for p in CAR}
  return {
    "rule": {k for k, f in flags.items() if not f & (F.CANFD | F.LEGACY | F.CAMERA_SCC | F.UNSUPPORTED_LONGITUDINAL)},
    "1207": {k for k, f in flags.items() if f & F.UNSUPPORTED_LONGITUDINAL and not f & (F.CANFD | F.LEGACY | F.CAMERA_SCC)},
    "canfd": {k for k, f in flags.items() if f & F.CANFD},
    "legacy": {k for k, f in flags.items() if f & F.LEGACY and not f & F.CANFD},
    "camera_scc": {k for k, f in flags.items() if f & F.CAMERA_SCC and not f & (F.CANFD | F.LEGACY)},
  }


class TestTheRule(unittest.TestCase):
  def test_the_structure_no_names(self):
    self.assertEqual(int(NOT_BOUND_FLAGS), int(F.CANFD | F.LEGACY | F.CAMERA_SCC | F.UNSUPPORTED_LONGITUDINAL))
    self.assertEqual(BOUND_CARS, groups()["rule"])
    self.assertEqual(RX_HINT_CARS, BOUND_CARS)
    for p in CAR:
      self.assertEqual(bound_platform(p), str(p) in BOUND_CARS, p)

  def test_the_platforms_of_this_opendbc(self):
    g = groups()
    self.assertEqual(BOUND_CARS, RULE_1228)
    self.assertEqual({k: len(v) for k, v in g.items()}, {"rule": 33, "1207": 5, "canfd": 27, "legacy": 12, "camera_scc": 2})  # KOVA EV5: canfd 26 + KIA_EV5
    self.assertEqual(g["1207"], RANGE_A)
    self.assertEqual(g["camera_scc"], {"HYUNDAI_KONA_2022", "HYUNDAI_KONA_EV_2022"})
    self.assertEqual(set().union(*g.values()), set(map(str, CAR)))
    self.assertEqual(sum(map(len, g.values())), len(CAR))  # every platform in one group
    self.assertTrue({SELTOS, PALISADE} <= BOUND_CARS and not BOUND_CARS & RANGE_A)

  def test_every_rule_platform_fits_the_seltos_path(self):
    for car in sorted(groups()["rule"]):
      CP = CarInterface.get_params(car, copy.deepcopy(FINGERPRINTS["fca_bus2"]), [], True, False, False)
      flags = int(CP.flags)
      with self.subTest(car=car):
        self.assertTrue(flags & F.USE_FCA)
        self.assertTrue(radar_scc_move_candidate(flags, car) and radar_scc_check_candidate(flags, car))
        self.assertFalse(radar_scc_move_candidate(flags) or radar_scc_moved(flags) or radar_scc_moved(flags, car))  # not the 12/07 path
        self.assertTrue(CP.alphaLongitudinalAvailable)
        self.assertFalse(CP.dashcamOnly)
        self.assertEqual([c.safetyModel for c in CP.safetyConfigs], [SafetyModel.hyundai])
        packer = CANPacker(DBC[car][Bus.pt])
        for msg in ("SCC11", "SCC12", "SCC13", "SCC14", "FCA11", "FCA12", "FRT_RADAR11", "CLU11", "LKAS11", "TCS13"):
          packer.make_can_msg(msg, 0, {})  # the messages of the moved path are in its DBC


class TestTheCells(unittest.TestCase):
  @classmethod
  def setUpClass(cls):
    cls.new = table()
    with mock.patch.object(M, "BOUND_CARS", BASE_LISTS), mock.patch.object(M, "RX_HINT_CARS", BASE_LISTS):
      cls.base = table()

  def test_outside_the_rule_as_before(self):
    outside = sorted(set(self.new) - groups()["rule"])
    self.assertEqual(len(outside), 46)  # KOVA EV5: 45 + KIA_EV5
    for car in outside:
      for key, c in self.new[car].items():
        with self.subTest(car=car, key=key):
          self.assertEqual(c, self.base[car][key])

  def test_the_seltos_as_before_and_its_base_pattern(self):
    self.assertEqual(self.new[SELTOS], self.base[SELTOS])
    self.assertEqual(pattern(self.base, SELTOS), SELTOS_PATTERN)

  def test_every_rule_platform_takes_the_seltos_base_pattern(self):
    for car in sorted(groups()["rule"]):
      with self.subTest(car=car):
        self.assertEqual(pattern(self.new, car), SELTOS_PATTERN)

  def test_a_stock_check_is_as_before(self):
    # this vehicle's stock check: the same cells and bytes the base code gave the car (without its record)
    for car, a in itertools.product(sorted(groups()["rule"]), (False, True)):
      with self.subTest(car=car, alpha_long=a):
        self.assertEqual(self.new[car][("stock", a)], self.base[car][("stock", a)])


class TestThePalisadeOfTheLogs(unittest.TestCase):
  def test_its_table(self):
    table_ = car_fw_table(palisade_fw())
    self.assertEqual(table_.count, 10)
    self.assertEqual(car_fw_table(palisade_fw(order=range(9, -1, -1))), table_)  # any order
    self.assertNotEqual(car_fw_table(palisade_fw(entries=PALISADE_SHAPE[1:])), table_)  # one entry missing: another table

  def test_its_moved_record_takes_the_camera_scc_path(self):
    fw = palisade_fw()
    kept = RadarSccKept(PALISADE, car_fw_table(fw), True, rx_clean=True)
    off, _ = start(PALISADE, False, {"kova_radar_scc_moved": False}, palisade_fp(), fw)
    base_param = off.safetyConfigs[-1].safetyParam
    self.assertFalse(base_param & (CAM | LONG))
    for alpha_long in (False, True):
      CP, radar = start(PALISADE, alpha_long, {"kova_radar_scc_moved": kept}, palisade_fp(), fw)
      with self.subTest(alpha_long=alpha_long):
        self.assertTrue(CP.flags & F.CAMERA_SCC and CP.flags & F.USE_FCA)
        self.assertEqual(CP.safetyConfigs[-1].safetyParam, base_param | CAM | (LONG if alpha_long else 0))
        self.assertEqual((CP.openpilotLongitudinalControl, CP.pcmCruise, CP.alphaLongitudinalAvailable), (alpha_long, not alpha_long, True))
        self.assertEqual(radar, [])
        # the cruise is read on bus 2 (where the logs have it), not on bus 0
        packer = CANPacker(DBC[PALISADE][Bus.pt])
        if CP.pcmCruise:
          for bus, expected in ((2, True), (0, False)):
            CI = CarInterface(CP)
            cs = [CI.update([(i * 10_000_000, frames(packer, bus, i, accmode=1))]) for i in range(150)]
            self.assertEqual(cs[-1].cruiseState.enabled, expected, bus)
    # no record: openpilot longitudinal rests whatever the setting (the bytes of the setting off), the stock path
    on, radar = start(PALISADE, True, {"kova_radar_scc_moved": False}, palisade_fp(), fw)
    self.assertEqual(on.to_bytes(), off.to_bytes())
    self.assertFalse(on.openpilotLongitudinalControl or on.flags & F.CAMERA_SCC)
    self.assertEqual(radar, [])


class TestTheRulePanda(unittest.TestCase):
  def test_every_rule_platform(self):
    safety = libsafety_py.libsafety
    for car, name, alpha_long in itertools.product(sorted(groups()["rule"]), ("none", "stock", "moved"), (False, True)):
      CP, radar = case_start(car, name, alpha_long)
      long = name != "none" and alpha_long
      with self.subTest(car=car, name=name, alpha_long=alpha_long):
        self.assertEqual(CP.openpilotLongitudinalControl, long)
        self.assertEqual(radar, [RADAR] if long and name == "stock" else [])
        cfg = CP.safetyConfigs[-1]
        self.assertEqual(cfg.safetyModel, SafetyModel.hyundai)
        param = int(cfg.safetyParam)
        self.assertEqual(param & ~PANDA_BITS, 0)  # only bits panda has
        self.assertEqual((bool(param & LONG), bool(param & CAM)), (long, name == "moved"))
        self.assertEqual(safety.set_safety_hooks(SafetyModel.hyundai, param), 0)
        for addr in sorted(SCC_TX):
          self.assertEqual(safety.safety_fwd_hook(2, addr), -1 if long else 0)  # the radar SCC to the car: blocked where comma's replace them
        for addr in sorted(FCA_TX | {FRT_RADAR11}):
          self.assertEqual(safety.safety_fwd_hook(2, addr), 0)
        self.assertEqual(safety.safety_fwd_hook(2, 0x340), -1)
        self.assertEqual(safety.safety_fwd_hook(0, 0x420), 2)
        sent, _ = drive(CP, steps=50, bus_scc=2 if name == "moved" else 0)
        self.assertEqual(safety.set_safety_hooks(SafetyModel.hyundai, param), 0)
        safety.init_tests()
        safety.set_controls_allowed(True)
        refused = {addr for addr, dat, bus in sent if not safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat))}
        self.assertEqual(refused, {UDS} if long and name == "moved" else set())
        packer = CANPacker(DBC[car][Bus.pt])
        accel = packer.make_can_msg("SCC12", 0, {"aReqRaw": -1.5, "aReqValue": -1.5})
        self.assertEqual(bool(safety.safety_tx_hook(libsafety_py.make_CANPacket(accel[0], accel[2], accel[1]))), long)


if __name__ == "__main__":
  unittest.main()
