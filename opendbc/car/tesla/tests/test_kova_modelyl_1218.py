"""KOVA kova_modelyl_1218 (장푸님 12/18 05:39:07 글 1583222031434915992 'YL 도 활성해줘', 05:50:10 글 1583224815521763551 'B'): the Tesla
Model Y L control path, step 1 'B' (openpilot steering with the stock TACC, the rest off on the Model Y L only), car side.
- (a) a complete Gen2 layout with vehicle CAN (bus 1 0x3F5) and the Model Y L EPS firmware: panda tesla 4 + 8, not dashcam, no openpilot
  longitudinal (no setting, no + 1 also with the setting saved on), the HW4.5 control-path vehicle model field by field (its own CarSpecs
  3.040 m kept); without bus 1, with a missing message or the Gen1 layout receive only as before (3.040 m, 12.0, dashcam, noOutput).
- the Model Y L only mark: GEN2_LATERAL_ONLY_PLATFORMS and GEN2_CONTROL_VEHICLE_MODEL hold the Model Y L only, every kovaFlags value stays.
- DI_speed SNA (4095) keeps the last valid speed on the Model Y L as on the HW4.5 (the regular Model Y still reads it raw).
- O1 O2 O4 O6 with the inputs that turn them on (the panda flags forced on as if the settings were on; TACC on with openpilot off = cancel;
  the accelerator release for the automatic cruise; a lane departure; a wheel press with openpilot longitudinal asked for): the Model Y L
  sends DAS_steeringControl 0x488 and APS_eacMonitor 0x27D only (no 0x2B9, no 0x3C2, vibration bit 0), and those frames are the HW4.5's
  byte for byte where the vibration is not asked; the HW4.5 with the same inputs as before (0x2B9 13, the press, the vibration) - positive control.
- the host angle limits (car controller vehicle model) of the Model Y L are the HW4.5's.
KOVA kova_modelyl_1218: Y L 제어 길 1단계 B 차 쪽 — 제어 길 CarParams(tesla 12·대시캠 아님·종방향 칸·비트 0)·차량 모델 = HW4.5 칸마다·
버스 1 없음/빠짐/Gen1 = 수신만 · 표시 Y L 만·kovaFlags 그대로 · SNA · O1·O2·O4·O6 = Y L 은 0x488·0x27D 만(진동 0, 그 장은 HW4.5 와 바이트까지 같음),
같은 입력 HW4.5 는 지금처럼 · 호스트 각 한계 같음."""
import unittest

from opendbc.car import structs
from opendbc.car.can_definitions import CanData
from opendbc.car.fw_versions import match_fw_to_car
from opendbc.car.lateral import apply_steer_angle_limits_vm
from opendbc.car.structs import CarParams
from opendbc.car.tesla.carcontroller import get_gen2_safety_CP
from opendbc.car.tesla.interface import CarInterface
from opendbc.car.tesla.stock_auto_cruise import IDLE_FRAME, PRESS_FRAME, SWC_ADDR, tesla_auto_cruise_enabled, tesla_auto_cruise_supported
from opendbc.car.tesla.teslacan import lane_departure_haptic_supported
from opendbc.car.tesla.tests.test_gen2_layout import CLOSED_DOORS, CanHarness, gen1_fingerprint, gen2_fingerprint, merge
from opendbc.car.tesla.tests.test_tesla_hw45_auto_cruise_1211 import STEP_NS, SWITCH, Car
from opendbc.car.tesla.tests.test_tesla_hw45_long_1210 import das_control, flat
from opendbc.car.tesla.values import (CANBUS, CAR, DI_SPEED_SNA_KPH, GEN2_CONTROL_PLATFORMS, GEN2_CONTROL_VEHICLE_MODEL,
                                      GEN2_LATERAL_ONLY_PLATFORMS, GEN2_LATERAL_ONLY_TX, GEN2_RECEIVE_PLATFORMS, GEN2_REQUIRED_MSGS,
                                      HW45_GEN2_STEER_RATIO, KOVA_PLATFORM_FLAGS, CarControllerParams, TeslaKovaFlags, TeslaSafetyFlags,
                                      gen2_lateral_only)
from opendbc.car.vehicle_model import VehicleModel
from opendbc.safety import ALTERNATIVE_EXPERIENCE

SafetyModel = CarParams.SafetyModel
Ecu = CarParams.Ecu
HW45, YL = CAR.TESLA_MODEL_Y_HW45, CAR.TESLA_MODEL_Y_L
YL_FW = b"TeMYG4_Main_0.0.0 (92),Y4OC.E80.003.11.2"  # fingerprints.py, the Model Y L EPS line
CONTROL_PARAM = int(TeslaSafetyFlags.GEN2_LAYOUT | TeslaSafetyFlags.GEN2_STEER_PAUSE)  # 12
GEN2_KOVA = int(TeslaKovaFlags.PASSIVE_ONLY | TeslaKovaFlags.GEN2_LAYOUT | TeslaKovaFlags.GEN2_VEHICLE_BUS)
TESLA_FLAGS = int(ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL | ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE |
                  ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC)
# CarParams fields the vehicle model and lateral control read (opendbc vehicle_model.py, interfaces.get_params, controlsd/paramsd)
VEHICLE_MODEL_FIELDS = ("wheelbase", "steerRatio", "centerToFront", "tireStiffnessFactor", "rotationalInertiaPerMass",
                        "tireStiffnessFrontPerMass", "tireStiffnessRearPerMass", "minSteerSpeed", "minEnableSpeed", "maxLateralAccel",
                        "steerActuatorDelay", "steerLimitTimer", "steerAtStandstill", "steerControlType")
STANDBY, ENABLED = 1, 2  # DI_cruiseState
DAS_CONTROL, STEERING_CONTROL, EAC_MONITOR = 0x2B9, 0x488, 0x27D
ACC_ON, ACC_CANCEL = 4, 13


def yl_fw():
  return [CarParams.CarFw(ecu=Ecu.eps, address=0x730, brand="tesla", fwVersion=YL_FW)]


def params(candidate, fingerprint=None, alpha_long=False):
  car_fw = yl_fw() if candidate == YL else []
  return CarInterface.get_params(candidate, fingerprint or gen2_fingerprint(), car_fw, alpha_long, False, False)


def haptic_bit(dat: bytes) -> int:
  return dat[0] >> 7  # DAS_steeringHapticRequest


def control_type(dat: bytes) -> int:
  return dat[2] >> 5  # DAS_steeringControlType


class TestModelYLParams(unittest.TestCase):
  def test_firmware_identifies_the_model_y_l(self):
    self.assertEqual(match_fw_to_car(yl_fw(), "", log=False), (True, {YL}))

  def test_control_path(self):
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        CP = params(YL, alpha_long=alpha_long)
        self.assertEqual([(c.safetyModel, c.safetyParam) for c in CP.safetyConfigs], [(SafetyModel.tesla, CONTROL_PARAM)])
        self.assertEqual(CP.safetyConfigs[0].safetyParam & TeslaSafetyFlags.LONG_CONTROL, 0)
        self.assertFalse(CP.dashcamOnly)
        self.assertFalse(CP.alphaLongitudinalAvailable)
        self.assertFalse(CP.openpilotLongitudinalControl)
        self.assertTrue(CP.pcmCruise)
        self.assertTrue(CP.radarUnavailable)
        self.assertEqual(CP.kovaFlags, GEN2_KOVA)
        self.assertEqual(CP.steerControlType, CarParams.SteerControlType.angle)

  def test_vehicle_model_is_the_hw45_control_path(self):
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        yl, hw45 = params(YL, alpha_long=alpha_long), params(HW45, alpha_long=alpha_long)
        for field in VEHICLE_MODEL_FIELDS:
          self.assertEqual(getattr(yl, field), getattr(hw45, field), field)
        self.assertAlmostEqual(yl.wheelbase, 2.890, places=6)
        self.assertEqual(yl.steerRatio, HW45_GEN2_STEER_RATIO)
        self.assertEqual(HW45_GEN2_STEER_RATIO, 14.0)
        self.assertAlmostEqual(yl.centerToFront, 1.445, places=6)
        self.assertEqual(yl.tireStiffnessFactor, 1.0)
        # the same curvature for every angle and speed (paramsd starts from these, controlsd and the planner use them)
        vm_yl, vm_hw45 = VehicleModel(yl), VehicleModel(hw45)
        for v in (0.5, 5.0, 15.0, 30.0, 40.0):
          for angle in (-0.5, -0.05, 0.01, 0.2, 1.0):
            self.assertEqual(vm_yl.calc_curvature(angle, v, 0.0), vm_hw45.calc_curvature(angle, v, 0.0))
    # the platform's own specs stay (identification, the receive-only path)
    self.assertAlmostEqual(YL.config.specs.wheelbase, 3.040, places=6)
    self.assertEqual(YL.config.specs.steerRatio, 12.0)

  def test_only_these_fields_differ_from_the_hw45(self):
    for alpha_long, expected in ((False, {"carFingerprint", "alphaLongitudinalAvailable"}),
                                 (True, {"carFingerprint", "alphaLongitudinalAvailable", "openpilotLongitudinalControl", "safetyConfigs"})):
      with self.subTest(alpha_long=alpha_long):
        yl, hw45 = flat(params(YL, alpha_long=alpha_long).to_dict()), flat(params(HW45, alpha_long=alpha_long).to_dict())
        self.assertEqual(set(yl), set(hw45))
        self.assertEqual({k for k in yl if yl[k] != hw45[k]}, expected)

  def test_receive_only_otherwise(self):
    cases = [("gen1", gen1_fingerprint())]
    no_vehicle_bus = gen2_fingerprint()
    del no_vehicle_bus[CANBUS.vehicle][0x3F5]
    cases.append(("no 0x3F5", no_vehicle_bus))
    no_bus1 = gen2_fingerprint()
    no_bus1[CANBUS.vehicle].clear()
    cases.append(("no bus 1", no_bus1))
    for bus, addrs in GEN2_REQUIRED_MSGS.items():
      for addr in addrs:
        fingerprint = gen2_fingerprint()
        del fingerprint[bus][addr]
        cases.append((f"missing {bus}:{hex(addr)}", fingerprint))
    missing_marker = gen2_fingerprint()
    del missing_marker[CANBUS.autopilot_party][0x489]
    cases.append(("missing 3-bit marker", missing_marker))
    for name, fingerprint in cases:
      for alpha_long in (False, True):
        with self.subTest(name, alpha_long=alpha_long):
          CP = params(YL, fingerprint, alpha_long)
          self.assertTrue(CP.dashcamOnly)
          self.assertEqual([(c.safetyModel, c.safetyParam) for c in CP.safetyConfigs], [(SafetyModel.noOutput, 0)])
          self.assertAlmostEqual(CP.wheelbase, 3.040, places=6)
          self.assertEqual(CP.steerRatio, 12.0)
          self.assertFalse(CP.alphaLongitudinalAvailable or CP.openpilotLongitudinalControl)

  def test_marks_only_on_the_model_y_l(self):
    self.assertEqual(GEN2_LATERAL_ONLY_PLATFORMS, frozenset((YL,)))
    self.assertEqual(set(GEN2_CONTROL_VEHICLE_MODEL), {YL})
    self.assertEqual(GEN2_CONTROL_VEHICLE_MODEL[YL], HW45.config.specs.override(steerRatio=HW45_GEN2_STEER_RATIO))
    self.assertEqual(GEN2_CONTROL_PLATFORMS, frozenset((HW45, YL)))
    self.assertEqual(GEN2_RECEIVE_PLATFORMS, frozenset((HW45, YL)))
    self.assertEqual(GEN2_LATERAL_ONLY_TX, ((STEERING_CONTROL, CANBUS.party), (EAC_MONITOR, CANBUS.party)))
    # every kovaFlags value as before: the platform flags, and the Model Y L ones equal the HW4.5 ones for the same CAN
    self.assertEqual(KOVA_PLATFORM_FLAGS, {HW45: TeslaKovaFlags.PASSIVE_ONLY, YL: TeslaKovaFlags.PASSIVE_ONLY})
    for fingerprint in (gen1_fingerprint(), gen2_fingerprint()):
      self.assertEqual(params(YL, fingerprint).kovaFlags, params(HW45, fingerprint).kovaFlags)
    self.assertTrue(gen2_lateral_only(params(YL)))
    self.assertTrue(gen2_lateral_only(params(YL, gen1_fingerprint())))
    for CP in (params(HW45), params(CAR.TESLA_MODEL_Y, gen1_fingerprint()), structs.CarParams(), object()):
      self.assertFalse(gen2_lateral_only(CP))

  def test_auto_cruise_and_vibration_not_supported(self):
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        yl, hw45 = params(YL, alpha_long=alpha_long), params(HW45, alpha_long=alpha_long)
        yl.alternativeExperience = hw45.alternativeExperience = TESLA_FLAGS  # as if card had set them (the settings on)
        self.assertFalse(tesla_auto_cruise_supported(yl) or tesla_auto_cruise_enabled(yl) or lane_departure_haptic_supported(yl))
        self.assertTrue(tesla_auto_cruise_supported(hw45) and tesla_auto_cruise_enabled(hw45) and lane_departure_haptic_supported(hw45))
        CC_yl, CC_hw45 = CarInterface(yl).CC, CarInterface(hw45).CC
        self.assertIsNone(CC_yl.auto_cruise_controller())
        self.assertFalse(CC_yl.lane_departure_haptic_enabled())
        self.assertIsNotNone(CC_hw45.auto_cruise_controller())
        self.assertTrue(CC_hw45.lane_departure_haptic_enabled())

  def test_host_angle_limits_are_the_hw45_ones(self):
    yl, hw45 = CarInterface(params(YL)).CC, CarInterface(params(HW45)).CC
    self.assertEqual(yl.VM.sR, hw45.VM.sR)
    self.assertEqual(yl.VM.l, hw45.VM.l)
    self.assertEqual(yl.VM.l, get_gen2_safety_CP().wheelbase)
    for v in (0.0, 2.0, 8.0, 15.0, 25.0, 35.0):
      for target in (-400.0, -90.0, -10.0, 3.0, 45.0, 400.0):
        for last in (-20.0, 0.0, 20.0):
          a = apply_steer_angle_limits_vm(target, last, v, last, True, CarControllerParams, yl.VM)
          b = apply_steer_angle_limits_vm(target, last, v, last, True, CarControllerParams, hw45.VM)
          self.assertEqual(a, b)


class TestModelYLSpeed(unittest.TestCase):
  def run_sna(self, CP, filtered: bool):
    h = CanHarness(CP)
    ret = h.run(100, merge(CLOSED_DOORS, {"DI_speed": {"DI_vehicleSpeed": 36.0}}))
    self.assertAlmostEqual(ret.vEgoRaw, 10.0, places=2)
    for _ in range(10):
      ret = h.step(merge(CLOSED_DOORS, {"DI_speed": {"DI_vehicleSpeed": DI_SPEED_SNA_KPH}}))
      self.assertAlmostEqual(ret.vEgoRaw, 10.0 if filtered else DI_SPEED_SNA_KPH / 3.6, places=2)
    ret = h.step(merge(CLOSED_DOORS, {"DI_speed": {"DI_vehicleSpeed": 18.0}}))
    self.assertAlmostEqual(ret.vEgoRaw, 5.0, places=2)

  def test_sna_kept_at_the_last_value(self):
    for name, CP in (("Model Y L control", params(YL)), ("Model Y L receive only", params(YL, gen1_fingerprint())),
                     ("HW4.5", params(HW45))):
      with self.subTest(name):
        self.run_sna(CP, True)
    self.run_sna(params(CAR.TESLA_MODEL_Y, gen1_fingerprint()), False)  # the regular Model Y as before (the input is SNA)


class SendCar(Car):
  """The 1211 Car harness (100 Hz, the real 0x3C2 idle frame every 0.1 s) with a CarControl each update like controlsd: enabled and
  latActive, cruise cancel = cruiseState.enabled and not enabled (controlsd.py:167 with pcmCruise), the request at the measured angle,
  the hud lane departure; every frame the car controller sends is kept with its phase."""

  def __init__(self, candidate, alpha_long=False, alt_exp=TESLA_FLAGS):
    CP = params(candidate, alpha_long=alpha_long)
    CP.alternativeExperience = alt_exp
    super().__init__(CP)
    self.sends: list[tuple[str, int, bytes, int]] = []

  def step(self, phase: str, engaged=False, depart=False, wheel=False, **kw):
    frames = [self.status(self.frame % 2, 1)]
    if self.frame % 10 == 0:
      frames.append(CanData(SWC_ADDR, PRESS_FRAME if wheel else IDLE_FRAME, CANBUS.vehicle))
    values = merge({"EPAS3S_sysStatus": {"EPAS3S_torsionBarTorque": 0.0}}, self.values(**kw))
    all_frames = self.common(values, (SWITCH,)) + frames
    all_frames.append(self.doors())
    self.frame += 1
    self.t += STEP_NS
    cs = self.CI.update([(self.t, all_frames)])
    CC = structs.CarControl()
    CC.enabled = CC.latActive = CC.longActive = engaged
    CC.actuators.steeringAngleDeg = float(cs.steeringAngleDeg)
    CC.cruiseControl.cancel = cs.cruiseState.enabled and not engaged
    CC.hudControl.leftLaneDepart = depart
    _, sends = self.CI.apply(CC.as_reader(), self.t)
    self.sends += [(phase, addr, bytes(dat), bus) for addr, dat, bus in sends]
    return cs

  def run(self, phase: str, seconds: float, **kw):
    for _ in range(int(round(seconds * 100))):
      self.step(phase, **kw)

  def scenario(self):
    """the same inputs on every car: standby, the accelerator release (automatic cruise), TACC on with openpilot off (cancel),
    openpilot engaged with a lane departure warning, a wheel press and release while engaged, TACC off"""
    self.run("standby", 1.5)
    self.run("gas", 0.5, gas=True)
    self.run("release", 0.5)
    self.run("cancel", 1.0, cruise=ENABLED)
    self.run("engaged", 1.0, cruise=ENABLED, engaged=True)
    self.run("depart", 1.0, cruise=ENABLED, engaged=True, depart=True)
    self.run("wheel", 0.3, cruise=ENABLED, engaged=True, wheel=True)
    self.run("wheel_release", 0.5, cruise=ENABLED, engaged=True)
    self.run("off", 0.5, cruise=STANDBY)
    return self.sends


def of(sends, *, phase=None, addr=None):
  return [s for s in sends if (phase is None or s[0] == phase) and (addr is None or s[1] == addr)]


class TestModelYLSends(unittest.TestCase):
  def test_steering_frames_only(self):
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        yl = SendCar(YL, alpha_long).scenario()
        self.assertEqual({(addr, bus) for _, addr, _, bus in yl}, set(GEN2_LATERAL_ONLY_TX))
        self.assertTrue(all(haptic_bit(dat) == 0 for _, _, dat, _ in of(yl, addr=STEERING_CONTROL)))
        self.assertTrue(all(control_type(dat) == 1 for _, _, dat, _ in of(yl, phase="engaged", addr=STEERING_CONTROL)))
        self.assertTrue(all(control_type(dat) == 0 for _, _, dat, _ in of(yl, phase="cancel", addr=STEERING_CONTROL)))
        self.assertEqual(len(of(yl, addr=STEERING_CONTROL)), 340)  # 6.8 s at 100 Hz, every 2nd update
        self.assertEqual(len(of(yl, addr=EAC_MONITOR)), 68)        # every 10th update

  def test_hw45_same_inputs_as_before(self):
    # positive control: the inputs turn the features on on the HW4.5
    hw45 = SendCar(HW45).scenario()
    self.assertEqual([(dat, bus) for _, _, dat, bus in of(hw45, addr=SWC_ADDR)], [(PRESS_FRAME, CANBUS.vehicle)])  # O4
    self.assertEqual(of(hw45, addr=SWC_ADDR)[0][0], "release")
    cancels = of(hw45, phase="cancel", addr=DAS_CONTROL)  # O2: the stock cruise cancel every update
    self.assertEqual(len(cancels), 100)
    self.assertEqual({das_control(dat)[0] for _, _, dat, _ in cancels}, {ACC_CANCEL})
    self.assertEqual(of(hw45, phase="engaged", addr=DAS_CONTROL), [])
    self.assertTrue(all(haptic_bit(dat) == 1 for _, _, dat, _ in of(hw45, phase="depart", addr=STEERING_CONTROL)))  # O6
    self.assertTrue(all(haptic_bit(dat) == 0 for _, _, dat, _ in of(hw45, phase="engaged", addr=STEERING_CONTROL)))
    # openpilot longitudinal on the HW4.5: DAS_control every 4th update and the wheel cancel 13 after the release (O1, O2)
    hw45_long = SendCar(HW45, alpha_long=True).scenario()
    self.assertTrue(hw45_long and len(of(hw45_long, phase="engaged", addr=DAS_CONTROL)) == 25)
    self.assertEqual({das_control(dat)[0] for _, _, dat, _ in of(hw45_long, phase="engaged", addr=DAS_CONTROL)}, {ACC_ON})
    self.assertIn(ACC_CANCEL, {das_control(dat)[0] for _, _, dat, _ in of(hw45_long, phase="wheel_release", addr=DAS_CONTROL)})

  def test_model_y_l_steering_frames_are_the_hw45_ones(self):
    # the 0x488 and 0x27D the Model Y L sends are the HW4.5's byte for byte, but for the vibration the HW4.5 adds while it departs
    for alpha_long in (False, True):
      with self.subTest(alpha_long=alpha_long):
        yl, hw45 = SendCar(YL, alpha_long).scenario(), SendCar(HW45, alpha_long).scenario()
        for phase in ("standby", "gas", "release", "cancel", "engaged", "wheel", "wheel_release", "off"):
          for addr in (STEERING_CONTROL, EAC_MONITOR):
            self.assertEqual(of(yl, phase=phase, addr=addr), of(hw45, phase=phase, addr=addr), (phase, hex(addr)))
        depart_yl = [dat for _, _, dat, _ in of(yl, phase="depart", addr=STEERING_CONTROL)]
        depart_hw45 = [dat for _, _, dat, _ in of(hw45, phase="depart", addr=STEERING_CONTROL)]
        self.assertEqual(len(depart_yl), len(depart_hw45))
        for a, b in zip(depart_yl, depart_hw45, strict=True):
          self.assertEqual((a[0] & 0x7F, a[1], a[2]), (b[0] & 0x7F, b[1], b[2]))  # only the vibration bit (and the checksum) differ


if __name__ == "__main__":
  unittest.main()
