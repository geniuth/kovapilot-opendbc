"""KOVA VW MEB (geniu 2026-12-22): the MEB steering is comma 1.0's (opendbc 66b40028): curvature feedback gains, the measured curvature
gap added to the request, the 1.0 Nm driver allowance. KOVA: MEB 조향은 공식 1.0 값."""
from collections import defaultdict
from types import SimpleNamespace

import pytest

from opendbc.car.car_helpers import interfaces
from opendbc.car.structs import car
from opendbc.car.volkswagen.values import CAR


def _params():
  CP = interfaces[CAR.VOLKSWAGEN_ID4_MK1].get_non_essential_params(CAR.VOLKSWAGEN_ID4_MK1)
  CP.openpilotLongitudinalControl = False
  return CP


def test_feedback_gains():
  pid = _params().lateralTuning.pid
  assert list(pid.kpBP) == [10., 40.] and list(pid.kpV) == pytest.approx([0., 1.45])
  assert list(pid.kiBP) == [10., 40.] and list(pid.kiV) == pytest.approx([0., 0.12])
  assert pid.kf == 1.


def test_measured_curvature_gap_and_driver_allowance():
  CI = interfaces[CAR.VOLKSWAGEN_ID4_MK1](_params())
  CI.CC.CP.openpilotLongitudinalControl = False
  assert CI.CC.CCP.STEER_DRIVER_ALLOWANCE == 100
  CC = car.CarControl.new_message(latActive=True, enabled=True, currentCurvature=0.0010)
  CC.actuators.curvature = 0.0012
  CI.CS.out = SimpleNamespace(vEgo=20., vEgoRaw=20., steeringTorque=0., steeringPressed=False, cruiseState=SimpleNamespace(available=True))
  CI.CS.curvature_meas = 0.0009
  CI.CS.gra_stock_values = {"COUNTER": 0}
  CI.CS.ldw_stock_values = defaultdict(int)
  for _ in range(200):
    CI.CC.update(CC.as_reader(), CI.CS, 0)
  assert CI.CC.apply_curvature_last == pytest.approx(0.0012 + (0.0009 - 0.0010), abs=1e-6)
