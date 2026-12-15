from types import SimpleNamespace

from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.volkswagen import mebutils
from opendbc.car.volkswagen.mebutils import BANNER_FRAMES, LEAD_DEBOUNCE, MebClusterEvents, map_speed_to_acc_tempolimit

ACTIVE, ENABLED = 3, 2


def hud(limit=0, event=0, speed=0, lead_limiting=False):
  return SimpleNamespace(naviSpeedLimit=limit, naviEventType=event, naviEventSpeed=speed, leadLimiting=lead_limiting)


def test_tempolimit():
  assert map_speed_to_acc_tempolimit(0.) == 0
  assert map_speed_to_acc_tempolimit(50 * CV.KPH_TO_MS) == 11
  assert map_speed_to_acc_tempolimit(52 * CV.KPH_TO_MS) == 11
  assert map_speed_to_acc_tempolimit(110 * CV.KPH_TO_MS) == 22
  assert map_speed_to_acc_tempolimit(300 * CV.KPH_TO_MS) == 30


def test_camera_ahead_only_while_active():
  ev = MebClusterEvents()
  assert ev.update(hud(limit=60), ACTIVE, False) == (4, 60 * CV.KPH_TO_MS, 0, 0)
  assert ev.update(hud(limit=60), ENABLED, False) == (0, 0., 0, 0)


def test_ready_to_start():
  assert MebClusterEvents().update(hud(), ACTIVE, True)[0] == 3


def test_curve_banner_then_icon():
  ev = MebClusterEvents()
  for _ in range(BANNER_FRAMES):
    assert ev.update(hud(event=mebutils.NAVI_EVENT_CURVE, speed=-45), ACTIVE, False) == (8, 0., 45, 0)
  # left curve banner 8 -> icon 6, right banner 7 -> icon 7
  assert ev.update(hud(event=mebutils.NAVI_EVENT_CURVE, speed=-45), ACTIVE, False) == (0, 0., 0, 6)
  for _ in range(BANNER_FRAMES):
    assert ev.update(hud(event=mebutils.NAVI_EVENT_CURVE, speed=45), ACTIVE, False)[0] == 7
  assert ev.update(hud(event=mebutils.NAVI_EVENT_CURVE, speed=45), ACTIVE, False)[3] == 7
  # a turn: banner 9, icon 8
  for _ in range(BANNER_FRAMES):
    assert ev.update(hud(event=mebutils.NAVI_EVENT_TURN, speed=25), ACTIVE, False) == (9, 0., 25, 0)
  assert ev.update(hud(event=mebutils.NAVI_EVENT_TURN, speed=25), ACTIVE, False)[3] == 8


def test_road_limit_banner_on_change_then_badge():
  ev = MebClusterEvents()
  for _ in range(BANNER_FRAMES):
    assert ev.update(hud(event=mebutils.NAVI_EVENT_ROAD_LIMIT, speed=50), ACTIVE, False) == (5, 50 * CV.KPH_TO_MS, 0, 0)
  assert ev.update(hud(event=mebutils.NAVI_EVENT_ROAD_LIMIT, speed=50), ACTIVE, False) == (0, 0., 0, 4)
  # a short gap and the same limit again: no new banner
  ev.update(hud(), ACTIVE, False)
  assert ev.update(hud(event=mebutils.NAVI_EVENT_ROAD_LIMIT, speed=50), ACTIVE, False)[3] == 4
  # the lead sets the speed for ~2 s: the lead highlight instead of the badge
  for _ in range(LEAD_DEBOUNCE):
    ev.update(hud(event=mebutils.NAVI_EVENT_ROAD_LIMIT, speed=50, lead_limiting=True), ACTIVE, False)
  assert ev.update(hud(event=mebutils.NAVI_EVENT_ROAD_LIMIT, speed=50, lead_limiting=True), ACTIVE, False)[3] == 0


class _Packer:
  def make_can_msg(self, name, bus, values):
    return name, bus, values


def ea_frame(status, texte=5, hide_error=True):
  from opendbc.car.volkswagen.mebcan import create_blinker_control
  stock = {"COUNTER": 3, "EA_Texte": texte, "EA_Blinken": 0, "EA_Unknown": 0}
  return create_blinker_control(_Packer(), 0, stock, {"EA_Funktionsstatus": status}, False, False, hide_error)[2]


def test_ea_fault_text_always_shown():
  # 7 reversible / 8 irreversible fault: the driver sees it even while openpilot steers
  for status in (7, 8):
    assert ea_frame(status)["EA_Texte"] == 5
  # 3-6 an active intervention keeps its text too
  for status in (3, 4, 5, 6):
    assert ea_frame(status)["EA_Texte"] == 5


def test_ea_init_off_text_hidden_only_while_steering():
  for status in (0, 1):
    assert ea_frame(status)["EA_Texte"] == 0
    assert ea_frame(status, hide_error=False)["EA_Texte"] == 5


def test_ea_safety_flag_follows_stock_ea():
  from opendbc.car.structs import CarParams
  from opendbc.car.volkswagen.interface import CarInterface
  from opendbc.car.volkswagen.values import CAR, VolkswagenFlags, VolkswagenSafetyFlags

  def params(bus2):
    fingerprint = {0: {}, 1: {}, 2: dict.fromkeys(bus2, 8)}
    cp = CarInterface.get_params(CAR.VOLKSWAGEN_ID4_MK1, fingerprint, [], False, False, False)
    meb = [c for c in cp.safetyConfigs if c.safetyModel == CarParams.SafetyModel.volkswagenMeb][0]
    return bool(cp.flags & VolkswagenFlags.STOCK_EA_PRESENT), bool(meb.safetyParam & VolkswagenSafetyFlags.MEB_STOCK_EA)

  assert params((0x1A4, 0x1F0)) == (True, True)
  assert params((0x1F0,)) == (False, False)  # EA_02 without EA_01: not relayed, panda keeps forwarding it
  assert params(()) == (False, False)
