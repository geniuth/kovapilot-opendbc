"""KOVA kova_lowspeedlead_1220 (janpoo 2026-12-20 16:48:27 글 1584115250754617357 'B로 하고 이부분은 현대기아에도 동일하게 적용해줘',
17:00:02 글 1584118165875458091 '시속 몇 이상부터 켤지는 사용자 설정으로 빼자 테슬라도 원래는 0 이상은 다 켤수 있는거잖아?', 17:16:39 글
1584122348532011172 'B 가 좋을것 같은데?', 17:26:50 글 1584124912447127553 '승인'): one rule for every moment comma turns the automatic
cruise on by itself, with the host setting engagement.auto_cruise_no_lead_speed ('앞차 없이 켜는 속도', km/h): at or above the setting as
before (the other conditions unchanged), below it only while comma sees a lead (also standing still). Setting 0: whatever the speed and
the lead. A value that is missing or not one of CHOICES_KPH (out of range, not a number, unreadable) runs DEFAULT_KPH, the product
default - the one that turns on less, never 0.
The callers: the Tesla HW4.5 automatic cruise at the accelerator release (tesla/stock_auto_cruise.py, before: above 25 km/h), the
Hyundai/Kia stock longitudinal automatic cruise at the accelerator press and release, CAN FD and CAN (hyundai/stock_auto_cruise.py,
before: above 10 km/h or a lead), and kovapilot pedal resume and first start with openpilot longitudinal at the accelerator, the first
start and the brake release while moving (before: at any speed); there the soft hold (standing in Drive with the brake held longer
than 0.6 s) and the standing brake release next to a close lead stay as they are. panda looks at the speed on none of them.
KOVA kova_lowspeedlead_1220: 콤마가 자동 크루즈를 스스로 켜는 모든 순간의 한 규칙 — 설정 속도 이상이면 지금처럼, 밑이면 콤마가 앞차를 볼 때만
(서 있어도). 0 이면 속도·앞차 상관없이. 값이 없거나 고를 값이 아니면 25(제품 기본, 덜 켜지는 쪽).
KOVA kova_minspeed_1227 (janpoo 2026-12-27 14:43:18 글 1586620470906589246 '상시조향과 자동크루즈의 최저 활성 속도를 사용자 설정으로',
14:47:03 글 1586621414859870249 '1. A 2. A'): the choices go to 0..60 km/h (5 km/h steps, the default 25 as before), and the host
setting engagement.auto_cruise_min_speed_lead ('앞차 있어도 최저 속도 지킴', 0 off = as before): on, a lead seen by comma no longer
lets a start below the setting (lead_counts). Every caller passes its lead through lead_counts, so the rule stays this one place.
KOVA kova_minspeed_1227: 고를 값 0~60(5 단위, 기본 25 그대로) · '앞차 있어도 최저 속도 지킴' 켬이면 앞차를 봐도 설정 밑에서는 스스로 안 켬
(끔 = 지금 그대로). 부르는 곳 모두 lead_counts 를 거쳐 규칙은 이 한 곳.
"""
import math

DEFAULT_KPH = 25.0
CHOICES_KPH = (0, 5, 10, 15, 20, 25, 30, 35, 40, 45, 50, 55, 60)  # KOVA kova_minspeed_1227: was up to 40


def no_lead_min_kph(value) -> float:
  """The setting as the rule takes it (km/h): one of CHOICES_KPH, else DEFAULT_KPH. KOVA: 고를 값이 아니면 25."""
  if type(value) is bool or not isinstance(value, (int, float)) or not math.isfinite(value) or value not in CHOICES_KPH:
    return DEFAULT_KPH
  return float(value)


def no_lead_start_allowed(speed_kph: float, lead_visible: bool, min_kph=DEFAULT_KPH) -> bool:
  """The speed part of a start comma makes by itself: setting 0, a lead seen by comma, or at or above the setting.
  KOVA: 설정 0 이거나 콤마가 앞차를 보거나 설정 속도 이상이면 True."""
  limit = no_lead_min_kph(min_kph)
  return limit <= 0 or bool(lead_visible) or speed_kph >= limit


def min_speed_lead_on(value) -> bool:
  """KOVA kova_minspeed_1227: the host setting engagement.auto_cruise_min_speed_lead as the rule takes it - on only for exactly 1
  (an int, not a bool); anything else (missing, out of range, text) is the default off = as before. KOVA: 정확히 1 일 때만 켬."""
  return type(value) is int and value == 1


def lead_counts(lead_visible: bool, keep_min_speed_with_lead: bool = False) -> bool:
  """KOVA kova_minspeed_1227: the lead the rule may count - none while '앞차 있어도 최저 속도 지킴' is on (True, the host passes
  min_speed_lead_on of the setting: then only the speed decides below the setting), else comma's lead as before.
  KOVA: 지킴 켬(True)이면 앞차 0(속도만), 그 밖은 지금처럼."""
  return bool(lead_visible) and keep_min_speed_with_lead is not True
