import pyray as rl
from dataclasses import dataclass
from openpilot.common.constants import CV
from openpilot.selfdrive.ui.onroad.exp_button import ExpButton
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

# Constants
SET_SPEED_NA = 255
KM_TO_MILE = 0.621371
CRUISE_DISABLED_CHAR = '–'


@dataclass(frozen=True)
class UIConfig:
  header_height: int = 300
  border_size: int = 30
  button_size: int = 192
  set_speed_width_metric: int = 200
  set_speed_width_imperial: int = 172
  set_speed_height: int = 204
  advised_speed_height: int = 150
  advised_speed_gap: int = 20
  wheel_icon_size: int = 144


@dataclass(frozen=True)
class FontSizes:
  current_speed: int = 176
  speed_unit: int = 66
  max_speed: int = 40
  set_speed: int = 90
  advised_label: int = 32
  advised_speed: int = 72


@dataclass(frozen=True)
class Colors:
  WHITE = rl.WHITE
  DISENGAGED = rl.Color(145, 155, 149, 255)
  OVERRIDE = rl.Color(145, 155, 149, 255)  # Added
  ENGAGED = rl.Color(128, 216, 166, 255)
  DISENGAGED_BG = rl.Color(0, 0, 0, 153)
  OVERRIDE_BG = rl.Color(145, 155, 149, 204)
  ENGAGED_BG = rl.Color(128, 216, 166, 204)
  GREY = rl.Color(166, 166, 166, 255)
  DARK_GREY = rl.Color(114, 114, 114, 255)
  BLACK_TRANSLUCENT = rl.Color(0, 0, 0, 166)
  WHITE_TRANSLUCENT = rl.Color(255, 255, 255, 200)
  BORDER_TRANSLUCENT = rl.Color(255, 255, 255, 75)
  HEADER_GRADIENT_START = rl.Color(0, 0, 0, 114)
  HEADER_GRADIENT_END = rl.BLANK
  ADVISED_LOWER = rl.Color(255, 175, 3, 255)
  ADVISED_EXCEEDED = rl.Color(255, 80, 60, 255)


# The advised speed follows a tighter curve at once and a looser one slowly, so it doesn't flicker
ADVISED_TAU_DOWN = 0.3  # s
ADVISED_TAU_UP = 1.5    # s
ADVISED_MAX_KPH = 150   # above this the road ahead is straight enough to show nothing
# hysteresis, so the color doesn't blink when the speeds hover around a threshold
ADVISED_LIMITED_ON_KPH = 1.0    # orange once the curves ahead need this much less than the set speed
ADVISED_LIMITED_OFF_KPH = 0.3
ADVISED_EXCEEDED_ON_KPH = 3.0   # red once the car is this much faster than the curves ahead allow
ADVISED_EXCEEDED_OFF_KPH = 1.0

UI_CONFIG = UIConfig()
FONT_SIZES = FontSizes()
COLORS = Colors()


class HudRenderer(Widget):
  def __init__(self):
    super().__init__()
    """Initialize the HUD renderer."""
    self.is_cruise_set: bool = False
    self.is_cruise_available: bool = True
    self.set_speed: float = SET_SPEED_NA
    self.speed: float = 0.0
    self.v_ego_cluster_seen: bool = False
    self.curve_speed: float = 0.0     # in display units, 0 if no curve ahead
    self.advised_speed: float = 0.0   # in display units, 0 to show nothing
    self.advised_limited: bool = False  # True when the curves ahead lower it below the set speed
    self.advised_exceeded: bool = False  # True when the car is faster than the curves ahead allow
    self._curve_speed_filtered: float = 0.0

    self._font_semi_bold: rl.Font = gui_app.font(FontWeight.SEMI_BOLD)
    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)
    self._font_medium: rl.Font = gui_app.font(FontWeight.MEDIUM)

    self._exp_button: ExpButton = ExpButton(UI_CONFIG.button_size, UI_CONFIG.wheel_icon_size)

  def _update_state(self) -> None:
    """Update HUD state based on car state and controls state."""
    sm = ui_state.sm
    if sm.recv_frame["carState"] < ui_state.started_frame:
      self.is_cruise_set = False
      self.set_speed = SET_SPEED_NA
      self.speed = 0.0
      self.curve_speed = 0.0
      self.advised_speed = 0.0
      self.advised_limited = False
      self.advised_exceeded = False
      self._curve_speed_filtered = 0.0
      return

    controls_state = sm['controlsState']
    car_state = sm['carState']

    v_cruise_cluster = car_state.vCruiseCluster
    self.set_speed = (
      controls_state.vCruiseDEPRECATED if v_cruise_cluster == 0.0 else v_cruise_cluster
    )
    self.is_cruise_set = 0 < self.set_speed < SET_SPEED_NA
    self.is_cruise_available = self.set_speed != -1

    if self.is_cruise_set and not ui_state.is_metric:
      self.set_speed *= KM_TO_MILE

    v_ego_cluster = car_state.vEgoCluster
    self.v_ego_cluster_seen = self.v_ego_cluster_seen or v_ego_cluster != 0.0
    v_ego = v_ego_cluster if self.v_ego_cluster_seen else car_state.vEgo
    speed_conversion = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    self.speed = max(0.0, v_ego * speed_conversion)

    # Advised speed: the set speed, lowered when the steering can't hold the curves ahead at that speed
    max_speed = ADVISED_MAX_KPH * (1 if ui_state.is_metric else KM_TO_MILE)
    curve_speed = sm['selfdriveState'].curveSpeed * speed_conversion
    target = curve_speed if 0 < curve_speed < max_speed else max_speed
    filtered = self._curve_speed_filtered if self._curve_speed_filtered > 0 else target
    tau = ADVISED_TAU_DOWN if target < filtered else ADVISED_TAU_UP
    self._curve_speed_filtered = filtered + (target - filtered) * min(max(rl.get_frame_time(), 0.0) / tau, 1.0)
    self.curve_speed = self._curve_speed_filtered if self._curve_speed_filtered < max_speed - 0.5 else 0.0

    unit = 1 if ui_state.is_metric else KM_TO_MILE
    if self.curve_speed <= 0:
      self.advised_limited = self.advised_exceeded = False
    else:
      margin = (ADVISED_LIMITED_OFF_KPH if self.advised_limited else ADVISED_LIMITED_ON_KPH) * unit
      self.advised_limited = not self.is_cruise_set or self.curve_speed < self.set_speed - margin
      # also when the driver is above a set speed the curve allows, pressing the gas
      margin = (ADVISED_EXCEEDED_OFF_KPH if self.advised_exceeded else ADVISED_EXCEEDED_ON_KPH) * unit
      self.advised_exceeded = self.speed > self.curve_speed + margin

    if self.advised_limited:
      self.advised_speed = self.curve_speed
    else:
      self.advised_speed = self.set_speed if self.is_cruise_set else 0.0

  def _render(self, rect: rl.Rectangle) -> None:
    """Render HUD elements to the screen."""
    # Draw the header background
    rl.draw_rectangle_gradient_v(
      int(rect.x),
      int(rect.y),
      int(rect.width),
      UI_CONFIG.header_height,
      COLORS.HEADER_GRADIENT_START,
      COLORS.HEADER_GRADIENT_END,
    )

    if self.is_cruise_available:
      self._draw_set_speed(rect)
      self._draw_advised_speed(rect)

    self._draw_current_speed(rect)

    button_x = rect.x + rect.width - UI_CONFIG.border_size - UI_CONFIG.button_size
    button_y = rect.y + UI_CONFIG.border_size
    self._exp_button.render(rl.Rectangle(button_x, button_y, UI_CONFIG.button_size, UI_CONFIG.button_size))

  def user_interacting(self) -> bool:
    return self._exp_button.is_pressed

  def _draw_set_speed(self, rect: rl.Rectangle) -> None:
    """Draw the MAX speed indicator box."""
    set_speed_width = UI_CONFIG.set_speed_width_metric if ui_state.is_metric else UI_CONFIG.set_speed_width_imperial
    x = rect.x + 60 + (UI_CONFIG.set_speed_width_imperial - set_speed_width) // 2
    y = rect.y + 45

    set_speed_rect = rl.Rectangle(x, y, set_speed_width, UI_CONFIG.set_speed_height)
    rl.draw_rectangle_rounded(set_speed_rect, 0.35, 10, COLORS.BLACK_TRANSLUCENT)
    rl.draw_rectangle_rounded_lines_ex(set_speed_rect, 0.35, 10, 6, COLORS.BORDER_TRANSLUCENT)

    max_color = COLORS.GREY
    set_speed_color = COLORS.DARK_GREY
    if self.is_cruise_set:
      set_speed_color = COLORS.WHITE
      if ui_state.status == UIStatus.ENGAGED:
        max_color = COLORS.ENGAGED
      elif ui_state.status == UIStatus.DISENGAGED:
        max_color = COLORS.DISENGAGED
      elif ui_state.status == UIStatus.OVERRIDE:
        max_color = COLORS.OVERRIDE

    max_text = tr("MAX")
    max_text_width = measure_text_cached(self._font_semi_bold, max_text, FONT_SIZES.max_speed).x
    rl.draw_text_ex(
      self._font_semi_bold,
      max_text,
      rl.Vector2(x + (set_speed_width - max_text_width) / 2, y + 27),
      FONT_SIZES.max_speed,
      0,
      max_color,
    )

    set_speed_text = CRUISE_DISABLED_CHAR if not self.is_cruise_set else str(round(self.set_speed))
    speed_text_width = measure_text_cached(self._font_bold, set_speed_text, FONT_SIZES.set_speed).x
    rl.draw_text_ex(
      self._font_bold,
      set_speed_text,
      rl.Vector2(x + (set_speed_width - speed_text_width) / 2, y + 77),
      FONT_SIZES.set_speed,
      0,
      set_speed_color,
    )

  def _draw_advised_speed(self, rect: rl.Rectangle) -> None:
    """Draw the advised speed box below MAX: white when it's the set speed, orange when the curves ahead
    need less, red when the car is already faster than the curves ahead allow."""
    width = UI_CONFIG.set_speed_width_metric if ui_state.is_metric else UI_CONFIG.set_speed_width_imperial
    x = rect.x + 60 + (UI_CONFIG.set_speed_width_imperial - width) // 2
    y = rect.y + 45 + UI_CONFIG.set_speed_height + UI_CONFIG.advised_speed_gap

    box = rl.Rectangle(x, y, width, UI_CONFIG.advised_speed_height)
    rl.draw_rectangle_rounded(box, 0.35, 10, COLORS.BLACK_TRANSLUCENT)
    rl.draw_rectangle_rounded_lines_ex(box, 0.35, 10, 6, COLORS.BORDER_TRANSLUCENT)

    label = tr("ADVISED")
    label_width = measure_text_cached(self._font_semi_bold, label, FONT_SIZES.advised_label).x
    rl.draw_text_ex(self._font_semi_bold, label, rl.Vector2(x + (width - label_width) / 2, y + 20),
                    FONT_SIZES.advised_label, 0, COLORS.GREY)

    color = COLORS.DARK_GREY
    if self.advised_speed > 0:
      text = str(round(self.advised_speed))
      if self.advised_exceeded:
        color = COLORS.ADVISED_EXCEEDED
      elif self.advised_limited:
        color = COLORS.ADVISED_LOWER
      else:
        color = COLORS.WHITE
    else:
      text = CRUISE_DISABLED_CHAR
    text_width = measure_text_cached(self._font_bold, text, FONT_SIZES.advised_speed).x
    rl.draw_text_ex(self._font_bold, text, rl.Vector2(x + (width - text_width) / 2, y + 62), FONT_SIZES.advised_speed, 0, color)

  def _draw_current_speed(self, rect: rl.Rectangle) -> None:
    """Draw the current vehicle speed and unit."""
    speed_text = str(round(self.speed))
    speed_text_size = measure_text_cached(self._font_bold, speed_text, FONT_SIZES.current_speed)
    speed_pos = rl.Vector2(rect.x + rect.width / 2 - speed_text_size.x / 2, 180 - speed_text_size.y / 2)
    rl.draw_text_ex(self._font_bold, speed_text, speed_pos, FONT_SIZES.current_speed, 0, COLORS.WHITE)

    unit_text = tr("km/h") if ui_state.is_metric else tr("mph")
    unit_text_size = measure_text_cached(self._font_medium, unit_text, FONT_SIZES.speed_unit)
    unit_pos = rl.Vector2(rect.x + rect.width / 2 - unit_text_size.x / 2, 290 - unit_text_size.y / 2)
    rl.draw_text_ex(self._font_medium, unit_text, unit_pos, FONT_SIZES.speed_unit, 0, COLORS.WHITE_TRANSLUCENT)
