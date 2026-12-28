import math
import numpy as np
import raylib_nb as rl
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget

# Same size and place as the MAX and ADVISED boxes together, on the other side of the screen
BOX_WIDTH = 200
BOX_HEIGHT = 374
BOX_MARGIN_X = 46
BOX_MARGIN_Y = 45

BAR_WIDTH = 60
BAR_LENGTH = 142
BAR_MARGIN_X = 28
BAR_MARGIN_Y = 23
BAR_RADIUS = 18
FILL_INSET = 5

BALANCE_HEIGHT = 20
BALL_RADIUS = 16
WARNING_FONT_SIZE = 96

MOTION_TAU = 0.08  # s, short enough for a request or a switch of a single message to still move them
BALL_POSITION = {"openpilot": 0.0, "none": 0.5, "stock": 1.0}

BOX_COLOR = rl.Color(0, 0, 0, 166)
BOX_BORDER_COLOR = rl.Color(255, 255, 255, 75)
GAS_COLOR = rl.Color(70, 211, 120, 255)
GAS_EMPTY_COLOR = rl.Color(24, 58, 38, 255)
BRAKE_COLOR = rl.Color(255, 80, 60, 255)
BRAKE_EMPTY_COLOR = rl.Color(74, 31, 27, 255)
WARNING_COLOR = rl.Color(255, 196, 0, 255)
WARNING_TEXT_COLOR = rl.Color(40, 28, 0, 255)
BALANCE_COLOR = rl.Color(70, 70, 70, 255)
BALL_COLOR = rl.WHITE
BALL_IDLE_COLOR = rl.Color(130, 130, 130, 255)


def gas_level(gas: float) -> float:
  return min(max(gas, 0.0), 1.0)


def brake_level(brake: float) -> float:
  """Most braking is a small part of the maximum: the square root makes it visible, and the harder brake is still the longer bar."""
  return math.sqrt(min(max(brake, 0.0), 1.0))


class LongRequestsRenderer(Widget):
  """What openpilot (left) and the car's own ACC (right) ask for: gas up, brake down.
  The data isn't filtered, bars and ball only glide to each new value instead of jumping there.
  The ball is on the side of the one that drives, in the middle when neither does. The car's side is yellow while its emergency braking isn't available."""
  def __init__(self):
    super().__init__()
    self._requests = None
    self._motion = FirstOrderFilter(np.zeros(5), MOTION_TAU, 1 / gui_app.target_fps, initialized=False)
    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)

  def _update_state(self) -> None:
    self._requests = None
    if ui_state.received_since_started("carOutput") and ui_state.sm.alive["carOutput"]:
      requests = ui_state.sm["carOutput"].longRequests
      # cars that don't report their requests have none in use
      if requests.openpilot.used or requests.stock.used:
        self._requests = requests

    if self._requests is None:
      self._motion.initialized = False  # start again from the values, without a glide
      return
    openpilot, stock = self._requests.openpilot, self._requests.stock
    self._motion.update(np.array([gas_level(openpilot.gas), brake_level(openpilot.brake), gas_level(stock.gas), brake_level(stock.brake),
                                  BALL_POSITION[str(self._requests.source)]]))

  def _render(self, rect: rl.Rectangle) -> None:
    if self._requests is None:
      return
    requests = self._requests
    op_gas, op_brake, stock_gas, stock_brake, ball = self._motion.x.tolist()

    box = rl.Rectangle(rect.x + rect.width - BOX_MARGIN_X - BOX_WIDTH, rect.y + BOX_MARGIN_Y, BOX_WIDTH, BOX_HEIGHT)
    rl.draw_rectangle_rounded(box, 0.35, 10, BOX_COLOR)
    rl.draw_rectangle_rounded_lines_ex(box, 0.35, 10, 6, BOX_BORDER_COLOR)

    left = box.x + BAR_MARGIN_X
    right = box.x + box.width - BAR_MARGIN_X - BAR_WIDTH
    self._draw_request(left, box, op_gas, op_brake)
    if requests.stockAebUnavailable:
      self._draw_warning(right, box)
    else:
      self._draw_request(right, box, stock_gas, stock_brake)
    self._draw_balance(left + BAR_WIDTH / 2, right + BAR_WIDTH / 2, box.y + box.height / 2, ball, requests.source == "none")

  @staticmethod
  def _bars(x: float, box: rl.Rectangle) -> tuple[rl.Rectangle, rl.Rectangle]:
    return (rl.Rectangle(x, box.y + BAR_MARGIN_Y, BAR_WIDTH, BAR_LENGTH),
            rl.Rectangle(x, box.y + box.height - BAR_MARGIN_Y - BAR_LENGTH, BAR_WIDTH, BAR_LENGTH))

  @staticmethod
  def _draw_rounded(rect: rl.Rectangle, radius: float, color: rl.Color) -> None:
    rl.draw_rectangle_rounded(rect, min(2 * radius / min(rect.width, rect.height), 1.0), 10, color)

  def _draw_request(self, x: float, box: rl.Rectangle, gas: float, brake: float) -> None:
    gas_bar, brake_bar = self._bars(x, box)
    self._draw_rounded(gas_bar, BAR_RADIUS, GAS_EMPTY_COLOR)
    self._draw_rounded(brake_bar, BAR_RADIUS, BRAKE_EMPTY_COLOR)

    # both start from the middle
    width, length = BAR_WIDTH - 2 * FILL_INSET, BAR_LENGTH - 2 * FILL_INSET
    gas *= length
    brake *= length
    if gas >= 1:
      self._draw_rounded(rl.Rectangle(x + FILL_INSET, gas_bar.y + BAR_LENGTH - FILL_INSET - gas, width, gas), BAR_RADIUS - FILL_INSET, GAS_COLOR)
    if brake >= 1:
      self._draw_rounded(rl.Rectangle(x + FILL_INSET, brake_bar.y + FILL_INSET, width, brake), BAR_RADIUS - FILL_INSET, BRAKE_COLOR)

  def _draw_warning(self, x: float, box: rl.Rectangle) -> None:
    size = measure_text_cached(self._font_bold, "!", WARNING_FONT_SIZE)
    for bar in self._bars(x, box):
      self._draw_rounded(bar, BAR_RADIUS, WARNING_COLOR)
      pos = rl.Vector2(bar.x + (bar.width - size.x) / 2, bar.y + (bar.height - size.y) / 2)
      rl.draw_text_ex(self._font_bold, "!", pos, WARNING_FONT_SIZE, 0, WARNING_TEXT_COLOR)

  def _draw_balance(self, left: float, right: float, y: float, ball: float, idle: bool) -> None:
    track = rl.Rectangle(left - BALANCE_HEIGHT / 2, y - BALANCE_HEIGHT / 2, right - left + BALANCE_HEIGHT, BALANCE_HEIGHT)
    self._draw_rounded(track, BALANCE_HEIGHT / 2, BALANCE_COLOR)
    rl.draw_circle_v(rl.Vector2(left + (right - left) * ball, y), BALL_RADIUS, BALL_IDLE_COLOR if idle else BALL_COLOR)
