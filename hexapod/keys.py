"""Keyboard driving for the viewer.

The stock MuJoCo viewer already uses letters, digits and F-keys for its own
toggles, so driving uses the arrow/navigation block.
"""

from __future__ import annotations

from .controller import HexapodController
from .gaits import GAITS

# GLFW key codes
KEY = {
    "RIGHT": 262, "LEFT": 263, "DOWN": 264, "UP": 265,
    "PAGE_UP": 266, "PAGE_DOWN": 267, "HOME": 268, "END": 269,
    "INSERT": 260, "DELETE": 261,
}

HELP = (
    "Up/Down     forward / back\n"
    "Left/Right  turn\n"
    "Home/End    strafe left / right\n"
    "PgUp/PgDn   body up / down\n"
    "Insert      next gait\n"
    "Delete      stop"
)

SPEED_STEP = 0.02  # m/s
TURN_STEP = 0.1  # rad/s
HEIGHT_STEP = 0.005  # m
MAX_SPEED = 0.3  # m/s (the gait also limits speed by max stride)
MAX_TURN = 1.0  # rad/s


class KeyControls:
    def __init__(self, controller: HexapodController):
        self.controller = controller
        self.selected_gait = controller.gait
        self.height_target = controller.body_height

    def _nudge(self, axis: int, step: float, limit: float) -> None:
        cmd = list(self.controller.target_command)
        cmd[axis] = min(max(cmd[axis] + step, -limit), limit)
        # Never let the target run past what the gait can do, so the opposite key acts at once.
        self.controller.set_command(*(round(v, 6) for v in self.controller.clamp_command(*cmd)))

    def handle(self, keycode: int) -> str | None:
        """Apply one key press. Returns a short description of what changed, or None."""
        if keycode == KEY["UP"]:
            self._nudge(0, SPEED_STEP, MAX_SPEED)
        elif keycode == KEY["DOWN"]:
            self._nudge(0, -SPEED_STEP, MAX_SPEED)
        elif keycode == KEY["LEFT"]:
            self._nudge(2, TURN_STEP, MAX_TURN)
        elif keycode == KEY["RIGHT"]:
            self._nudge(2, -TURN_STEP, MAX_TURN)
        elif keycode == KEY["HOME"]:
            self._nudge(1, SPEED_STEP, MAX_SPEED)
        elif keycode == KEY["END"]:
            self._nudge(1, -SPEED_STEP, MAX_SPEED)
        elif keycode == KEY["DELETE"]:
            self.controller.set_command(0, 0, 0)
            return "stop"
        elif keycode == KEY["INSERT"]:
            names = list(GAITS)
            self.selected_gait = names[(names.index(self.selected_gait) + 1) % len(names)]
            self.controller.set_gait(self.selected_gait)
            return self.selected_gait
        elif keycode in (KEY["PAGE_UP"], KEY["PAGE_DOWN"]):
            step = HEIGHT_STEP if keycode == KEY["PAGE_UP"] else -HEIGHT_STEP
            self.height_target = self.controller.set_body_height(round(self.height_target + step, 6))
            return f"height {self.height_target * 1000:.0f} mm"
        else:
            return None
        return "command"
