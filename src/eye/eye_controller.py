from __future__ import annotations

from eye.eye_renderer import EyeConfig, clamp01, rotate_hue, smoothstep

HUE_PERIOD_S = 12.0
EYELID_OPEN = 0.8
BLINK_PERIOD_S = 4.0
BLINK_DURATION_S = 0.8
BLINK_CLOSE = 0.30
BLINK_HOLD = 0.45


class EyeController:
    def __init__(self, config: EyeConfig | None = None):
        self.config = config or EyeConfig()

        self.iris_color = self.config.iris_color
        self.striation_color = self.config.striation_color
        self.openness = EYELID_OPEN

        self.hue_turns = 0.0
        self.since_blink = BLINK_DURATION_S

    def update(self, dt: float) -> None:
        self._hue(dt)
        self._blink(dt)

    def _hue(self, dt: float) -> None:
        if HUE_PERIOD_S <= 0.0:
            return
        self.hue_turns = (self.hue_turns + dt / HUE_PERIOD_S) % 1.0
        self.iris_color = rotate_hue(self.config.iris_color, self.hue_turns)
        self.striation_color = rotate_hue(self.config.striation_color, self.hue_turns)

    def _blink(self, dt: float) -> None:
        if BLINK_PERIOD_S <= 0.0 or BLINK_DURATION_S <= 0.0:
            self.openness = EYELID_OPEN
            return

        self.since_blink = (self.since_blink + dt) % BLINK_PERIOD_S
        w = self.since_blink / BLINK_DURATION_S
        if w >= 1.0:
            self.openness = EYELID_OPEN
            return

        if w < BLINK_CLOSE:
            closed = smoothstep(0.0, BLINK_CLOSE, w)
        elif w < BLINK_HOLD:
            closed = 1.0
        else:
            closed = 1.0 - smoothstep(BLINK_HOLD, 1.0, w)
        self.openness = float(clamp01(EYELID_OPEN * (1.0 - closed)))
