"""Hardware-independent state machine for automated particle-trap runs."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum, auto
from typing import Callable


class ExperimentState(Enum):
    IDLE = auto()
    ADVANCING = auto()
    CLEARING_GLARE = auto()
    VERIFYING = auto()
    HOLDING = auto()
    REARMING = auto()
    REARM_WAITING_CLEAR = auto()
    WAITING_FOR_CONFIRMATION = auto()
    HOMING = auto()
    COMPLETE = auto()
    ABORTED = auto()


@dataclass(frozen=True)
class ExperimentConfig:
    advance_steps: int = 2048
    target_traps: int = 25
    stable_seconds: float = 1.5
    loss_stable_seconds: float = 0.25
    max_hold_seconds: float = 30.0
    max_advances: int = 25
    post_detection_turns: float = 0.25

    def validate(self) -> None:
        if not 1 <= abs(self.advance_steps) <= 1_000_000:
            raise ValueError("Advance steps must be between 1 and 1,000,000")
        if not 1 <= self.target_traps <= 10_000:
            raise ValueError("Target traps must be between 1 and 10,000")
        if not 1 <= self.max_advances <= 10_000:
            raise ValueError("Maximum advances must be between 1 and 10,000")
        if not 0 < self.stable_seconds <= 5 or not 0 <= self.loss_stable_seconds <= 5:
            raise ValueError("Detection timing must be between 0 and 5 seconds")
        if not 0 < self.max_hold_seconds <= 30:
            raise ValueError("Maximum hold time must be between 0 and 30 seconds")
        if self.stable_seconds + self.max_hold_seconds > 32:
            raise ValueError("Stable-detection plus hold time must not exceed 32 seconds")
        if not 0 < self.post_detection_turns <= 1:
            raise ValueError("Post-detection travel must be greater than 0 and at most 1 turn")

    @property
    def post_detection_steps(self) -> int:
        steps = max(1, round(abs(self.advance_steps) * self.post_detection_turns))
        return steps if self.advance_steps > 0 else -steps


class ExperimentController:
    """Coordinates detection timing and motor actions.

    All methods are called from the GUI thread. Callbacks perform the actual
    serial commands, image capture, and event logging.
    """

    def __init__(
        self,
        config: ExperimentConfig,
        move_relative: Callable[[int], None],
        hold_motor: Callable[[], None],
        stop_motor: Callable[[], None],
        return_home: Callable[[], None],
        capture_trap: Callable[[int], None],
        log_event: Callable[[str, str], None],
        request_confirmation: Callable[[], None],
    ) -> None:
        config.validate()
        self.config = config
        self._move_relative = move_relative
        self._hold_motor = hold_motor
        self._stop_motor = stop_motor
        self._return_home = return_home
        self._capture_trap = capture_trap
        self._log_event = log_event
        self._request_confirmation = request_confirmation
        self.state = ExperimentState.IDLE
        self.trap_count = 0
        self.advance_count = 0
        self._candidate_since: float | None = None
        self._hold_since: float | None = None
        self._lost_since: float | None = None
        self._rearm_wait_since: float | None = None
        self._rearm_clear_seen = False
        self._rearm_latest_present = True

    @property
    def is_active(self) -> bool:
        return self.state not in {
            ExperimentState.IDLE,
            ExperimentState.COMPLETE,
            ExperimentState.ABORTED,
        }

    def start(self) -> None:
        if self.is_active:
            raise RuntimeError("An experiment is already active")
        self.trap_count = 0
        self.advance_count = 0
        self._log_event("experiment_started", "")
        self._begin_advance()

    def _begin_advance(self) -> None:
        if self.advance_count >= self.config.max_advances:
            self._await_confirmation("advance limit reached")
            return
        self.state = ExperimentState.ADVANCING
        self._candidate_since = None
        self._lost_since = None
        self.advance_count += 1
        self._log_event("advance_started", f"advance={self.advance_count}")
        try:
            self._move_relative(self.config.advance_steps)
        except Exception as exc:
            self.abort(f"could not start move: {exc}")

    def on_detection(self, now: float, present: bool) -> None:
        if self.state == ExperimentState.ADVANCING:
            if present:
                self._begin_glare_clearance()
            return

        if self.state == ExperimentState.VERIFYING:
            if not present:
                self._log_event("candidate_rejected", "red mask disappeared")
                self._candidate_since = None
                self._begin_advance()
            elif self._candidate_since is not None and now - self._candidate_since >= self.config.stable_seconds:
                next_trap = self.trap_count + 1
                try:
                    self._capture_trap(next_trap)
                except Exception as exc:
                    self.abort(f"capture failed: {exc}")
                    return
                self.trap_count = next_trap
                self._hold_since = now
                self._lost_since = None
                self.state = ExperimentState.HOLDING
                self._log_event("trap_confirmed", f"trap={self.trap_count}")
            return

        if self.state == ExperimentState.HOLDING:
            if present:
                self._lost_since = None
            elif self._lost_since is None:
                self._lost_since = now
            elif now - self._lost_since >= self.config.loss_stable_seconds:
                self._finish_hold("particle_lost")

        if self.state == ExperimentState.REARMING:
            self._rearm_latest_present = present
            if not present and not self._rearm_clear_seen:
                # The slide can obscure the beam for less than the normal loss
                # debounce. Remember even one clear frame, but finish this
                # bounded move before issuing another command so acknowledgements
                # cannot be confused with the next move.
                self._rearm_clear_seen = True
                self._log_event("detector_reset_seen", "clear frame latched during rearm move")

        if self.state == ExperimentState.REARM_WAITING_CLEAR:
            if not present:
                self._log_event("detector_rearmed", "clear frame observed after rearm move")
                self._begin_advance()

    def _begin_glare_clearance(self, rearmed: bool = False) -> None:
        """Continue past a candidate before stopping for verification."""
        self.state = ExperimentState.CLEARING_GLARE
        self._candidate_since = None
        extra_steps = self.config.post_detection_steps
        detail = f"continuing {extra_steps} steps before verification"
        if rearmed:
            detail = f"new candidate after rearm reset; {detail}"
        self._log_event("candidate_detected", detail)
        try:
            self._move_relative(extra_steps)
        except Exception as exc:
            self.abort(f"could not continue past detected candidate: {exc}")

    def tick(self, now: float) -> None:
        if (
            self.state == ExperimentState.HOLDING
            and self._hold_since is not None
            and now - self._hold_since >= self.config.max_hold_seconds
        ):
            self._finish_hold("hold_timeout")
        if self.state == ExperimentState.REARM_WAITING_CLEAR:
            if self._rearm_wait_since is None:
                self._rearm_wait_since = now
            grace = max(1.0, 2.0 * self.config.loss_stable_seconds)
            if now - self._rearm_wait_since >= grace:
                self.abort("particle did not clear after rearm move")

    def _finish_hold(self, reason: str) -> None:
        self._log_event(reason, f"trap={self.trap_count}")
        self._hold_since = None
        self._lost_since = None
        if self.trap_count >= self.config.target_traps or self.advance_count >= self.config.max_advances:
            self._await_confirmation(reason)
        elif reason == "hold_timeout":
            # Move to expose a new slide area, but ignore red until the old
            # particle has actually cleared. This prevents duplicate captures.
            self.state = ExperimentState.REARMING
            self.advance_count += 1
            self._lost_since = None
            self._rearm_wait_since = None
            self._rearm_clear_seen = False
            self._rearm_latest_present = True
            self._log_event("rearm_advance_started", f"advance={self.advance_count}")
            try:
                self._move_relative(self.config.advance_steps)
            except Exception as exc:
                self.abort(f"could not start rearm move: {exc}")
        else:
            self._begin_advance()

    def _await_confirmation(self, reason: str) -> None:
        self.state = ExperimentState.WAITING_FOR_CONFIRMATION
        self._stop_motor()
        self._log_event("awaiting_rehome_confirmation", reason)
        self._request_confirmation()

    def on_motor_line(self, line: str, now: float | None = None) -> None:
        if line.startswith("ERR") and self.is_active:
            self.abort(f"motor error: {line}")
        elif line == "OK move complete" and self.state == ExperimentState.CLEARING_GLARE:
            self.state = ExperimentState.VERIFYING
            self._candidate_since = None
            self._log_event("glare_clearance_complete", "motor stopped; requesting hold")
            try:
                self._hold_motor()
            except Exception as exc:
                self.abort(f"could not hold motor: {exc}")
        elif line == "OK holding" and self.state == ExperimentState.VERIFYING:
            self._candidate_since = 0.0 if now is None else now
            self._log_event("candidate_stationary", "stability timer started")
        elif line == "OK move complete" and self.state == ExperimentState.ADVANCING:
            # No trap was found during this revolution; keep searching in
            # bounded moves so STOP and position accounting remain reliable.
            self._begin_advance()
        elif line == "OK move complete" and self.state == ExperimentState.REARMING:
            if self._rearm_clear_seen and self._rearm_latest_present:
                self._log_event(
                    "detector_rearmed",
                    "clear frame was followed by a new particle during rearm move",
                )
                self._begin_glare_clearance(rearmed=True)
            elif self._rearm_clear_seen:
                self._log_event("detector_rearmed", "rearm move completed clear")
                self._begin_advance()
            else:
                self.state = ExperimentState.REARM_WAITING_CLEAR
                self._rearm_wait_since = None
                self._lost_since = None
                self._log_event("rearm_move_complete", "waiting briefly for particle to clear")
        elif line in {"OK home reached", "OK already home"} and self.state == ExperimentState.HOMING:
            self.state = ExperimentState.COMPLETE
            self._log_event("experiment_complete", f"traps={self.trap_count}")

    def confirm_rehome(self) -> None:
        if self.state != ExperimentState.WAITING_FOR_CONFIRMATION:
            return
        self.state = ExperimentState.HOMING
        self._log_event("rehome_confirmed", "")
        self._return_home()

    def abort(self, reason: str = "user") -> None:
        if self.state in {ExperimentState.IDLE, ExperimentState.COMPLETE, ExperimentState.ABORTED}:
            return
        self._stop_motor()
        self.state = ExperimentState.ABORTED
        self._log_event("experiment_aborted", reason)
