"""Supervised motion through joint waypoints, shared by the scripts that move the robot.

`go_to` sends one waypoint through the bridge (rate limited) and waits for the measured joints while `Monitor`
watches the robot, the bridge and the camera. `go_back` is the exit sequence: back through the waypoints already
reached, in reverse order; Ctrl-C does not stop it, the second Ctrl-C of the run does.
"""

from __future__ import annotations

import time

from .bridge import LowCmdBridge
from .camera import RgbdCamera, RgbdFrame


class Abort(Exception):
    """Stop the motion and go back to the start pose."""


def raise_keyboard_interrupt(*_) -> None:
    """SIGTERM handler: behave like Ctrl-C."""
    raise KeyboardInterrupt


class Monitor:
    """Watches the robot, the bridge and the camera while the arm moves.

    `check()` raises Abort, and prints the command of the arm twice a second: in dry-run, it is what would be sent.
    """

    def __init__(self, bridge: LowCmdBridge, camera: RgbdCamera | None, camera_timeout_s: float, slots: list[int]):
        """Create the monitor.

        Args:
            bridge: Running bridge.
            camera: Started camera, or None when the motion does not use it.
            camera_timeout_s: No image for that long -> Abort.
            slots: Slots printed.
        """
        self.bridge, self.camera, self.camera_timeout_s, self.slots = bridge, camera, camera_timeout_s, slots
        self.frame: RgbdFrame | None = None
        self._last_frame_t = self._last_print_t = time.monotonic()

    def check(self) -> None:
        """Print the command, then raise Abort on a fault, a silent robot, a stopped bridge or a lost camera."""
        if time.monotonic() - self._last_print_t >= 0.5:
            self._last_print_t = time.monotonic()
            command, state = self.bridge.published(), self.bridge.reader.latest()[0]
            print("[motion] command  " + " ".join(f"{s}:{command[s]:+.3f}" for s in self.slots)
                  + "\n[motion] measured " + " ".join(f"{s}:{state.motor_state[s].q:+.3f}" for s in self.slots),
                  flush=True)
        if self.bridge.fault:
            raise Abort(f"bridge fault: {self.bridge.fault}")
        if self.bridge.stale:
            raise Abort("robot not responding (rt/lowstate silent)")
        if not self.bridge.is_running():
            raise Abort("bridge publishing thread stopped")
        if self.camera is None:
            return
        try:
            self.frame, self._last_frame_t = self.camera.read(timeout=0.02), time.monotonic()
        except (TimeoutError, RuntimeError):
            if time.monotonic() - self._last_frame_t > self.camera_timeout_s:
                raise Abort("camera lost") from None


def travel_time(bridge: LowCmdBridge, target: dict[int, float]) -> float:
    """Time for the rate-limited command to reach `target`, plus 2 s for the joints to follow."""
    published = bridge.published()
    return 2.0 + max(abs(q - published[s]) / bridge.motors[s].max_speed for s, q in target.items())


def go_to(bridge: LowCmdBridge, target: dict[int, float], monitor: Monitor, tolerance: float) -> None:
    """Command `target` (rate limited), wait for the command, then for the measured joints.

    Grippers are not waited for: stopped by the object, they never reach a closing target.

    Args:
        bridge: Running bridge.
        target: Slot -> position.
        monitor: Checked every 20 ms (raises Abort).
        tolerance: Measured vs commanded, arm joints (rad).

    Raises:
        Abort: Monitor abort, or target not reached within `travel_time`.
    """
    end = time.monotonic() + travel_time(bridge, target)
    bridge.set_targets(target)
    while True:
        monitor.check()
        published = bridge.published()
        done = all(abs(published[s] - q) < 1e-3 for s, q in target.items())
        if done and bridge.send:
            state, _ = bridge.reader.latest()
            done = all(abs(state.motor_state[s].q - q) < tolerance for s, q in target.items()
                       if not bridge.motors[s].gripper)
        if done:
            return
        if time.monotonic() > end:
            raise Abort(f"target not reached in time: {target}")
        time.sleep(0.02)


def go_back(bridge: LowCmdBridge, targets: list[dict[int, float]], interrupts: int) -> None:
    """Way back through `targets`. Ctrl-C does not stop it: only the second Ctrl-C of the run does."""
    i = 0
    while i < len(targets):
        try:
            if not bridge.move_to(targets[i], timeout=travel_time(bridge, targets[i]), even_after_fault=True):
                print("[motion] way back not completed: stopping anyway", flush=True)
                return
            i += 1
        except KeyboardInterrupt:
            interrupts += 1
            if interrupts >= 2:
                print("[motion] second interrupt: stopping now (the robot releases the motors)", flush=True)
                return
            print("[motion] going back to the start pose: Ctrl-C again to stop publishing now", flush=True)


