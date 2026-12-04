"""Bridge (pont) to the G1-D motors: rt/lowstate in, rt/lowcmd out. Same code for the simulator and the robot.

Innocate's rules (docs: conseil-integration.md, rules-integration.md), applied here:
  * read before write: nothing is published before `arm()`, which copies the MEASURED position of all 35
    slots into the command (and refuses implausible measurements); then only the slots of
    config/robot.yaml change
  * small steps: each published position moves towards its target at <= max_speed (rad/s)
  * one thread that only publishes, at a fixed rate (250 Hz), never waiting for the application; an
    exception inside it is recorded and publishing goes on (the robot releases its motors after ~0.3 s
    without commands)
  * targets clipped to the limits of config/robot.yaml; gains = Innocate's, never changed
  * rt/lowstate silent for more than lowstate_stale_s: the bridge holds its last command
  * measured position further than max_tracking_error from the command (arm blocked, pushed): `fault` is
    set, the command of the arm joints jumps to their MEASURED position (stops pushing) and is frozen there.
    The watchdog is then off, so that the application's way back (move_to(..., even_after_fault=True)) can
    move; the application must stop its task
  * dry-run (send=False, the default): everything is computed, nothing is written
  * stopping: `move_to(start_pose)` then `stop()`; once stopped, the robot releases the motors
"""

from __future__ import annotations

import math
import threading
import time
from typing import Any

from unitree_sdk2py.core.channel import ChannelPublisher, ChannelSubscriber
from unitree_sdk2py.idl.default import unitree_hg_msg_dds__LowCmd_
from unitree_sdk2py.idl.unitree_hg.msg.dds_ import LowCmd_, LowState_
from unitree_sdk2py.utils.crc import CRC

from .config import default_gains, motors


class LowStateReader:
    """Keeps the latest rt/lowstate. Read-only: cannot move the robot."""

    def __init__(self, robot_cfg: dict[str, Any]):
        """Subscribe to rt/lowstate (DDS must be initialised).

        Args:
            robot_cfg: config/robot.yaml.
        """
        self._lock = threading.Lock()
        self._msg: LowState_ | None = None
        self._stamp = 0.0
        self.count = 0
        self._sub = ChannelSubscriber(robot_cfg["dds"]["lowstate_topic"], LowState_)
        self._sub.Init(self._on_state, 10)

    def _on_state(self, msg: LowState_) -> None:
        with self._lock:
            self._msg, self._stamp = msg, time.monotonic()
            self.count += 1

    def latest(self) -> tuple[LowState_ | None, float]:
        """(message, age in s); (None, inf) before the first message."""
        with self._lock:
            if self._msg is None:
                return None, float("inf")
            return self._msg, time.monotonic() - self._stamp

    def wait(self, timeout: float = 3.0) -> LowState_:
        """Wait for the first rt/lowstate.

        Args:
            timeout: Seconds.

        Returns:
            The latest message.

        Raises:
            TimeoutError: Nothing received.
        """
        end = time.monotonic() + timeout
        while True:
            msg, _ = self.latest()
            if msg is not None:
                return msg
            if time.monotonic() > end:
                raise TimeoutError("rt/lowstate silent: check the network interface and the DDS domain")
            time.sleep(0.01)


class LowCmdBridge:
    """Publishes rt/lowcmd at a fixed rate from targets set by the application (see the module docstring)."""

    def __init__(self, robot_cfg: dict[str, Any], *, send: bool = False, reader: LowStateReader | None = None):
        """Create the bridge (DDS must be initialised). Nothing is published before `arm()`.

        Args:
            robot_cfg: config/robot.yaml.
            send: Publish for real. False (default): dry-run, no rt/lowcmd writer is even created.
            reader: rt/lowstate reader to share (one per process), created if None.
        """
        dds = robot_cfg["dds"]
        self.cfg = robot_cfg
        self.send = send
        self.motors = motors(robot_cfg)
        self.n_motors = int(dds["num_motors"])
        self.period = 1.0 / float(dds["bridge_rate_hz"])
        self.stale_s = float(dds["lowstate_stale_s"])
        self.max_tracking_error = float(dds["max_tracking_error"])
        self.reader = reader or LowStateReader(robot_cfg)
        self.fault: str | None = None   # set by the tracking watchdog
        self.error: str | None = None   # last exception inside the publishing thread
        self.stale = False
        self.worst_period_s = 0.0
        self.published_count = 0
        self._lock = threading.Lock()
        self._targets: dict[int, float] = {}
        self._published: dict[int, float] = {}
        self._start_pose: dict[int, float] = {}
        self._armed = False
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None
        self._pub: ChannelPublisher | None = None  # dry-run: no rt/lowcmd writer declared on the network
        if send:
            self._pub = ChannelPublisher(dds["lowcmd_topic"], LowCmd_)
            self._pub.Init()
        self._msg = unitree_hg_msg_dds__LowCmd_()
        self._crc = CRC()

    # ------------------------------------------------------------------ setup
    def arm(self, timeout: float = 3.0) -> dict[int, float]:
        """Wait for rt/lowstate, check it, fill all slots with the measured pose. Returns the start pose."""
        state = self.reader.wait(timeout)
        margin = float(self.cfg["dds"]["arm_limit_margin"])
        q = {s: float(state.motor_state[s].q) for s in self.motors}
        bad = {s: v for s, v in q.items()
               if not math.isfinite(v) or not self.motors[s].lower - margin <= v <= self.motors[s].upper + margin}
        if bad or all(v == 0.0 for v in q.values()):
            raise RuntimeError(f"implausible rt/lowstate, nothing published: {bad or 'all driven joints at 0'}")
        self._msg.mode_pr = 0
        self._msg.mode_machine = state.mode_machine
        for i in range(self.n_motors):
            m = self._msg.motor_cmd[i]
            m.mode = 1
            m.kp, m.kd = default_gains(self.cfg, i)
            m.q, m.dq, m.tau = float(state.motor_state[i].q), 0.0, 0.0
        with self._lock:
            self._published = {s: float(self._msg.motor_cmd[s].q) for s in self.motors}
            self._targets = dict(self._published)
            self._start_pose = dict(self._published)
        self._armed = True
        return dict(self._start_pose)

    def start(self) -> None:
        """Start the publishing thread.

        Raises:
            RuntimeError: arm() was not called.
        """
        if not self._armed:
            raise RuntimeError("arm() first: the command must start from the measured pose")
        self._stop.clear()
        self._thread = threading.Thread(target=self._loop, name="lowcmd-bridge", daemon=True)
        self._thread.start()

    # ------------------------------------------------------------------ targets (called by the application)
    def set_targets(self, targets: dict[int, float]) -> None:
        """Targets of driven slots (KeyError for any other slot), clipped to their limits."""
        clipped = {s: self.motors[s].clip(float(q)) for s, q in targets.items()}
        with self._lock:
            self._targets.update(clipped)

    def published(self) -> dict[int, float]:
        """Last published position of each driven slot."""
        with self._lock:
            return dict(self._published)

    @property
    def start_pose(self) -> dict[int, float]:
        """Measured position of each driven slot when armed."""
        return dict(self._start_pose)

    def is_running(self) -> bool:
        """True while the publishing thread runs."""
        return self._thread is not None and self._thread.is_alive()

    def move_to(self, targets: dict[int, float], timeout: float, *, tol: float = 1e-3,
                even_after_fault: bool = False) -> bool:
        """Set targets and wait until the published command reaches them.

        Args:
            targets: Slot -> position (clipped to its limits).
            timeout: Seconds.
            tol: Tolerance on the published command (rad).
            even_after_fault: Keep moving after a fault (exit sequence).

        Returns:
            True when reached; False on timeout, stopped thread, or a fault unless even_after_fault.
        """
        self.set_targets(targets)
        goal = {s: self.motors[s].clip(q) for s, q in targets.items()}
        end = time.monotonic() + timeout
        while time.monotonic() < end and self.is_running() and (even_after_fault or self.fault is None):
            pub = self.published()
            if all(abs(pub[s] - q) < tol for s, q in goal.items()):
                return True
            time.sleep(0.01)
        return False

    # ------------------------------------------------------------------ publishing thread
    def _loop(self) -> None:
        next_t = last = time.monotonic()
        while not self._stop.is_set():
            try:
                self._step()
            except Exception as e:  # keep publishing: silence would release the motors
                if self.error is None:
                    print(f"[bridge] ERROR in the publishing thread (still publishing): {e!r}", flush=True)
                self.error = repr(e)
            now = time.monotonic()
            self.worst_period_s = max(self.worst_period_s, now - last)
            last = now
            next_t = max(next_t + self.period, time.monotonic())  # late: no burst of catch-up cycles
            time.sleep(max(0.0, next_t - time.monotonic()))

    def _step(self) -> None:
        state, age = self.reader.latest()
        with self._lock:
            if (age > self.stale_s) != self.stale:
                self.stale = not self.stale
                event = "silent: holding the last command" if self.stale else "back"
                print(f"[bridge] rt/lowstate {event}", flush=True)
            if not self.stale and self.fault is None:
                self._watch_tracking(state)
            targets = self._published if self.stale else self._targets
            for slot, target in targets.items():
                step = self.motors[slot].max_speed * self.period
                q = self._published[slot] + min(max(target - self._published[slot], -step), step)
                self._published[slot] = q
                self._msg.motor_cmd[slot].q = q
        self._msg.crc = self._crc.Crc(self._msg)
        if self._pub is not None:
            self._pub.Write(self._msg)
        self.published_count += 1

    def _watch_tracking(self, state: LowState_) -> None:
        """Fault if a joint does not follow its command (called with the lock held)."""
        if not self.send:  # dry-run: the robot does not receive our commands
            return
        arm = {s: float(state.motor_state[s].q) for s, m in self.motors.items() if not m.gripper}  # a gripper
        for slot, q in arm.items():                                   # stopped by the object is normal
            err = abs(q - self._published[slot])
            if err > self.max_tracking_error:
                self._published.update(arm)  # stop pushing: command = measured position
                self._targets = dict(self._published)
                self.fault = f"slot {slot} ({self.motors[slot].joint}) {err:.2f} rad from its command"
                print(f"[bridge] FAULT: {self.fault}: command set to the measured pose and frozen", flush=True)
                return

    # ------------------------------------------------------------------ exit
    def stop(self) -> None:
        """Stop publishing. The robot then releases its motors (~0.3 s): call move_to(start_pose) before."""
        self._stop.set()
        if self._thread is not None:
            self._thread.join(timeout=1.0)
