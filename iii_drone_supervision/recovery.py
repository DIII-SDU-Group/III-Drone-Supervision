"""Automatic recovery of supervised entities that go down on their own.

An entity the operator wants active (a successful ``iii system start``) can go
down without anyone stopping it: its process exits (launch respawns it), or a
managed-node wrapper sees its process exit or its monitor topic go silent and
deactivates itself (2026-12-08: the cable camera stalled, the wrapper
deactivated, nothing brought it back and the health said ready for 18 min).

The system manager reports every such fault to a ``RecoveryTracker``. The
tracker schedules recovery attempts with the entity's ``RestartPolicy`` (a
delay doubling from 2 s to 30 s, at most 5 attempts in a row; a recovery that
holds ``stable_after_sec`` ends the episode) and the system daemon runs each
due attempt as a lifecycle operation of its own when no operator command runs
(``recover``). An entity is ``ok``, ``pending`` (an attempt is scheduled),
``recovering`` (an attempt runs) or ``failed`` (the attempts are used up; the
operator brings it back with ``iii system restart --select-nodes <entity>``).
Operator starts, stops and restarts reset it.

docs/supervision-and-process-management.md section 10 has the whole picture.
"""

from __future__ import annotations

from dataclasses import dataclass
import os
from threading import Lock
import time
from typing import Callable


# The managed-node wrappers' process health reports (diagnostic_msgs/DiagnosticStatus,
# transient local): why a wrapper deactivated itself, and OK once its process runs.
PROCESS_HEALTH_TOPIC = "/supervision/process_health"

# How specific a fault's reason is; the most specific one seen is reported.
FAULT_DRIFT = 1  # the node is not ACTIVE (a transition event or a get_state answer)
FAULT_PROCESS = 2  # the entity's process exited or was respawned
FAULT_HEALTH = 3  # the wrapper's own reason (exit code, signal, silent topic)

STATE_OK = "ok"
STATE_PENDING = "pending"
STATE_RECOVERING = "recovering"
STATE_FAILED = "failed"
DOWN_STATES = (STATE_PENDING, STATE_RECOVERING, STATE_FAILED)


def process_health_qos():
    """Reliable, transient local, depth 1: the daemon reads why a wrapper went
    down even when it subscribes later (one sample per wrapper)."""
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy

    return QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.TRANSIENT_LOCAL,
    )


@dataclass(frozen=True)
class RestartPolicy:
    """How an entity that went down on its own is brought back."""

    initial_delay_sec: float = 2.0
    max_delay_sec: float = 30.0
    # Attempts in a row before giving up (``failed``).
    max_attempts: int = 5
    # A recovery that holds this long ends the episode: the next fault starts
    # again at attempt 1 and the initial delay.
    stable_after_sec: float = 60.0

    def delay(self, attempt: int) -> float:
        """The delay before attempt ``attempt`` (1-based): doubling, bounded."""
        delay = self.initial_delay_sec * (2 ** max(0, int(attempt) - 1))
        return float(min(delay, max(self.initial_delay_sec, self.max_delay_sec)))


DEFAULT_RESTART_POLICY = RestartPolicy()


@dataclass
class _Episode:
    entity_id: str
    policy: RestartPolicy
    state: str
    reason: str
    specificity: int
    attempts: int
    down_since: float
    due_at: float | None = None
    recovered_at: float | None = None
    last_result: str | None = None


class RecoveryTracker:
    """Faults, scheduled attempts and their outcomes, per entity (thread safe)."""

    def __init__(self, clock: Callable[[], float] = time.monotonic):
        self._clock = clock
        self._lock = Lock()
        self._episodes: dict[str, _Episode] = {}

    # -- faults ----------------------------------------------------------------

    def fault(
        self,
        entity_id: str,
        reason: str,
        *,
        specificity: int,
        policy: RestartPolicy = DEFAULT_RESTART_POLICY,
        due_now: bool = False,
    ) -> dict | None:
        """An entity wanted active went down: schedule an attempt.

        Returns the timeline event this fault causes (``recovery_scheduled``
        or ``recovery_failed`` with its fields), or None when the entity is
        already down (only a more specific reason is taken over; ``due_now``
        makes a scheduled attempt due at once: its process was respawned).
        """
        now = self._clock()
        with self._lock:
            episode = self._episodes.get(entity_id)
            if episode is not None and episode.state in DOWN_STATES:
                # A respawn (due_now) is the way back, not a cause: the exit
                # or the wrapper's reason it follows stays the reason.
                if specificity >= episode.specificity and reason and not due_now:
                    episode.reason = reason
                    episode.specificity = specificity
                if due_now and episode.state == STATE_PENDING:
                    episode.due_at = min(episode.due_at or now, now)
                return None
            attempts = 0
            if episode is not None and not self._stable(episode, now):
                # It came back less than stable_after_sec ago: the same episode.
                attempts = episode.attempts
            episode = _Episode(
                entity_id=entity_id,
                policy=policy,
                state=STATE_PENDING,
                reason=reason,
                specificity=specificity,
                attempts=attempts,
                down_since=now,
            )
            self._episodes[entity_id] = episode
            if attempts >= policy.max_attempts:
                episode.state = STATE_FAILED
                episode.last_result = "went down again right after its last recovery"
                return self._failed_event(episode)
            delay = 0.0 if due_now else policy.delay(attempts + 1)
            episode.due_at = now + delay
            return {
                "event": "recovery_scheduled",
                "node": entity_id,
                "reason": reason,
                "attempt": attempts + 1,
                "max_attempts": policy.max_attempts,
                "delay_s": round(delay, 1),
            }

    def make_due(self, entity_id: str) -> None:
        """Its process was respawned: the scheduled attempt may run now."""
        with self._lock:
            episode = self._episodes.get(entity_id)
            if episode is not None and episode.state == STATE_PENDING:
                episode.due_at = min(episode.due_at or self._clock(), self._clock())

    # -- attempts --------------------------------------------------------------

    def due(self) -> list[str]:
        """Entities whose next attempt is due, the longest due first."""
        now = self._clock()
        with self._lock:
            due = [
                episode for episode in self._episodes.values()
                if episode.state == STATE_PENDING and episode.due_at is not None and episode.due_at <= now
            ]
        return [episode.entity_id for episode in sorted(due, key=lambda episode: episode.due_at or 0.0)]

    def begin_attempt(self, entity_id: str) -> dict | None:
        """A due attempt starts: ``recovery_attempt`` fields, or None when none is pending."""
        with self._lock:
            episode = self._episodes.get(entity_id)
            if episode is None or episode.state != STATE_PENDING:
                return None
            episode.state = STATE_RECOVERING
            episode.attempts += 1
            episode.due_at = None
            return {
                "event": "recovery_attempt",
                "node": entity_id,
                "reason": episode.reason,
                "attempt": episode.attempts,
                "max_attempts": episode.policy.max_attempts,
            }

    def attempt_succeeded(self, entity_id: str) -> dict | None:
        """The attempt brought it back: ``node_recovered`` fields."""
        now = self._clock()
        with self._lock:
            episode = self._episodes.get(entity_id)
            if episode is None or episode.state != STATE_RECOVERING:
                return None
            episode.state = STATE_OK
            episode.recovered_at = now
            episode.last_result = f"recovered by attempt {episode.attempts}"
            return {
                "event": "node_recovered",
                "node": entity_id,
                "reason": episode.reason,
                "attempt": episode.attempts,
                "down_s": round(now - episode.down_since, 1),
            }

    def attempt_failed(self, entity_id: str, error: str) -> dict | None:
        """The attempt did not bring it back: the next one, or ``failed``."""
        now = self._clock()
        with self._lock:
            episode = self._episodes.get(entity_id)
            if episode is None or episode.state != STATE_RECOVERING:
                return None
            episode.last_result = f"attempt {episode.attempts} failed: {error}"
            if episode.attempts >= episode.policy.max_attempts:
                episode.state = STATE_FAILED
                return self._failed_event(episode)
            delay = episode.policy.delay(episode.attempts + 1)
            episode.state = STATE_PENDING
            episode.due_at = now + delay
            return {
                "event": "recovery_scheduled",
                "node": entity_id,
                "reason": episode.reason,
                "attempt": episode.attempts + 1,
                "max_attempts": episode.policy.max_attempts,
                "delay_s": round(delay, 1),
                "previous_error": error,
            }

    def reset(self, entity_ids=None) -> None:
        """The operator acted on these entities (all when None): no recovery state is left."""
        with self._lock:
            if entity_ids is None:
                self._episodes.clear()
                return
            for entity_id in entity_ids:
                self._episodes.pop(entity_id, None)

    # -- reading ---------------------------------------------------------------

    def state(self, entity_id: str) -> str:
        with self._lock:
            episode = self._episodes.get(entity_id)
            return STATE_OK if episode is None else episode.state

    def down(self) -> dict[str, dict]:
        """The entities that are down (pending, recovering, failed), as in ``snapshot``."""
        return {key: entry for key, entry in self.snapshot().items() if entry["state"] in DOWN_STATES}

    def respawn_delay(self, entity_id: str, policy: RestartPolicy = DEFAULT_RESTART_POLICY) -> float:
        """The delay launch should wait before the next respawn of this entity's process."""
        now = self._clock()
        with self._lock:
            episode = self._episodes.get(entity_id)
            if episode is None or (episode.state == STATE_OK and self._stable(episode, now)):
                return policy.delay(1)
            if episode.state == STATE_FAILED:
                return policy.max_delay_sec
            return policy.delay(episode.attempts + 1)

    def snapshot(self) -> dict[str, dict]:
        """``{entity: {state, reason, detail, attempt, max_attempts, ...}}``.

        Recovered entities stay listed (``ok``) until their recovery held
        ``stable_after_sec``; then they are forgotten.
        """
        now = self._clock()
        with self._lock:
            for key in [key for key, episode in self._episodes.items()
                        if episode.state == STATE_OK and self._stable(episode, now)]:
                del self._episodes[key]
            episodes = list(self._episodes.values())
        result = {}
        for episode in episodes:
            entry = {
                "state": episode.state,
                "reason": episode.reason,
                "attempt": episode.attempts,
                "max_attempts": episode.policy.max_attempts,
                "down_s": round(now - episode.down_since, 1),
                "last_result": episode.last_result,
                "detail": self._detail(episode, now),
            }
            if episode.state == STATE_PENDING and episode.due_at is not None:
                entry["next_attempt"] = episode.attempts + 1
                entry["next_attempt_in_s"] = round(max(0.0, episode.due_at - now), 1)
            if episode.state == STATE_OK and episode.recovered_at is not None:
                entry["recovered_s_ago"] = round(now - episode.recovered_at, 1)
            result[episode.entity_id] = entry
        return result

    # -- helpers ---------------------------------------------------------------

    @staticmethod
    def _stable(episode: _Episode, now: float) -> bool:
        return (
            episode.state == STATE_OK
            and episode.recovered_at is not None
            and now - episode.recovered_at >= episode.policy.stable_after_sec
        )

    @staticmethod
    def _detail(episode: _Episode, now: float) -> str:
        maximum = episode.policy.max_attempts
        if episode.state == STATE_PENDING:
            wait = max(0.0, (episode.due_at or now) - now)
            return (f"{episode.reason}; automatic recovery attempt {episode.attempts + 1} of {maximum} "
                    f"in {wait:.0f} s")
        if episode.state == STATE_RECOVERING:
            return f"{episode.reason}; automatic recovery attempt {episode.attempts} of {maximum} running"
        if episode.state == STATE_FAILED:
            return (f"{episode.reason}; automatic recovery gave up after {episode.attempts} of {maximum} attempts "
                    f"({episode.last_result}); restart it with "
                    f"`iii system restart --select-nodes {episode.entity_id}`")
        return f"recovered {now - (episode.recovered_at or now):.0f} s ago ({episode.reason})"

    @staticmethod
    def _failed_event(episode: _Episode) -> dict:
        return {
            "event": "recovery_failed",
            "node": episode.entity_id,
            "reason": episode.reason,
            "attempts": episode.attempts,
            "max_attempts": episode.policy.max_attempts,
            "last_result": episode.last_result,
        }


# -- the daemon's journal --------------------------------------------------------

_JOURNAL_PRIORITY = {"error": "<3>", "warn": "<4>", "info": "<6>"}


def daemon_log(level: str, message: str) -> None:
    """One line in the daemon's log; under systemd's journal with its priority.

    systemd reads a ``<N>`` prefix on a line written to the journal as its
    priority (``SyslogLevelPrefix``), so ``journalctl -p warning`` shows the
    recovery warnings and errors. A daemon writing its own log file gets the
    plain line.
    """
    under_journal = os.environ.get("III_SYSTEM_DAEMON_LOG") == "-" and bool(os.environ.get("JOURNAL_STREAM"))
    prefix = _JOURNAL_PRIORITY.get(level, "") if under_journal else ""
    print(f"{prefix}[system_manager] {level.upper()}: {message}", flush=True)
