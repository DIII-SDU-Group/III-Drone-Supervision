"""The cable hold: whether the aircraft may be hanging on the power line.

A perched aircraft hangs disarmed under the cable, held only by the magnetic
gripper. PX4 reports it disarmed and landed, so the usual "disarmed and not in
air" checks pass. Restarting or rebooting onboard software then (system stop,
restart or shutdown, a service restart, the system daemon or Runtime API
service, a PX4 reboot, a deployment or a provisioning) is refused while any
evidence says the aircraft may be on the cable:

- the gripper board reports CLOSED (latched) in a frame at most
  ``GRIPPER_STATUS_MAX_AGE_S`` old (the board reports at 1 Hz: one late frame);
- Core's combined drone awareness reports the aircraft on the cable (fresh);
- a cable mission mode (``CABLE_MISSION_MODES``) is active or runs its tree.

The hold is never overridable: no ``--force`` gets past it. Evidence that is
missing or stale adds nothing, so a profile without a gripper (opti_track) or
a stopped system is not held; the callers decide what an unreadable hold
means for them.

This is the one rule. The system daemon evaluates it on its ROS inputs, the
Runtime API on its own caches, and the CLI reads their verdict
(``describe``: the daemon's ``cable_hold`` status, the Runtime API's
``GET /cli/cable-hold``).

API:

- ``CableHoldInputs(gripper_status, gripper_status_age_s, on_cable,
  active_mission_mode)``;
- ``gripper_closed(inputs)`` / ``gripper_known_open(inputs)``: the board
  reports CLOSED / OPEN in a fresh frame;
- ``cable_hold_reason(inputs) -> str | None``;
- ``active_mission_mode(modes)``: the mode key the hold looks at among
  ``MissionModeRegistryEntry``-like modes (objects or mappings);
- ``describe(inputs) -> dict``: the hold as reported to clients.
"""

from __future__ import annotations

from dataclasses import dataclass
import math
from typing import Any, Iterable, Mapping

GRIPPER_STATUS_OPEN = 0
GRIPPER_STATUS_CLOSED = 1
GRIPPER_STATUS_MAX_AGE_S = 2.5          # board at 1 Hz: one late frame
CABLE_MISSION_MODES = frozenset({"reach_cable", "cable_charging", "leave_cable"})
CABLE_HOLD_CODE = "III_CABLE_HOLD"

NEVER_OVERRIDDEN = (
    "the aircraft may be hanging on the cable; nothing that restarts or reboots onboard software "
    "runs now, and --force does not override this"
)
RESOLVE = (
    "leave the cable first (the mission's leave_cable, or fly off and open the gripper in flight); "
    "the hold clears once the gripper reports OPEN, Core no longer reports the aircraft on the cable "
    "and no cable mission mode runs"
)


@dataclass(frozen=True)
class CableHoldInputs:
    gripper_status: int | None = None          # board GripperStatus value
    gripper_status_age_s: float | None = None
    on_cable: bool | None = None               # Core awareness drone_location == ON_CABLE (fresh)
    active_mission_mode: str | None = None     # mode_key of the active / tree-running mission mode

    def as_dict(self) -> dict[str, Any]:
        age = self.gripper_status_age_s
        return {
            "gripper_status": self.gripper_status,
            "gripper_status_label": gripper_status_label(self),
            "gripper_status_age_s": None if age is None or not math.isfinite(age) else round(float(age), 2),
            "on_cable": self.on_cable,
            "active_mission_mode": self.active_mission_mode or None,
        }


def _fresh(inputs: CableHoldInputs) -> bool:
    age = inputs.gripper_status_age_s
    if inputs.gripper_status is None or age is None:
        return False
    try:
        age = float(age)
    except (TypeError, ValueError):
        return False
    # A negative age is "no frame" (-1 in the messages); NaN is never fresh.
    return math.isfinite(age) and 0.0 <= age <= GRIPPER_STATUS_MAX_AGE_S


def gripper_closed(inputs: CableHoldInputs) -> bool:
    """The board reports CLOSED (latched) in a fresh frame."""
    return _fresh(inputs) and int(inputs.gripper_status) == GRIPPER_STATUS_CLOSED  # type: ignore[arg-type]


def gripper_known_open(inputs: CableHoldInputs) -> bool:
    """The board reports OPEN in a fresh frame."""
    return _fresh(inputs) and int(inputs.gripper_status) == GRIPPER_STATUS_OPEN  # type: ignore[arg-type]


def gripper_status_label(inputs: CableHoldInputs) -> str:
    """``open`` / ``closed`` while fresh, else ``unknown``."""
    if gripper_closed(inputs):
        return "closed"
    if gripper_known_open(inputs):
        return "open"
    return "unknown"


def cable_hold_reason(inputs: CableHoldInputs) -> str | None:
    """Why the aircraft may be hanging on the cable now, or None."""
    reasons: list[str] = []
    if gripper_closed(inputs):
        reasons.append("the gripper reports CLOSED (latched)")
    if inputs.on_cable is True:
        reasons.append("Core reports the aircraft on the cable")
    mode = (inputs.active_mission_mode or "").strip()
    if mode in CABLE_MISSION_MODES:
        reasons.append(f"the cable mission mode {mode} is active")
    if not reasons:
        return None
    return "Cable hold: " + "; ".join(reasons) + ": " + NEVER_OVERRIDDEN


def _field(mode: Any, name: str) -> Any:
    if isinstance(mode, Mapping):
        return mode.get(name)
    return getattr(mode, name, None)


def active_mission_mode(modes: Iterable[Any] | None) -> str | None:
    """The key of the mission mode that is active or runs its tree.

    A cable mode wins when several are (a parent mode and the cable mode it
    runs), so the hold never misses one.
    """
    running: list[str] = []
    for mode in modes or ():
        key = str(_field(mode, "mode_key") or "").strip()
        if key and (_field(mode, "active") is True or _field(mode, "tree_running") is True):
            running.append(key)
    for key in running:
        if key in CABLE_MISSION_MODES:
            return key
    return running[0] if running else None


def describe(inputs: CableHoldInputs) -> dict[str, Any]:
    """The hold as the daemon and the Runtime API report it.

    ``{"code", "held", "reason", "resolve", "gripper_known_open",
    "gripper_closed", "max_gripper_status_age_s", "inputs": {...}}``.
    """
    reason = cable_hold_reason(inputs)
    return {
        "code": CABLE_HOLD_CODE,
        "held": reason is not None,
        "reason": reason,
        "resolve": RESOLVE if reason is not None else None,
        "gripper_known_open": gripper_known_open(inputs),
        "gripper_closed": gripper_closed(inputs),
        "max_gripper_status_age_s": GRIPPER_STATUS_MAX_AGE_S,
        "inputs": inputs.as_dict(),
    }
