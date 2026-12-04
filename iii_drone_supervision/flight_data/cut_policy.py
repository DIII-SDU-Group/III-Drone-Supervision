"""When a flight ends (a cut) and which timeline events happen (docs/flight-data.md).

A cut happens when the aircraft is disarmed and nothing holds the flight
open: an active mission, or an active custom operation with the gripper
closed (perched on the line). A disarm during a hold is held (``cut_held``
once) and cuts when the hold ends while still disarmed; arming again before
that cancels the pending cut.

Rules for missing data: an unknown input (``None``) keeps its last known
value and fires no event; a disconnected PX4 link makes ``armed`` and
``in_air`` unknown. A cut needs either an observed armed -> disarmed change
(the last known value armed, the current one disarmed, link connected) or a
hold ending while known disarmed. Booting armed opens the flight and cuts at
the first disarm without a hold; booting disarmed never cuts by itself.

The first known value of an input that is "active" (armed, in air, mission
or custom operation active, gripper closed) fires its event with
``initial: true``, so a flight opened mid-air or mid-mission still counts its
takeoff and mission. A first inactive value fires nothing.

API:

- ``CutInputs(armed, in_air, mission_active, mission_id, custom_operation_active,
  gripper_closed, link_connected, custom_operation_id="")``.
- ``Decision(kind, name, fields)``: ``kind`` is ``event`` (a timeline event
  ``name`` with ``fields``), ``hold`` (``name`` ``cut_held``, ``fields``
  ``{"reason": "mission" | "gripper_on_cable"}``, also a timeline event) or
  ``cut`` (``name`` ``cut``; close the flight, open the next).
- ``CutPolicy().update(inputs, now) -> list[Decision]``: events first, then
  ``hold`` or ``cut``. ``.pending_cut``, ``.hold_reason``, ``.state()``.

Events: ``armed``, ``disarmed``, ``takeoff``, ``landed``, ``mission_started`` /
``mission_ended`` (``mission_id``), ``custom_operation_started`` /
``custom_operation_ended`` (``operation_id`` when known), ``gripper_closed``,
``gripper_opened``.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from datetime import datetime
from typing import Any


HOLD_MISSION = "mission"
HOLD_GRIPPER_ON_CABLE = "gripper_on_cable"


@dataclass(frozen=True)
class CutInputs:
    armed: bool | None
    in_air: bool | None
    mission_active: bool | None
    mission_id: str
    custom_operation_active: bool | None
    gripper_closed: bool | None
    link_connected: bool
    custom_operation_id: str = ""


@dataclass(frozen=True)
class Decision:
    kind: str  # "event" | "hold" | "cut"
    name: str
    fields: dict[str, Any] = field(default_factory=dict)


@dataclass
class _Known:
    armed: bool | None = None
    in_air: bool | None = None
    mission_active: bool | None = None
    mission_id: str = ""
    custom_operation_active: bool | None = None
    custom_operation_id: str = ""
    gripper_closed: bool | None = None


class CutPolicy:
    """Pure: feed it the inputs as they change (or periodically)."""

    def __init__(self) -> None:
        self._known = _Known()
        self._pending_cut = False
        self._hold_announced = False
        self._hold_reason: str | None = None

    @property
    def pending_cut(self) -> bool:
        """A disarm is held and cuts when the hold ends."""
        return self._pending_cut

    @property
    def hold_reason(self) -> str | None:
        return self._hold_reason if self._pending_cut else None

    def state(self) -> dict[str, Any]:
        known = self._known
        return {
            "armed": known.armed,
            "in_air": known.in_air,
            "mission_active": known.mission_active,
            "mission_id": known.mission_id,
            "custom_operation_active": known.custom_operation_active,
            "gripper_closed": known.gripper_closed,
            "pending_cut": self._pending_cut,
            "hold_reason": self.hold_reason,
        }

    def _hold(self) -> str | None:
        known = self._known
        if known.mission_active is True:
            return HOLD_MISSION
        if known.custom_operation_active is True and known.gripper_closed is True:
            return HOLD_GRIPPER_ON_CABLE
        return None

    def update(self, inputs: CutInputs, now: datetime | None = None) -> list[Decision]:
        del now  # The caller timestamps the decisions; kept for the interface.
        decisions: list[Decision] = []
        known = self._known

        def event(name: str, **fields: Any) -> None:
            decisions.append(Decision("event", name, fields))

        def initial(fields: dict[str, Any], first: bool) -> dict[str, Any]:
            return {**fields, "initial": True} if first else fields

        # ROS inputs: mission, custom operation, gripper.
        if inputs.mission_active is not None:
            mission_id = inputs.mission_id or ""
            first = known.mission_active is None
            if inputs.mission_active:
                if known.mission_active and known.mission_id != mission_id:
                    event("mission_ended", mission_id=known.mission_id)
                if not known.mission_active or known.mission_id != mission_id:
                    event("mission_started", **initial({"mission_id": mission_id}, first))
                known.mission_id = mission_id
            elif known.mission_active:
                event("mission_ended", mission_id=known.mission_id)
            known.mission_active = inputs.mission_active

        if inputs.custom_operation_active is not None:
            first = known.custom_operation_active is None
            operation = inputs.custom_operation_id or ""
            if inputs.custom_operation_active and not known.custom_operation_active:
                fields = {"operation_id": operation} if operation else {}
                event("custom_operation_started", **initial(fields, first))
                known.custom_operation_id = operation
            elif not inputs.custom_operation_active and known.custom_operation_active:
                fields = {"operation_id": known.custom_operation_id} if known.custom_operation_id else {}
                event("custom_operation_ended", **fields)
                known.custom_operation_id = ""
            known.custom_operation_active = inputs.custom_operation_active

        if inputs.gripper_closed is not None:
            first = known.gripper_closed is None
            if inputs.gripper_closed and not known.gripper_closed:
                event("gripper_closed", **initial({}, first))
            elif not inputs.gripper_closed and known.gripper_closed:
                event("gripper_opened")
            known.gripper_closed = inputs.gripper_closed

        # PX4 inputs: unknown while the link is down.
        armed = inputs.armed if inputs.link_connected else None
        in_air = inputs.in_air if inputs.link_connected else None

        # Arming comes before a takeoff, a landing before the disarm.
        armed_rising = armed is True and not known.armed

        def air_events() -> None:
            if in_air is None:
                return
            if in_air and armed is False:
                # A disarmed vehicle is not flying: PX4's landed state can lag
                # the disarm by a moment, which must not count as a takeoff.
                return
            first = known.in_air is None
            if in_air and not known.in_air:
                event("takeoff", **initial({}, first))
            elif not in_air and known.in_air:
                event("landed")
            known.in_air = in_air

        if not armed_rising:
            air_events()

        disarm_observed = False
        if armed is not None:
            first = known.armed is None
            if armed and not known.armed:
                event("armed", **initial({}, first))
                # Armed again: a held disarm no longer cuts.
                self._pending_cut = False
                self._hold_announced = False
                self._hold_reason = None
            elif not armed and known.armed:
                if known.in_air:
                    # The landing belongs to the flight the disarm closes.
                    event("landed")
                    known.in_air = False
                event("disarmed")
                disarm_observed = True
            known.armed = armed

        if armed_rising:
            air_events()

        hold = self._hold()
        if disarm_observed:
            if hold is None:
                decisions.append(Decision("cut", "cut", {"reason": "disarmed"}))
            else:
                self._pending_cut = True
                self._hold_reason = hold
                if not self._hold_announced:
                    decisions.append(Decision("hold", "cut_held", {"reason": hold}))
                    self._hold_announced = True
        elif self._pending_cut and armed is False and hold is None:
            decisions.append(Decision("cut", "cut", {"reason": "hold_ended", "held_by": self._hold_reason}))
            self._pending_cut = False
            self._hold_announced = False
            self._hold_reason = None
        elif self._pending_cut and hold is not None:
            self._hold_reason = hold
        return decisions
