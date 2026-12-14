"""The system daemon's refusal of lifecycle commands in flight (arming audit D1, D9).

One rule for every entry point (``iii system``, the Runtime API and the GUI,
the MCP, which all reach the daemon socket), read on the Pi right before the
command runs (docs/supervision-and-process-management.md, "Refused in
flight"):

- **D1, in flight.** On ``real`` and ``opti_track`` these are refused while
  PX4 reports the aircraft armed or in the air, because they take III's PX4
  modes, the DDS agent (the PX4 bridge) or the arming authority away from a
  flying aircraft:

  - the whole-stack ``stop`` and ``restart`` (warm and cold) and every
    ``shutdown``;
  - ``service_stop`` and ``service_restart`` of ``micro_ros_agent`` and
    ``arming_authority`` (and a selected-node stop or restart naming them);
  - the system daemon's own stop and restart (``daemon_stop``,
    ``daemon_restart``: the CLI's ``iii system daemon stop|restart`` and the
    Runtime API's daemon route ask ``lifecycle_check`` first, because
    systemd, not the daemon, runs them).

  A vehicle state PX4 has not reported (no PX4 link, no armed or landed
  state yet) is refused too, and ``force`` overrides only that; an armed or
  flying aircraft is never overridden.

  ``boot``, ``start``, selected-node commands and ``service_start`` are never
  refused: they are in-flight recovery actions (a Pi brownout, the
  charger/gripper node on the cable). ``sim`` and ``hil`` fly a simulated PX4
  and are never refused.

- **D9, the authority's holds.** Stopping or restarting ``arming_authority``
  by itself (``service_stop``/``service_restart``, or a selected-node stop or
  restart naming it) voids every hold, so it is refused on every profile
  while another owner holds arming (the authority's own status lists them).
  ``force`` never overrides it; the holds name what to wait for. An
  authority whose status is stale or missing holds nothing for PX4, so
  restarting it is allowed.
"""

from __future__ import annotations

from dataclasses import asdict, dataclass
from typing import Any, Iterable, Sequence

from .flight_data import px4_reboot

FLIGHT_GATED_PROFILES = frozenset({"real", "opti_track"})
ARMING_AUTHORITY = "arming_authority"
DDS_AGENT = "micro_ros_agent"
# Boot services whose stop takes the PX4 bridge or the holds from the aircraft.
BRIDGE_SERVICES = (DDS_AGENT, ARMING_AUTHORITY)
# The daemon's own stop and restart, run by systemd (``lifecycle_check``).
DAEMON_OPERATIONS = ("daemon_stop", "daemon_restart")
# The authority's status is about once a second; older than this, it holds nothing.
AUTHORITY_STALE_S = 3.5

REFUSED_IN_FLIGHT = "LIFECYCLE_REFUSED_IN_FLIGHT"
ARMING_AUTHORITY_IN_USE = "ARMING_AUTHORITY_IN_USE"
OTHER_HOLDS = "ARMING_HELD_BY_OTHERS"


@dataclass(frozen=True)
class Refusal:
    code: str
    reason: str
    resolve: str | None = None
    # ``force`` overrides it: only a vehicle state PX4 has not reported.
    overridable: bool = False

    def as_dict(self) -> dict[str, Any]:
        return asdict(self)


def _selected(request: dict) -> list[str]:
    return [str(node) for node in (request.get("select_nodes") or [])]


def flight_gated(command: str, request: dict) -> str | None:
    """What the command takes from a flying aircraft (refused in flight), or None."""
    selected = _selected(request)
    bridge = [service for service in BRIDGE_SERVICES if service in selected]
    if command == "shutdown":
        return "a shutdown of III stops its PX4 modes, the DDS agent and the arming authority"
    if command == "stop" and not selected:
        return "a whole-stack stop takes III's PX4 modes away"
    if command == "restart" and not selected:
        if request.get("cold"):
            return "a cold restart of III stops its PX4 modes, the DDS agent and the arming authority"
        return "a whole-stack restart takes III's PX4 modes away"
    if command in ("stop", "restart") and bridge:
        return f"stopping {', '.join(bridge)} cuts the PX4 bridge or the arming holds"
    if command in ("service_stop", "service_restart") and request.get("service_id") in BRIDGE_SERVICES:
        return f"stopping {request.get('service_id')} cuts the PX4 bridge or the arming holds"
    if command in DAEMON_OPERATIONS:
        return "stopping the system daemon shuts III down"
    return None


def stops_authority(command: str, request: dict) -> bool:
    """The command stops the arming authority by itself (D9)."""
    if command in ("service_stop", "service_restart"):
        return request.get("service_id") == ARMING_AUTHORITY
    if command in ("stop", "restart"):
        return ARMING_AUTHORITY in _selected(request)
    return False


def vehicle_refusals(telemetry: Any, link_error: str | None = None) -> list[Refusal]:
    """PX4's armed and landed state from the daemon's PX4 link; unknown is overridable."""
    if not getattr(telemetry, "connected", False):
        detail = f" ({link_error})" if link_error else ""
        return [Refusal(
            px4_reboot.VEHICLE_STATE_UNKNOWN,
            f"the Pi's PX4 link has no heartbeat from PX4{detail}, so the aircraft's armed and landed "
            "state is unknown",
            "check the flight controller's power and link ('iii px4 inspect'), or pass --force when you "
            "know the aircraft is disarmed on the ground",
            overridable=True,
        )]
    return [Refusal(item.code, item.reason, item.resolve, item.overridable)
            for item in px4_reboot.vehicle_refusals(telemetry)]


def other_holds(authority: Any, *, now: float, exclude_prefixes: Iterable[str] = ()) -> list[Any]:
    """The authority's active holds of other owners (none when its status is stale)."""
    if authority is None:
        return []
    received_at = getattr(authority, "received_at", None)
    if received_at is None or now - received_at > AUTHORITY_STALE_S:
        return []
    excluded = tuple(exclude_prefixes)
    return [hold for hold in getattr(authority, "holds", ()) or ()
            if not any(str(hold.owner).startswith(prefix) for prefix in excluded)]


def refusals(
    command: str,
    request: dict,
    *,
    profile: str | None,
    telemetry: Any = None,
    link_error: str | None = None,
    authority: Any = None,
    now: float = 0.0,
    own_prefixes: Sequence[str] = (),
) -> tuple[str | None, list[Refusal]]:
    """``(what, refusals)``: why the command must not run now (empty: go)."""
    found: list[Refusal] = []
    what = flight_gated(command, request)
    if what is not None and (profile or "").strip().lower() in FLIGHT_GATED_PROFILES:
        found += vehicle_refusals(telemetry, link_error)
    if stops_authority(command, request):
        holders = other_holds(authority, now=now, exclude_prefixes=own_prefixes)
        if holders:
            shown = "; ".join(f"{hold.owner}: {hold.reason}" for hold in holders[:5])
            found.append(Refusal(
                ARMING_AUTHORITY_IN_USE,
                f"the arming authority holds arming for others ({shown}); stopping it voids those holds",
                "wait until they are released ('iii system status' lists them); --force does not override this",
            ))
            what = what or "stopping the arming authority voids its holds"
    return what, found


def blocking(found: Sequence[Refusal], *, force: bool) -> list[Refusal]:
    """The refusals ``force`` does not override."""
    return [refusal for refusal in found if not (force and refusal.overridable)]


def refusal_reply(command: str, what: str | None, found: Sequence[Refusal], remaining: Sequence[Refusal]) -> dict:
    """The daemon's reply for a refused command."""
    code = (REFUSED_IN_FLIGHT if any(r.code != ARMING_AUTHORITY_IN_USE for r in remaining)
            else ARMING_AUTHORITY_IN_USE)
    reasons = "; ".join(refusal.reason for refusal in remaining)
    label = command.replace("_", " ")
    error = f"{label} refused: {reasons}" + (f" ({what})" if what else "")
    return {
        "ok": False,
        "code": code,
        "error": error,
        "refusals": [refusal.as_dict() for refusal in found],
        "blocking": [refusal.code for refusal in remaining],
        "overridable": all(refusal.overridable for refusal in remaining),
    }
