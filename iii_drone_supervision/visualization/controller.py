"""The system daemon's live visualization service (``iii viz``).

Off by default. ``viz_start`` runs the forwarding process (``bridge``) for
one profile as the supervised service ``viz_bridge``: restarted when it
exits, its output in the open flight's ``logs/viz_bridge/output.log``.
``viz_stop`` stops it; starting another profile replaces it. It is
independent of the managed graph: system start, stop and the flight cut
leave it alone, and it never gates a node. It is not stopped at take-off;
the operator stops it before flight (docs/live-visualization.md). The
daemon's exit stops it.

Daemon socket commands (answered at once, not queued behind a lifecycle
command)::

    {"command": "viz_start", "profile": "perception"}
    {"command": "viz_stop"}
    {"command": "viz_status"}

and ``visualization`` in the ``status`` reply.
"""

from __future__ import annotations

from datetime import datetime, timezone
import os
import shlex
import sys
from threading import Lock
from typing import Callable, Mapping

from ..system_spec import SystemServiceSpec
from .bridge import BridgeUnavailable, executables
from .profiles import (
    ProfileError,
    VizProfile,
    available_profiles,
    load_profile,
    stack_domain_id,
    viz_domain_id,
)


SERVICE_ID = "viz_bridge"

LogWriter = Callable[[str | bytes], None]


def bridge_command(profile_name: str) -> str:
    """The service's command: the bridge module run by the daemon's Python."""
    return shlex.join(
        [sys.executable, "-m", "iii_drone_supervision.visualization.bridge", "--profile", profile_name]
    )


def service_spec(profile_name: str) -> SystemServiceSpec:
    return SystemServiceSpec(
        service_id=SERVICE_ID,
        command_factory=lambda _runtime_profile: bridge_command(profile_name),
        autostart=False,
        restart_on_exit=True,
        restart_delay_sec=2.0,
        stop_timeout_sec=5.0,
        ready_timeout_sec=5.0,
    )


def _service_process_class():
    from ..service_manager import ServiceProcess

    class _BridgeProcess(ServiceProcess):
        """A ServiceProcess without the graph services' 'loaded, starts with
        iii system start' note: this one starts only on ``iii viz start``."""

        def _write_prepared_log(self) -> None:
            pass

    return _BridgeProcess


def _refusal(code: str, message: str) -> dict:
    return {"ok": False, "code": code, "error": message}


class VisualizationController:
    """Owns the one ``viz_bridge`` process."""

    def __init__(
        self,
        log: LogWriter,
        *,
        environment: Mapping[str, str] | None = None,
        process_factory: Callable[..., object] | None = None,
        check_executables: Callable[[VizProfile], object] = executables,
    ):
        self._log = log
        self._environment = environment
        if process_factory is None:
            process_factory = _service_process_class()
        self._process_factory = process_factory
        self._check_executables = check_executables
        self._lock = Lock()
        self._profile: VizProfile | None = None
        self._process = None
        self._since: str | None = None

    def _env(self) -> Mapping[str, str]:
        return os.environ if self._environment is None else self._environment

    def _domains(self) -> tuple[int, int]:
        env = self._env()
        return stack_domain_id(env), viz_domain_id(env)

    def start(self, profile_name: str) -> dict:
        try:
            profile = load_profile(str(profile_name))
            from_domain, to_domain = self._domains()
        except ProfileError as exc:
            return _refusal("VIZ_PROFILE_INVALID", str(exc))
        if from_domain == to_domain:
            return _refusal(
                "VIZ_DOMAIN_CONFLICT",
                f"the visualization domain ({to_domain}, III_VIZ_DOMAIN_ID) equals the stack domain "
                f"({from_domain}, ROS_DOMAIN_ID)",
            )
        try:
            self._check_executables(profile)
        except BridgeUnavailable as exc:
            return _refusal("VIZ_BRIDGE_UNAVAILABLE", str(exc))
        with self._lock:
            replaced = None
            if self._process is not None and self._alive():
                if self._profile is not None and self._profile.name == profile.name:
                    return {"ok": True, "result": {**self._status_locked(), "already_running": True}}
                replaced = self._profile.name if self._profile is not None else None
            if self._process is not None:
                self._process.stop()
            self._process = self._process_factory(
                service_spec(profile.name), profile.name, None, self._log
            )
            started = self._process.start()
            if not started.get("success"):
                self._process = None
                self._profile = None
                return _refusal("VIZ_BRIDGE_START_FAILED", str(started.get("error") or "the bridge did not start"))
            self._profile = profile
            self._since = datetime.now(timezone.utc).isoformat(timespec="seconds").replace("+00:00", "Z")
            result = {**self._status_locked(), "already_running": False}
            if replaced:
                result["replaced"] = replaced
            return {"ok": True, "result": result}

    def stop(self) -> dict:
        with self._lock:
            process, profile = self._process, self._profile
            was_running = process is not None and self._alive()
            if process is not None:
                process.stop()
            self._process = None
            self._profile = None
            self._since = None
            result = self._status_locked()
        result["already_stopped"] = not was_running
        if profile is not None:
            result["stopped_profile"] = profile.name
        return {"ok": True, "result": result}

    def _alive(self) -> bool:
        process = self._process
        return bool(process is not None and getattr(process, "alive", False))

    def _status_locked(self) -> dict:
        try:
            from_domain, to_domain = self._domains()
        except ProfileError:
            from_domain, to_domain = None, None
        status: dict = {
            "service": SERVICE_ID,
            "forwarding": self._profile is not None,
            "profile": self._profile.name if self._profile is not None else None,
            "stack_domain": from_domain,
            "viz_domain": to_domain,
            "available_profiles": available_profiles(),
        }
        if self._profile is not None and self._process is not None:
            snapshot = self._process.snapshot()
            status.update(
                {
                    "alive": snapshot.alive,
                    "pid": snapshot.pid,
                    "starts": snapshot.start_count,
                    "exits": snapshot.exit_count,
                    "since": self._since,
                    "topics": [
                        {
                            "name": topic.name,
                            "type": topic.type,
                            "max_rate_hz": topic.max_rate_hz,
                        }
                        for topic in self._profile.topics
                    ],
                }
            )
        return status

    def status(self) -> dict:
        with self._lock:
            return self._status_locked()

    def close(self) -> None:
        self.stop()


def handle(controller: VisualizationController | None, request: dict) -> dict:
    """The daemon's answer to a viz_* socket command."""
    if controller is None:
        return _refusal("VIZ_UNAVAILABLE", "live visualization is not available in this daemon")
    command = request.get("command")
    try:
        if command == "viz_start":
            profile = request.get("profile")
            if not isinstance(profile, str) or not profile:
                return _refusal("VIZ_PROFILE_INVALID", "viz_start needs a profile")
            return controller.start(profile)
        if command == "viz_stop":
            return controller.stop()
        if command == "viz_status":
            return {"ok": True, "result": controller.status()}
    except Exception as exc:  # pragma: no cover - defensive daemon path
        return {"ok": False, "error": f"visualization: {exc}"}
    return {"ok": False, "error": f"Unknown command: {command}"}


def status(controller: VisualizationController | None) -> dict:
    """``visualization`` in the daemon's status reply; never raises."""
    if controller is None:
        return {"forwarding": False, "available": False}
    try:
        return controller.status()
    except Exception as exc:  # pragma: no cover - defensive daemon path
        return {"forwarding": False, "error": str(exc)}
