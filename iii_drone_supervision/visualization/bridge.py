"""The visualization forwarding process: ``domain_bridge`` and a rate limiter.

The system daemon runs it as the supervised service ``viz_bridge`` while
``iii viz start <profile>`` is on (``controller``)::

    python -m iii_drone_supervision.visualization.bridge --profile perception

It forwards only the profile's topics from the stack's domain (ROS_DOMAIN_ID,
provisioned) into the visualization domain (III_VIZ_DOMAIN_ID, default 43):

* ``domain_bridge`` (a child process) with the rendered configuration of the
  profile's topics without a rate limit (TF, status, setpoints).
* the rate limiter (this process, rclpy with one context per domain) for the
  topics with ``max_rate_hz`` (point clouds, the compressed image, fast
  poses). It passes serialized messages through without deserializing them,
  subscribes in the stack domain (best effort, so a stack publisher never
  waits for it) only while someone subscribes to the topic in the
  visualization domain, and forwards at most ``max_rate_hz``.

The stack's DDS is not touched: the bridge is one more local subscriber in
the stack domain, and the laptop joins only the visualization domain, so only
the forwarded topics cross the Wi-Fi link (DDS sends data only to matched
readers). If domain_bridge exits, the process ends (the daemon restarts it);
SIGTERM stops everything.
"""

from __future__ import annotations

import argparse
import logging
import os
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import time
from typing import Callable, Mapping, Sequence

import yaml

from ..log_setup import configure_daemon_logging, get_logger

from .profiles import (
    ProfileError,
    VizProfile,
    VizTopic,
    bridge_config,
    load_profile,
    rate_limited_topics,
    stack_domain_id,
    viz_domain_id,
)


class BridgeUnavailable(RuntimeError):
    """domain_bridge is not installed."""


LOGGER = get_logger("viz_bridge")


def _executable(package: str, name: str) -> str:
    try:
        from ament_index_python.packages import PackageNotFoundError, get_package_prefix
    except ImportError as exc:  # pragma: no cover - only outside a ROS environment
        raise BridgeUnavailable("ROS 2 is not sourced (ament_index_python is missing)") from exc
    try:
        prefix = Path(get_package_prefix(package))
    except PackageNotFoundError as exc:
        apt = "ros-jazzy-" + package.replace("_", "-")
        raise BridgeUnavailable(
            f"{package} is not installed ({apt}; `iii host provision` installs it on the Pi)"
        ) from exc
    path = prefix / "lib" / package / name
    if not (path.is_file() and os.access(path, os.X_OK)):
        raise BridgeUnavailable(f"{package} has no executable {name} at {path}")
    return str(path)


def executables(profile: VizProfile) -> dict[str, str]:
    """The installed programs the profile needs; raises BridgeUnavailable."""
    del profile
    return {"domain_bridge": _executable("domain_bridge", "domain_bridge")}


def domain_bridge_command(program: str, config_path: Path) -> list[str]:
    # Bridges a topic once it has a publisher in the stack domain (the
    # default), so the visualization domain lists it and `ros2 topic echo`
    # finds its type. Not --wait-for-subscription: a topic would then not
    # appear in the visualization domain until something subscribes by type.
    return [program, str(config_path)]


def describe(profile: VizProfile, from_domain: int, to_domain: int) -> str:
    lines = [
        f"[viz_bridge] profile {profile.name}: domain {from_domain} -> {to_domain}, "
        f"{len(profile.topics)} topics",
    ]
    for topic in profile.topics:
        how = f"rate limiter, at most {topic.max_rate_hz:g} Hz" if topic.rate_limited else "domain_bridge"
        lines.append(
            f"[viz_bridge]   {topic.name} ({topic.type}; {topic.qos.reliability}, "
            f"{topic.qos.durability}, depth {topic.qos.depth}; {how})"
        )
    return "\n".join(lines)


def _config_directory(environment: Mapping[str, str]) -> Path:
    runtime = environment.get("III_SYSTEM_RUNTIME_DIR")
    base = Path(runtime).expanduser() if runtime else Path(tempfile.gettempdir())
    directory = base / "viz_bridge"
    directory.mkdir(parents=True, exist_ok=True)
    return directory


def write_config(profile: VizProfile, from_domain: int, to_domain: int, directory: Path) -> Path:
    path = directory / f"{profile.name}.yaml"
    text = "# Rendered by iii_drone_supervision.visualization.bridge; do not edit.\n" + yaml.safe_dump(
        bridge_config(profile, from_domain, to_domain), sort_keys=False
    )
    tmp = path.with_suffix(".yaml.tmp")
    tmp.write_text(text, encoding="utf-8")
    tmp.replace(path)
    return path


# ------------------------------------------------------------- rate limiter


class RateGate:
    """Lets a message through at most ``rate_hz`` times per second."""

    def __init__(self, rate_hz: float, clock: Callable[[], float] = time.monotonic):
        # 2 % slack so a source at exactly the limit is not halved by jitter.
        self._period = 0.98 / rate_hz
        self._clock = clock
        self._last: float | None = None

    def allow(self) -> bool:
        now = self._clock()
        if self._last is not None and now - self._last < self._period:
            return False
        self._last = now
        return True


def _qos(reliability: str, durability: str, depth: int):
    from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy

    return QoSProfile(
        history=HistoryPolicy.KEEP_LAST,
        depth=depth,
        reliability=ReliabilityPolicy.RELIABLE if reliability == "reliable" else ReliabilityPolicy.BEST_EFFORT,
        durability=(
            DurabilityPolicy.TRANSIENT_LOCAL if durability == "transient_local" else DurabilityPolicy.VOLATILE
        ),
    )


class RateLimiter:
    """Forwards the profile's rate-limited topics between two domains.

    One rclpy context per domain. A topic's stack-domain subscription exists
    only while its visualization-domain publisher has subscribers (checked
    every ``poll_period`` s), so nothing is read from the stack while nobody
    watches it.
    """

    def __init__(self, topics: Sequence[VizTopic], from_domain: int, to_domain: int, *, poll_period: float = 0.5):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.signals import SignalHandlerOptions
        from rosidl_runtime_py.utilities import get_message

        self._rclpy = rclpy
        self._topics = tuple(topics)
        self._contexts = []
        self._executors = []
        self._threads: list[threading.Thread] = []
        self._lock = threading.Lock()
        self.forwarded: dict[str, int] = {topic.name: 0 for topic in self._topics}

        nodes = []
        for label, domain in (("stack", from_domain), ("viz", to_domain)):
            context = Context()
            rclpy.init(
                args=["--ros-args", "--disable-external-lib-logs"],
                context=context,
                domain_id=domain,
                signal_handler_options=SignalHandlerOptions.NO,
            )
            self._contexts.append(context)
            node = rclpy.create_node(f"iii_viz_rate_limiter_{label}", context=context)
            nodes.append(node)
            executor = SingleThreadedExecutor(context=context)
            executor.add_node(node)
            self._executors.append(executor)
        self._stack_node, self._viz_node = nodes

        self._entries = []
        for topic in self._topics:
            message_type = get_message(topic.type)
            publisher = self._viz_node.create_publisher(
                message_type, topic.name, _qos(topic.qos.reliability, topic.qos.durability, topic.qos.depth)
            )
            self._entries.append(
                {"topic": topic, "type": message_type, "publisher": publisher, "subscription": None,
                 "gate": RateGate(topic.max_rate_hz)}
            )
        self._viz_node.create_timer(poll_period, self._update_subscriptions)

    def _forward(self, entry):
        def callback(serialized: bytes) -> None:
            if entry["gate"].allow():
                entry["publisher"].publish(serialized)
                self.forwarded[entry["topic"].name] += 1

        return callback

    def _update_subscriptions(self) -> None:
        with self._lock:
            for entry in self._entries:
                wanted = entry["publisher"].get_subscription_count() > 0
                subscription = entry["subscription"]
                if wanted and subscription is None:
                    topic = entry["topic"]
                    entry["subscription"] = self._stack_node.create_subscription(
                        entry["type"],
                        topic.name,
                        self._forward(entry),
                        _qos("best_effort", "volatile", topic.qos.depth),
                        raw=True,
                    )
                elif not wanted and subscription is not None:
                    self._stack_node.destroy_subscription(subscription)
                    entry["subscription"] = None

    def subscribed(self) -> list[str]:
        with self._lock:
            return [entry["topic"].name for entry in self._entries if entry["subscription"] is not None]

    def start(self) -> None:
        for executor in self._executors:
            thread = threading.Thread(target=self._spin, args=(executor,), daemon=True)
            thread.start()
            self._threads.append(thread)

    def _spin(self, executor) -> None:
        try:
            executor.spin()
        except Exception:  # shutdown races end the spin
            pass  # silent: a status read never fails; the fallback stands in

    def alive(self) -> bool:
        return all(thread.is_alive() for thread in self._threads)

    def stop(self) -> None:
        for executor in self._executors:
            executor.shutdown(timeout_sec=1.0)
        for context in self._contexts:
            if context.ok():
                self._rclpy.shutdown(context=context)
        for thread in self._threads:
            thread.join(timeout=2.0)


# ---------------------------------------------------------------------- run


def _terminate(process: subprocess.Popen | None, timeout: float = 5.0) -> None:
    if process is None or process.poll() is not None:
        return
    try:
        process.send_signal(signal.SIGINT)
        process.wait(timeout=timeout)
    except ProcessLookupError:  # silent: the process is already gone
        pass
    except subprocess.TimeoutExpired:
        process.kill()
        process.wait()


def run(profile_name: str, environment: Mapping[str, str] | None = None) -> int:
    env = dict(os.environ if environment is None else environment)
    try:
        profile = load_profile(profile_name)
        from_domain = stack_domain_id(env)
        to_domain = viz_domain_id(env)
        config = bridge_config(profile, from_domain, to_domain)
        config_path = write_config(profile, from_domain, to_domain, _config_directory(env))
        programs = executables(profile)
    except (ProfileError, BridgeUnavailable, OSError) as exc:
        LOGGER.error("cannot start: %s", exc)
        return 2
    LOGGER.info("%s", describe(profile, from_domain, to_domain))

    stopping = threading.Event()

    def request_stop(signum, frame):
        del signum, frame
        stopping.set()

    signal.signal(signal.SIGTERM, request_stop)
    signal.signal(signal.SIGINT, request_stop)

    bridge = None
    if config["topics"]:
        bridge = subprocess.Popen(
            domain_bridge_command(programs["domain_bridge"], config_path), env=env, stdin=subprocess.DEVNULL
        )
    limited = rate_limited_topics(profile)
    limiter = None
    exit_code = 0
    try:
        if limited:
            limiter = RateLimiter(limited, from_domain, to_domain)
            limiter.start()
        LOGGER.info("forwarding: domain_bridge %d topics, rate limiter %d topics",
                    len(config['topics']), len(limited))
        last_subscribed: list[str] | None = None
        while not stopping.wait(0.5):
            if bridge is not None and bridge.poll() is not None:
                LOGGER.error("domain_bridge exited with status %s; stopping", bridge.returncode)
                exit_code = 1
                break
            if limiter is not None:
                if not limiter.alive():
                    LOGGER.error("the rate limiter stopped; stopping")
                    exit_code = 1
                    break
                subscribed = limiter.subscribed()
                if subscribed != last_subscribed:
                    LOGGER.info("rate-limited topics watched: %s", ", ".join(subscribed) or "none")
                    last_subscribed = subscribed
    except Exception as exc:
        LOGGER.exception("rate limiter failed: %s", exc)
        exit_code = 1
    finally:
        if limiter is not None:
            limiter.stop()
        _terminate(bridge)
    LOGGER.info("stopped")
    return exit_code


def main(argv: Sequence[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--profile", required=True, help="visualization profile name")
    parser.add_argument(
        "--print-plan", action="store_true", help="print the domain_bridge configuration and rate limits, run nothing"
    )
    args = parser.parse_args(argv)
    if args.print_plan:
        profile = load_profile(args.profile)
        from_domain, to_domain = stack_domain_id(), viz_domain_id()
        print(yaml.safe_dump(bridge_config(profile, from_domain, to_domain), sort_keys=False))
        print(describe(profile, from_domain, to_domain))
        return 0
    # The daemon writes this process's output into the open flight.
    configure_daemon_logging(journal=False)
    return run(args.profile)


if __name__ == "__main__":
    sys.exit(main())
