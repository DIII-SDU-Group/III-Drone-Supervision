#!/usr/bin/env python3
"""One replay of a pulled flight's bag folder, in the devcontainer: ``iii viz play`` starts it.

It runs in its own process group (the CLI starts it under ``setsid``) in the
playback domain with localhost discovery, and starts:

- ``ros2 bag play`` of the folder on its own clock (``--clock``), controlled
  through the player's services (pause, resume, seek, set_rate);
- the bag's recorded static transforms, latched (``bag_static_tf.py``);
- the ground layers (``ground_layers_node.py``): the site's true structure and
  the stored overviews in ``world``, on the bag's PX4 origin;
- RViz (``--rviz``), on the bag's clock.

Commands arrive one per line on stdin: ``toggle``, ``pause``, ``resume``,
``seek <s>`` (seconds into the bag), ``step <ds>``, ``rate <r>``,
``loop on|off``, ``restart``, ``quit``. A closed stdin is ``quit``. It
prints ``STATUS {json}`` lines (``t``, ``duration``, ``rate``, ``state``,
``loop``) and plain progress lines. Without ``--interactive`` it plays once
from ``--start`` to the end (``--end``) and exits.
"""

from __future__ import annotations

import argparse
import json
import os
from pathlib import Path
import queue
import signal
import subprocess
import sys
import threading
import time

HERE = Path(__file__).resolve().parent


def say(text: str) -> None:
    print(text, flush=True)  # log: cli (the iii viz play protocol on stdout)


def bag_info(bag: Path) -> tuple[float, float]:
    """(start UNIX seconds, duration seconds) from metadata.yaml."""
    import yaml

    info = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    return info["starting_time"]["nanoseconds_since_epoch"] * 1e-9, info["duration"]["nanoseconds"] * 1e-9


class Session:
    def __init__(self, args: argparse.Namespace) -> None:
        self.args = args
        self.bag = Path(args.bag)
        self.bag_start, self.duration = bag_info(self.bag)
        self.window_start = max(0.0, args.start)
        self.window_end = min(self.duration, args.end) if args.end is not None else self.duration
        self.rate = args.rate
        self.loop = args.loop
        self.paused = False
        self.finished = False
        self.player: subprocess.Popen | None = None
        self.children: list[subprocess.Popen] = []
        self.run_dir = Path(args.run_dir)
        self.logs = self.run_dir / "logs"
        self.logs.mkdir(parents=True, exist_ok=True)
        self.clock_t: float | None = None
        self.node = None

    # ------------------------------------------------------------ processes
    def spawn(self, name: str, command: list[str], env: dict | None = None) -> subprocess.Popen:
        log = open(self.logs / f"{name}.log", "w")
        # Each child leads its own process group: a stop reaches the processes
        # it starts too (ros2 run's node, ros2 bag's player).
        process = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT, stdin=subprocess.DEVNULL,
                                   env={**os.environ, **(env or {})}, start_new_session=True)
        self.children.append(process)
        return process

    def python_tool(self, script: str, *arguments: str) -> list[str]:
        return [sys.executable, str(HERE / script), *arguments]

    @staticmethod
    def signal_group(process: subprocess.Popen, signum: int) -> None:
        try:
            os.killpg(process.pid, signum)
        except (ProcessLookupError, PermissionError):  # silent: the process is already gone
            pass

    def stop_all(self) -> None:
        for process in reversed(self.children):
            self.signal_group(process, signal.SIGINT)
        deadline = time.monotonic() + 5
        for process in self.children:
            try:
                process.wait(timeout=max(0.1, deadline - time.monotonic()))
            except subprocess.TimeoutExpired:  # silent: it is killed next
                pass
        time.sleep(0.5)
        for process in self.children:  # what is left of each group, e.g. a node under ros2 run
            self.signal_group(process, signal.SIGKILL)

    # --------------------------------------------------------------- player
    def topics(self) -> list[str]:
        available = set(bag_topic_names(self.bag))
        return [t for t in dict.fromkeys(self.args.topics) if t in available]

    def start_player(self, offset: float, *, paused: bool = False, delay: float = 0.5) -> None:
        command = ["ros2", "bag", "play", str(self.bag), "--clock", "100", "--disable-keyboard-controls",
                   "--delay", f"{delay:g}", "--rate", f"{self.rate:g}", "--start-offset", f"{offset:.3f}",
                   "--topics", *self.topics()]
        if self.window_end < self.duration:
            command += ["--playback-until-sec", f"{self.bag_start + self.window_end:.3f}"]
        if paused:
            command.append("--start-paused")
        if self.player is not None and self.player.poll() is None:
            self.signal_group(self.player, signal.SIGINT)
            try:
                self.player.wait(timeout=5)
            except subprocess.TimeoutExpired:
                self.signal_group(self.player, signal.SIGKILL)
        self.player = self.spawn("player", command)
        self.paused, self.finished = paused, False
        self.clock_t = offset

    def call(self, service: str, srv_type, request, timeout: float = 3.0):
        import rclpy

        client = self.clients.get(service)
        if client is None:
            client = self.clients[service] = self.node.create_client(srv_type, service)
        if not client.wait_for_service(timeout_sec=timeout):
            say(f"{service}: not available")
            return None
        future = client.call_async(request)
        rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        return future.result()

    def player_alive(self) -> bool:
        return self.player is not None and self.player.poll() is None

    # ------------------------------------------------------------- commands
    def handle(self, line: str) -> bool:
        """Apply one command; False to quit."""
        from rosbag2_interfaces.srv import Pause, Resume, Seek, SetRate

        words = line.split()
        if not words:
            return True
        command, rest = words[0], words[1:]
        if command == "quit":
            return False
        if command in ("toggle", "pause", "resume"):
            want_paused = (not self.paused) if command == "toggle" else command == "pause"
            if self.finished and not want_paused:
                self.restart()
                return True
            if self.player_alive():
                self.call("/rosbag2_player/pause" if want_paused else "/rosbag2_player/resume",
                          Pause if want_paused else Resume, (Pause if want_paused else Resume).Request())
            self.paused = want_paused
        elif command in ("seek", "step"):
            value = float(rest[0])
            current = self.clock_t if self.clock_t is not None else self.window_start
            target = min(max(self.window_start, current + value if command == "step" else value), self.window_end)
            if self.player_alive():
                request = Seek.Request()
                stamp = self.bag_start + target
                request.time.sec, request.time.nanosec = int(stamp), int((stamp % 1) * 1e9)
                self.call("/rosbag2_player/seek", Seek, request)
                self.clock_t = target
            else:
                self.start_player(target, paused=self.paused)
        elif command == "rate":
            self.rate = max(0.05, float(rest[0]))
            if self.player_alive():
                request = SetRate.Request()
                request.rate = self.rate
                self.call("/rosbag2_player/set_rate", SetRate, request)
        elif command == "loop":
            self.loop = (rest[0] == "on") if rest else not self.loop
        elif command == "restart":
            self.restart()
        else:
            say(f"unknown command {line!r}")
        return True

    def restart(self) -> None:
        self.start_player(self.window_start, paused=False)

    def status(self) -> dict:
        state = "finished" if self.finished else "paused" if self.paused else "playing"
        return {"t": round(self.clock_t if self.clock_t is not None else self.window_start, 2),
                "start": self.window_start, "duration": round(self.window_end, 2), "rate": self.rate,
                "state": state, "loop": self.loop}

    # ------------------------------------------------------------- startup
    def start_ground_layers(self) -> None:
        if not self.args.site:
            return
        parameters = [f"site_file:={self.args.site}", f"profile:={self.args.profile}",
                      f"datum_offset:={self.args.datum}", "use_sim_time:=true"]
        if self.args.overview_dir:
            parameters.append(f"overview_dir:={self.args.overview_dir}")
        command = self.python_tool("ground_layers_node.py", "--ros-args")
        for parameter in parameters:
            command += ["-p", parameter]
        self.spawn("ground_layers", command)

    # ----------------------------------------------------------------- run
    def run(self) -> int:
        try:
            return self._run()
        finally:
            self.stop_all()

    def _run(self) -> int:
        import rclpy
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from rosgraph_msgs.msg import Clock

        # The recorded static transforms (radar mount): a player started at an offset skips them.
        self.spawn("static_tf", self.python_tool("bag_static_tf.py", str(self.bag)))
        self.start_ground_layers()
        if self.args.rviz:
            self.spawn("rviz", ["rviz2", "-d", self.args.rviz, "--ros-args", "-p", "use_sim_time:=true"])
        rclpy.init()
        self.node = rclpy.create_node("replay_session")
        self.clients: dict = {}

        def on_clock(msg) -> None:
            self.clock_t = msg.clock.sec + msg.clock.nanosec * 1e-9 - self.bag_start

        self.node.create_subscription(Clock, "/clock", on_clock,
                                      QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))
        commands: queue.Queue[str | None] = queue.Queue()

        def read_stdin() -> None:
            for line in sys.stdin:
                commands.put(line.strip())
            commands.put(None)

        threading.Thread(target=read_stdin, daemon=True).start()
        # Each player is a new DDS participant: RViz (and any listener) discovers
        # it only after a while, so the first start waits ``--delay``.
        self.start_player(self.window_start, delay=self.args.delay)
        say(f"Playing {self.bag} from {self.window_start:g} s to {self.window_end:g} s at rate {self.rate:g}")
        last_status = 0.0
        try:
            while True:
                rclpy.spin_once(self.node, timeout_sec=0.05)
                try:
                    line = commands.get_nowait()
                except queue.Empty:
                    line = ""
                if line is None or (line and not self.handle(line)):
                    break
                if not self.finished and self.player is not None and self.player.poll() is not None:
                    if self.loop and self.args.interactive:
                        self.restart()
                    else:
                        self.finished = True
                        say("Playback finished.")
                        if not self.args.interactive:
                            break
                if time.monotonic() - last_status > 0.25:
                    last_status = time.monotonic()
                    say("STATUS " + json.dumps(self.status()))
        finally:
            self.node.destroy_node()
            if rclpy.ok():
                rclpy.shutdown()
        return 0


def bag_topic_names(bag: Path) -> list[str]:
    import yaml

    info = yaml.safe_load((bag / "metadata.yaml").read_text())["rosbag2_bagfile_information"]
    return [t["topic_metadata"]["name"] for t in info.get("topics_with_message_count") or ()]


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--bag", required=True)
    parser.add_argument("--topics", nargs="*", default=[])
    parser.add_argument("--start", type=float, default=0.0)
    parser.add_argument("--end", type=float, default=None)
    parser.add_argument("--rate", type=float, default=1.0)
    parser.add_argument("--delay", type=float, default=3.0, help="seconds before the first playback starts")
    parser.add_argument("--loop", action="store_true")
    parser.add_argument("--interactive", action="store_true")
    parser.add_argument("--rviz", default="")
    parser.add_argument("--site", default="")
    parser.add_argument("--profile", default="")
    parser.add_argument("--overview-dir", default="")
    parser.add_argument("--datum", default="auto")
    parser.add_argument("--run-dir", default="/tmp/iii-viz/replay")
    args = parser.parse_args(argv)
    session = Session(args)

    def terminate(*_) -> None:
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, terminate)
    try:
        return session.run()
    except KeyboardInterrupt:  # silent: a shutdown ends the spin
        return 130
    except Exception as exc:  # rclpy turns SIGINT into ExternalShutdownException while spinning
        if type(exc).__name__ == "ExternalShutdownException":
            return 130
        raise

if __name__ == "__main__":
    sys.exit(main())
