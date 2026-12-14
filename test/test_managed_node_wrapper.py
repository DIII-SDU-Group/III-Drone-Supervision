from datetime import timedelta

from rclpy.lifecycle import TransitionCallbackReturn

from iii_drone_supervision.managed_node_wrapper import ManagedNodeWrapper, _start_debug_listener
from iii_drone_supervision.managed_process import ManagedProcess


class _Logger:
    def __init__(self):
        self.messages = []

    def debug(self, message):
        self.messages.append(("debug", message))

    def info(self, message):
        self.messages.append(("info", message))

    def error(self, message):
        self.messages.append(("error", message))

    def warn(self, message):
        self.messages.append(("warn", message))

    def fatal(self, message):
        self.messages.append(("fatal", message))


class _Timer:
    def __init__(self):
        self.cancelled = False
        self.destroyed = False

    def cancel(self):
        self.cancelled = True

    def destroy(self):
        self.destroyed = True


class _ManagedProcess:
    def __init__(self, *, start_result=True, running=True):
        self.start_result = start_result
        self.running = running
        self.stop_called = False
        self.cleanup_called = False
        self.is_started = False

    def start(self):
        return self.start_result

    def is_running(self):
        return self.running

    def stop(self):
        self.stop_called = True
        return True

    def cleanup(self):
        self.cleanup_called = True
        return True


class _Config:
    process_monitor_period = timedelta(seconds=1)


def _make_wrapper(process):
    wrapper = ManagedNodeWrapper.__new__(ManagedNodeWrapper)
    wrapper.process_management_configuration = _Config()
    wrapper.managed_process = process
    wrapper.process_monitor_timer = None
    wrapper._error = False
    wrapper._process_monitor_active = True
    wrapper._logger = _Logger()
    wrapper.get_logger = lambda: wrapper._logger
    # The file reload has its own tests below.
    wrapper.reload_process_management_configuration = lambda: True
    return wrapper


def test_activate_does_not_create_monitor_timer_when_process_start_fails(monkeypatch):
    process = _ManagedProcess(start_result=False)
    wrapper = _make_wrapper(process)

    monkeypatch.setattr(
        "iii_drone_supervision.managed_node_wrapper.Node.on_activate",
        lambda self, state: TransitionCallbackReturn.SUCCESS,
    )

    def fail_create_timer(*args, **kwargs):
        raise AssertionError("timer should not be created after failed process start")

    wrapper.create_timer = fail_create_timer

    result = ManagedNodeWrapper.on_activate(wrapper, None)

    assert result == TransitionCallbackReturn.FAILURE
    assert wrapper.process_monitor_timer is None


def test_process_monitor_failure_cleans_up_when_deactivate_transition_is_invalid():
    process = _ManagedProcess(running=False)
    wrapper = _make_wrapper(process)
    timer = _Timer()
    wrapper.process_monitor_timer = timer
    wrapper.trigger_deactivate = lambda: (_ for _ in ()).throw(RuntimeError("invalid transition"))

    ManagedNodeWrapper.process_monitor_callback(wrapper)

    assert timer.cancelled is True
    assert timer.destroyed is True
    assert wrapper.process_monitor_timer is None
    assert process.stop_called is True
    assert process.cleanup_called is True
    assert wrapper._error is False
    assert any("Failed to trigger lifecycle deactivation" in message for _, message in wrapper._logger.messages)


def test_queued_process_monitor_callback_does_not_deactivate_inactive_wrapper():
    process = _ManagedProcess(running=False)
    wrapper = _make_wrapper(process)
    timer = _Timer()
    wrapper.process_monitor_timer = timer
    wrapper._process_monitor_active = False
    wrapper.trigger_deactivate = lambda: (_ for _ in ()).throw(
        AssertionError("inactive lifecycle node must not be deactivated again")
    )

    ManagedNodeWrapper.process_monitor_callback(wrapper)

    assert timer.cancelled is True
    assert timer.destroyed is True
    assert wrapper.process_monitor_timer is None
    assert process.stop_called is False
    assert process.cleanup_called is False
    assert wrapper._error is False


def test_managed_process_stop_handles_already_exited_process():
    managed_process = ManagedProcess.__new__(ManagedProcess)
    managed_process._is_started = True
    managed_process.process_management_configuration = type(
        "Config",
        (),
        {"process_monitor_command": None},
    )()
    logger = _Logger()
    managed_process._parent_node = type("Node", (), {"get_logger": lambda self: logger})()

    class _ExitedProcess:
        pid = 123
        returncode = 1

        def poll(self):
            return self.returncode

        def wait(self):
            return self.returncode

    managed_process._process = _ExitedProcess()

    assert ManagedProcess.stop(managed_process) is True
    assert managed_process._process is None
    assert managed_process._is_started is False
    assert any("parent already exited" in message for _, message in logger.messages)


def test_managed_process_stop_kills_process_group_even_when_parent_exited(monkeypatch):
    managed_process = ManagedProcess.__new__(ManagedProcess)
    managed_process._is_started = True
    managed_process.process_management_configuration = type(
        "Config",
        (),
        {"process_monitor_command": None},
    )()
    logger = _Logger()
    managed_process._parent_node = type("Node", (), {"get_logger": lambda self: logger})()
    killed_groups = []

    class _ExitedProcess:
        pid = 456
        returncode = 0

        def poll(self):
            return self.returncode

        def wait(self):
            return self.returncode

    managed_process._process = _ExitedProcess()
    monkeypatch.setattr(
        "iii_drone_supervision.managed_process.os.killpg",
        lambda pid, sig: killed_groups.append((pid, sig)),
    )

    assert ManagedProcess.stop(managed_process) is True
    assert killed_groups
    assert killed_groups[0][0] == 456


def test_simulation_without_debug_port_does_not_import_debugpy(monkeypatch):
    monkeypatch.setattr("iii_drone_supervision.managed_node_wrapper.SIMULATION", True)
    monkeypatch.delenv("TF_DEBUG_PORT", raising=False)
    monkeypatch.setattr(
        "iii_drone_supervision.managed_node_wrapper.importlib.import_module",
        lambda name: (_ for _ in ()).throw(AssertionError(f"unexpected import: {name}")),
    )

    _start_debug_listener("tf")


def test_missing_debugpy_does_not_crash_simulation_runtime(monkeypatch):
    warnings = []

    class _Logger:
        def warning(self, message):
            warnings.append(message)

    monkeypatch.setattr("iii_drone_supervision.managed_node_wrapper._LOGGER", _Logger())
    monkeypatch.setattr("iii_drone_supervision.managed_node_wrapper.SIMULATION", True)
    monkeypatch.setenv("TF_DEBUG_PORT", "49162")
    monkeypatch.setattr(
        "iii_drone_supervision.managed_node_wrapper.importlib.import_module",
        lambda name: (_ for _ in ()).throw(ImportError(name)),
    )

    _start_debug_listener("tf")

    assert any("debugpy is not installed" in message for message in warnings)


def test_managed_process_start_ignores_previous_generation_liveness(monkeypatch):
    import threading
    import iii_drone_supervision.managed_process as managed_process_module

    managed_process = ManagedProcess.__new__(ManagedProcess)
    managed_process._is_started = False
    managed_process._process = None
    managed_process.process_management_configuration = type(
        "Config",
        (),
        {
            "process_monitor_command": [{"type": "topic", "topic": "/x/is_alive",
                                         "message_type": "std_msgs/msg/Header", "timeout_sec": 5}],
            "command": "true",
            "working_directory": "/",
            "node_name": "tf_sim_launch_manager",
            "process_start_timeout": timedelta(seconds=0),
        },
    )()
    logger = _Logger()
    managed_process._parent_node = type("Node", (), {"get_logger": lambda self: logger})()
    managed_process._monitor_topic_configs = [{"timeout_sec": 5}]
    # Fresh evidence left behind by the previous (stopped) process generation.
    managed_process._last_monitor_message_ok_times = ["previous-generation"]
    managed_process._last_monitor_message_ok_time_locks = [threading.Lock()]
    observed_at_spawn = []

    class _Running:
        pid = 789
        returncode = None

        def poll(self):
            return None

    def fake_popen(*args, **kwargs):
        observed_at_spawn.append(list(managed_process._last_monitor_message_ok_times))
        return _Running()

    class _Node:
        def destroy_node(self):
            pass

    class _Executor:
        def add_node(self, node):
            pass

        def remove_node(self, node):
            pass

        def shutdown(self):
            pass

        def spin_once(self, timeout_sec=None):
            pass

    class _Subscription:
        def destroy(self):
            pass

    monkeypatch.setattr(managed_process_module.subprocess, "Popen", fake_popen)
    monkeypatch.setattr(managed_process_module.rclpy, "create_node", lambda name: _Node())
    monkeypatch.setattr(managed_process_module.rclpy.executors, "SingleThreadedExecutor", _Executor)
    monkeypatch.setattr(managed_process, "_create_subscription", lambda *args: _Subscription(), raising=False)
    monkeypatch.setattr(managed_process, "stop", lambda: True, raising=False)

    # With a zero start timeout the new generation has no evidence yet, so
    # start must not report the stale previous-generation liveness as healthy.
    assert ManagedProcess.start(managed_process) is False
    assert observed_at_spawn == [[None]]


# --- The node-management file is re-read on every start of the process -----

import yaml

from iii_drone_supervision.process_management_configuration import ProcessManagementConfiguration


class _LevelLogger(_Logger):
    def __init__(self):
        super().__init__()
        self.levels = []

    def set_level(self, level):
        self.levels.append(level)


class _SpawnedProcess:
    _next_pid = 1000

    def __init__(self, command):
        _SpawnedProcess._next_pid += 1
        self.pid = _SpawnedProcess._next_pid
        self.command = command
        self.returncode = None

    def poll(self):
        return self.returncode

    def wait(self):
        self.returncode = -9
        return self.returncode


def _write_config(path, command, **overrides):
    document = {
        "node_name": "cable_camera_manager",
        "node_namespace": "managed_nodes",
        "log_level": "info",
        "command": command,
        "working_directory": "/",
        "process_monitor_period_sec": 1,
        **overrides,
    }
    path.write_text(yaml.safe_dump(document), encoding="utf-8")
    return str(path)


def _lifecycle_wrapper(monkeypatch, config_path):
    """A wrapper with a real ManagedProcess; only the OS and rclpy are faked."""
    import iii_drone_supervision.managed_process as managed_process_module

    spawned = []

    def fake_popen(command, **kwargs):
        process = _SpawnedProcess(command)
        spawned.append(process)
        return process

    monkeypatch.setattr(managed_process_module.subprocess, "Popen", fake_popen)
    monkeypatch.setattr(managed_process_module.os, "killpg", lambda pid, sig: None)
    for transition in ("on_configure", "on_activate", "on_deactivate", "on_cleanup"):
        monkeypatch.setattr(
            f"iii_drone_supervision.managed_node_wrapper.Node.{transition}",
            lambda self, state: TransitionCallbackReturn.SUCCESS,
        )

    wrapper = ManagedNodeWrapper.__new__(ManagedNodeWrapper)
    wrapper._logger = _LevelLogger()
    wrapper.get_logger = lambda: wrapper._logger
    wrapper.create_timer = lambda period, callback: _Timer()
    wrapper.destroyed_subscriptions = []
    wrapper.destroy_subscription = wrapper.destroyed_subscriptions.append
    # As main() does when the wrapper process is launched at boot.
    wrapper.process_management_configuration = ProcessManagementConfiguration(config_path)
    wrapper.managed_process = ManagedProcess(wrapper.process_management_configuration, wrapper)
    wrapper.process_monitor_timer = None
    wrapper._error = False
    wrapper._process_monitor_active = False
    return wrapper, spawned


def _infos(wrapper):
    return [message for level, message in wrapper._logger.messages if level == "info"]


def test_cold_restart_starts_the_changed_command(tmp_path, monkeypatch):
    monkeypatch.setenv("III_TEST_DEVICE", "/dev/video0")
    config_path = _write_config(tmp_path / "cable_camera.yaml", "old_driver ${III_TEST_DEVICE}")
    wrapper, spawned = _lifecycle_wrapper(monkeypatch, config_path)

    assert ManagedNodeWrapper.on_configure(wrapper, None) == TransitionCallbackReturn.SUCCESS
    assert ManagedNodeWrapper.on_activate(wrapper, None) == TransitionCallbackReturn.SUCCESS
    assert spawned[-1].command == "old_driver /dev/video0"

    # The file changes on the host while the wrapper process keeps running.
    _write_config(tmp_path / "cable_camera.yaml", "new_driver --device ${III_TEST_DEVICE}")

    # Cold restart without a wrapper respawn: deactivate -> cleanup -> configure -> activate.
    assert ManagedNodeWrapper.on_deactivate(wrapper, None) == TransitionCallbackReturn.SUCCESS
    assert ManagedNodeWrapper.on_cleanup(wrapper, None) == TransitionCallbackReturn.SUCCESS
    assert ManagedNodeWrapper.on_configure(wrapper, None) == TransitionCallbackReturn.SUCCESS
    assert ManagedNodeWrapper.on_activate(wrapper, None) == TransitionCallbackReturn.SUCCESS

    assert spawned[-1].command == "new_driver --device /dev/video0"
    assert wrapper.process_management_configuration.command == "new_driver --device /dev/video0"
    infos = _infos(wrapper)
    assert f"Using process management configuration '{config_path}': command='new_driver --device /dev/video0'" in infos
    assert (
        "Process management command changed since the previous load: "
        "previous='old_driver /dev/video0', current='new_driver --device /dev/video0'"
    ) in infos


def test_warm_restart_starts_the_changed_command(tmp_path, monkeypatch):
    config_path = _write_config(tmp_path / "cable_camera.yaml", "old_driver")
    wrapper, spawned = _lifecycle_wrapper(monkeypatch, config_path)
    ManagedNodeWrapper.on_configure(wrapper, None)
    ManagedNodeWrapper.on_activate(wrapper, None)

    _write_config(tmp_path / "cable_camera.yaml", "new_driver", log_level="debug")

    # Warm restart: deactivate -> activate.
    assert ManagedNodeWrapper.on_deactivate(wrapper, None) == TransitionCallbackReturn.SUCCESS
    assert ManagedNodeWrapper.on_activate(wrapper, None) == TransitionCallbackReturn.SUCCESS

    assert [process.command for process in spawned] == ["old_driver", "new_driver"]
    assert any("previous='old_driver', current='new_driver'" in message for message in _infos(wrapper))
    assert any(message.endswith("fields changed since the previous load: log_level") for message in _infos(wrapper))
    assert wrapper._logger.levels  # the new log level is applied


def test_unchanged_file_logs_the_file_but_no_change(tmp_path, monkeypatch):
    config_path = _write_config(tmp_path / "tf.yaml", "launcher")
    wrapper, spawned = _lifecycle_wrapper(monkeypatch, config_path)

    ManagedNodeWrapper.on_activate(wrapper, None)

    assert spawned[-1].command == "launcher"
    assert f"Using process management configuration '{config_path}': command='launcher'" in _infos(wrapper)
    assert not any("changed since the previous load" in message for message in _infos(wrapper))


def test_a_broken_file_fails_the_start_instead_of_running_the_old_command(tmp_path, monkeypatch):
    config_path = _write_config(tmp_path / "cable_camera.yaml", "old_driver")
    wrapper, spawned = _lifecycle_wrapper(monkeypatch, config_path)
    ManagedNodeWrapper.on_activate(wrapper, None)
    ManagedNodeWrapper.on_deactivate(wrapper, None)

    (tmp_path / "cable_camera.yaml").write_text("node_name: [unterminated\n", encoding="utf-8")

    assert ManagedNodeWrapper.on_activate(wrapper, None) == TransitionCallbackReturn.FAILURE
    assert len(spawned) == 1
    assert wrapper.process_monitor_timer is None
    assert any(
        level == "error" and message.startswith(f"Cannot load process management configuration '{config_path}'")
        for level, message in wrapper._logger.messages
    )


def test_a_changed_node_identity_fails_the_start(tmp_path, monkeypatch):
    config_path = _write_config(tmp_path / "cable_camera.yaml", "driver")
    wrapper, spawned = _lifecycle_wrapper(monkeypatch, config_path)

    _write_config(tmp_path / "cable_camera.yaml", "driver", node_name="renamed_manager")

    assert ManagedNodeWrapper.on_activate(wrapper, None) == TransitionCallbackReturn.FAILURE
    assert spawned == []
    assert wrapper.process_management_configuration.node_name == "cable_camera_manager"
    assert any("changes the wrapper's node identity" in message for _, message in wrapper._logger.messages)


def test_a_changed_monitor_rebuilds_the_monitor_subscriptions(tmp_path, monkeypatch):
    monitor = {"type": "topic", "topic": "/old/image", "message_type": "sensor_msgs/msg/Image", "timeout_sec": 2}
    config_path = _write_config(tmp_path / "cable_camera.yaml", "driver", process_monitor_command=[monitor])
    created = []
    monkeypatch.setattr(
        ManagedProcess,
        "_create_subscription",
        lambda self, node, config, idx: created.append(config["topic"]) or f"subscription:{config['topic']}",
    )
    wrapper, _ = _lifecycle_wrapper(monkeypatch, config_path)
    process = wrapper.managed_process
    assert created == ["/old/image"]

    # Unchanged monitor: the subscription stays.
    process.reconfigure(ProcessManagementConfiguration(config_path))
    assert created == ["/old/image"] and wrapper.destroyed_subscriptions == []

    _write_config(
        tmp_path / "cable_camera.yaml", "driver",
        process_monitor_command=[{**monitor, "topic": "/new/image", "timeout_sec": 3}],
    )
    process.reconfigure(ProcessManagementConfiguration(config_path))

    assert wrapper.destroyed_subscriptions == ["subscription:/old/image"]
    assert created == ["/old/image", "/new/image"]
    assert process._monitor_topic_subscribers == ["subscription:/new/image"]
    assert process._monitor_topic_configs[0]["timeout_sec"] == 3
    assert process._last_monitor_message_ok_times == [None]


def test_a_started_process_is_not_reconfigured(tmp_path, monkeypatch):
    import pytest

    config_path = _write_config(tmp_path / "cable_camera.yaml", "driver")
    wrapper, _ = _lifecycle_wrapper(monkeypatch, config_path)
    ManagedNodeWrapper.on_activate(wrapper, None)

    with pytest.raises(RuntimeError, match="while it is started"):
        wrapper.managed_process.reconfigure(ProcessManagementConfiguration(config_path))


def test_a_transition_not_valid_in_the_current_state_is_refused_not_fatal():
    """rclpy raised from change_state (configure while ACTIVE) and the wrapper process ended."""
    from rclpy.lifecycle import TransitionCallbackReturn
    from iii_drone_supervision.managed_node_wrapper import ManagedNodeWrapper

    class _Machine:
        initialized = True
        current_state = (3, "active")

        def trigger_transition_by_id(self, transition_id, publish):
            raise RuntimeError("Transition is not registered.")

    wrapper = ManagedNodeWrapper.__new__(ManagedNodeWrapper)
    wrapper._state_machine = _Machine()
    assert wrapper._LifecycleNodeMixin__change_state(1) == TransitionCallbackReturn.FAILURE


def test_a_wrapper_ending_on_an_exception_stops_its_managed_process(monkeypatch):
    """SIM 2026-12-10: a wrapper ended on an exception and its wrapped launch
    (a session of its own) kept running next to the respawned one's."""
    import pytest
    from iii_drone_supervision import managed_node_wrapper as module

    cleaned = []

    class _Wrapper:
        def __init__(self, _configuration):
            pass

        def cleanup(self):
            cleaned.append(True)
            return True

        def destroy_node(self):
            pass

    def spin(_node):
        raise RuntimeError("Transition is not registered")

    monkeypatch.setattr(module.sys, "argv", ["managed_node_wrapper", "config.yaml"])
    monkeypatch.setattr(module.rclpy, "init", lambda **_kwargs: None)
    monkeypatch.setattr(module.rclpy, "spin", spin)
    monkeypatch.setattr(module, "ProcessManagementConfiguration", lambda _path: type("C", (), {"node_name": "tf"})())
    monkeypatch.setattr(module, "_start_debug_listener", lambda _name: None)
    monkeypatch.setattr(module, "ManagedNodeWrapper", _Wrapper)

    with pytest.raises(RuntimeError):
        module.main()
    assert cleaned == [True]
