import os

from iii_drone_supervision.flight_data.node_logs import FlightLogRouter


def test_whole_lines_go_to_the_entity_log(tmp_path):
    router = FlightLogRouter(tmp_path / "a" / "logs")
    router.write("tf", "one\ntw")
    path = tmp_path / "a" / "logs" / "tf" / "output.log"
    assert path.read_text() == "one\n"
    router.write("tf", b"o\nthree\n")
    assert path.read_text() == "one\ntwo\nthree\n"
    assert router.log_path("tf") == path


def test_switch_never_splits_a_line(tmp_path):
    router = FlightLogRouter(tmp_path / "a" / "logs")
    router.write("tf", "before\nhalf-")
    router.switch(tmp_path / "b" / "logs")
    router.write("tf", "line\nafter\n")
    router.write("mmwave", "m\n")
    assert (tmp_path / "a" / "logs" / "tf" / "output.log").read_text() == "before\n"
    assert (tmp_path / "b" / "logs" / "tf" / "output.log").read_text() == "half-line\nafter\n"
    assert (tmp_path / "b" / "logs" / "mmwave" / "output.log").read_text() == "m\n"
    assert not (tmp_path / "a" / "logs" / "mmwave").exists()
    assert router.logs_dir == tmp_path / "b" / "logs"


def test_close_writes_partial_lines(tmp_path):
    router = FlightLogRouter(tmp_path)
    router.write("tf", "no newline")
    router.close()
    router.write("tf", "ignored\n")
    assert (tmp_path / "tf" / "output.log").read_text() == "no newline\n"


def test_periodic_fsync(tmp_path, monkeypatch):
    now = [0.0]
    synced = []
    real_fsync = os.fsync
    monkeypatch.setattr(os, "fsync", lambda fd: synced.append(fd) or real_fsync(fd))
    router = FlightLogRouter(tmp_path, clock=lambda: now[0], fsync_period_s=2.0)
    router.write("tf", "a\n")
    assert synced == []
    now[0] = 2.5
    router.write("tf", "b\n")
    assert len(synced) == 1
    router.write("tf", "c\n")
    router.sync()
    assert len(synced) == 2


def test_file_is_bounded(tmp_path):
    router = FlightLogRouter(tmp_path, max_bytes_per_file=2048)
    for index in range(200):
        router.write("tf", f"line {index:04d} " + "x" * 20 + "\n")
    router.close()
    text = (tmp_path / "tf" / "output.log").read_text()
    assert len(text.encode()) <= 2048
    assert text.rstrip().endswith("line 0199 " + "x" * 20)
    assert "Older log output removed" in text


def test_endless_partial_line_is_written_eventually(tmp_path):
    router = FlightLogRouter(tmp_path)
    router.write("tf", "x" * (70 * 1024))
    assert (tmp_path / "tf" / "output.log").stat().st_size == 70 * 1024 + 1


def test_unsafe_entity_names(tmp_path):
    router = FlightLogRouter(tmp_path)
    router.write("../evil", "x\n")
    assert (tmp_path / ".._evil" / "output.log").exists()
