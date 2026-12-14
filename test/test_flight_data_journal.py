from datetime import datetime, timezone
import subprocess

from iii_drone_supervision.flight_data.journal import JournalCopier


SINCE = datetime(2026, 12, 2, 14, 2, 10, tzinfo=timezone.utc)


class FakeJournal:
    def __init__(self):
        self.calls = []
        self.outputs = []
        self.returncode = 0

    def __call__(self, command, **kwargs):
        self.calls.append(command)
        stdout = self.outputs.pop(0) if self.outputs else "-- No entries --\n"
        return subprocess.CompletedProcess(command, self.returncode, stdout=stdout, stderr="")


def test_copies_new_lines_with_a_per_flight_cursor(tmp_path):
    journal = FakeJournal()
    copier = JournalCopier({"system_daemon": "iii-system-daemon.service"}, run=journal, journalctl="journalctl")
    logs = tmp_path / "flight" / "logs"
    logs.parent.mkdir()
    journal.outputs = [
        "2026-12-02T14:02:11 a\n2026-12-02T14:02:12 b\n-- cursor: s=1\n",
        "-- Boot abc --\n2026-12-02T14:02:40 c\n-- cursor: s=2\n",
    ]

    copier.copy_into(logs, SINCE)
    copier.copy_into(logs, SINCE)

    assert journal.calls[0][-2:] == ["--since", "2026-12-02 14:02:10 UTC"]
    assert journal.calls[0][:3] == ["journalctl", "--unit", "iii-system-daemon.service"]
    assert journal.calls[1][-2:] == ["--after-cursor", "s=1"]
    assert (logs / "journal" / "system_daemon.log").read_text() == (
        "2026-12-02T14:02:11 a\n2026-12-02T14:02:12 b\n2026-12-02T14:02:40 c\n"
    )
    assert (logs / "journal" / ".system_daemon.cursor").read_text() == "s=2\n"

    # The next flight has its own cursor: it starts from its own start.
    (tmp_path / "next").mkdir()
    copier.copy_into(tmp_path / "next" / "logs", SINCE)
    assert journal.calls[2][-2] == "--since"


def test_failure_and_no_entries_write_nothing(tmp_path):
    journal = FakeJournal()
    copier = JournalCopier(run=journal, journalctl="journalctl")
    copier.copy_into(tmp_path, SINCE)
    assert len(journal.calls) == 4  # every default unit, the kernel's ring buffer included
    assert not (tmp_path / "journal" / "runtime_api.log").exists()
    journal.returncode = 1
    journal.outputs = ["x\n-- cursor: s=9\n"]
    copier.copy_into(tmp_path, SINCE)
    assert not (tmp_path / "journal" / ".runtime_api.cursor").exists()


def test_without_journalctl_nothing_happens(tmp_path):
    journal = FakeJournal()
    copier = JournalCopier(run=journal, journalctl="")
    assert not copier.available
    copier.copy_into(tmp_path, SINCE)
    assert journal.calls == [] and not (tmp_path / "journal").exists()


def test_a_raising_journalctl_never_escapes(tmp_path):
    def boom(command, **kwargs):
        raise subprocess.TimeoutExpired(command, 10)

    JournalCopier(run=boom, journalctl="journalctl").copy_into(tmp_path, SINCE)


def test_a_copy_into_a_moved_flight_never_recreates_it(tmp_path):
    journal = FakeJournal()
    copier = JournalCopier({"system_daemon": "iii-system-daemon.service"}, run=journal, journalctl="journalctl")
    # The flight was re-dated (renamed) after this copy was asked for.
    moved = tmp_path / "2026-10-12_07-37-42Z" / "logs"
    copier.copy_into(moved, SINCE)
    assert journal.calls == [] and not moved.parent.exists()
