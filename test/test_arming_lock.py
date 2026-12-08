"""DownloadArmingLock: PX4 refuses arming while a PX4 log downloads, and arms right after."""

from iii_drone_supervision.flight_data.arming_lock import DownloadArmingLock


class Clock:
    def __init__(self):
        self.now = 100.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class FakeInputs:
    """The arming check answers PX4 ``answer_after`` s after the lock changed."""

    def __init__(self, clock, answer_after=1.0, answers=True):
        self.clock = clock
        self.answer_after = answer_after
        self.answers = answers
        self.published = []
        self._changed_at = None
        self._ack = None

    def set_download_lock(self, token):
        self.published.append(token)
        self._changed_at = self.clock.now

    def arming_check_ack(self):
        if self.answers and self._changed_at is not None and self.clock.now >= self._changed_at + self.answer_after:
            token = self.published[-1]
            if self._ack is None or self._ack[0] != token:
                self._ack = (token, self.clock.now)
        return self._ack


def make(clock, inputs, **kwargs):
    return DownloadArmingLock(lambda: inputs, monotonic=clock.monotonic, sleep=clock.sleep, poll_s=0.1, **kwargs)


def test_engage_waits_for_the_refusal_and_release_for_the_answer_that_allows_arming():
    clock = Clock()
    inputs = FakeInputs(clock, answer_after=2.0)
    lock = make(clock, inputs)
    assert lock.engage() is None
    token = inputs.published[-1]
    assert token != 0 and lock.held() is None and lock.status()["acknowledged"] is True

    released_at = clock.now
    lock.release()
    # Returned only once the arming check answered PX4 without refusing.
    assert inputs.published[-1] == 0
    assert inputs.arming_check_ack()[0] == 0
    assert clock.now - released_at >= 2.0
    assert lock.status() == {"engaged": False, "acknowledged": False, "ack_age_seconds": 0.0, "detail": "released"}


def test_release_is_bounded_when_the_arming_check_stops_answering():
    clock = Clock()
    inputs = FakeInputs(clock, answer_after=1.0)
    lock = make(clock, inputs, release_timeout_s=5.0)
    assert lock.engage() is None
    inputs.answers = False
    released_at = clock.now
    lock.release()
    assert 5.0 <= clock.now - released_at < 5.5
    assert "did not confirm" in lock.status()["detail"]


def test_release_without_a_refusal_or_without_waiting_returns_at_once():
    clock = Clock()
    inputs = FakeInputs(clock, answers=False)
    lock = make(clock, inputs, ack_timeout_s=3.0)
    # Never confirmed: engage gives up and releases without waiting.
    assert "did not confirm" in lock.engage()
    assert inputs.published[-1] == 0
    started = clock.now
    lock.release()
    assert clock.now == started

    inputs.answers = True
    assert lock.engage() is None
    started = clock.now
    lock.release(wait=False)
    assert clock.now == started and inputs.published[-1] == 0


def test_ready_only_while_the_arming_check_answers_px4():
    clock = Clock()
    inputs = FakeInputs(clock, answers=False)
    lock = make(clock, inputs, held_timeout_s=10.0)
    # III not booted and started: the mission executor's arming check never answered.
    refusal = lock.ready()
    assert "has not answered PX4 since the system daemon started" in refusal
    assert "'iii system boot', then 'iii system start'" in refusal
    assert inputs.published == []  # nothing was engaged to find out
    # It answers PX4 (0: not refusing) every 3 s while it runs.
    inputs._ack = (0, clock.now)
    assert lock.ready() is None
    clock.now += 12.0
    assert "has not answered PX4 for 12 s" in lock.ready()
    assert "ROS node is not running" in DownloadArmingLock(lambda: None).ready()
