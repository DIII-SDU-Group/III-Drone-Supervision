"""DownloadArmingLock: a PX4 log download holds arming at III's arming authority,
starts only once the authority confirms PX4 denies arming, and lets PX4 arm
right after."""

from iii_drone_supervision.arming_holds import AuthorityStatus, HeldEntry
from iii_drone_supervision.flight_data.arming_lock import HOLD_NAME, HOLD_REASON, DownloadArmingLock


class Clock:
    def __init__(self):
        self.now = 100.0

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds
        self.authority.tick()


class FakeAuthority:
    """The arming authority as the daemon's client sees it: a status about once
    a second; PX4 asks every ``ask_every`` s and is told about the holds."""

    def __init__(self, clock, *, registered=True, ask_every=3.0, reports=True, publishes=True):
        self.clock = clock
        clock.authority = self
        self.registered = registered
        self.ask_every = ask_every
        self.reports = reports
        self.publishes = publishes
        self.holds = {}  # owner -> [reason, reported]
        self.requests = 0
        self.next_ask = clock.now + ask_every
        self.status = None
        self.publish()

    def tick(self):
        if self.registered and self.reports and self.clock.now >= self.next_ask:
            self.next_ask = self.clock.now + self.ask_every
            self.requests += 1
            for hold in self.holds.values():
                hold[1] = True
        self.publish()

    def publish(self):
        if not self.publishes:
            return
        self.status = AuthorityStatus(
            received_at=self.clock.now,
            px4_registered=self.registered,
            px4_detail="registered with PX4" if self.registered else "waiting for PX4 on the DDS agent",
            px4_requests=self.requests,
            arming_denied=self.registered and any(hold[1] for hold in self.holds.values()),
            holds=tuple(HeldEntry(owner, hold[0], 0.0, 10.0, 10.0, hold[1]) for owner, hold in self.holds.items()),
        )


class FakeHolds:
    """The daemon's ArmingHolds over the fake authority (requests arrive at once)."""

    def __init__(self, authority, running=True):
        self.authority_ = authority
        self.running_ = running
        self.calls = []

    def owner(self, name):
        return f"system_daemon/{name}"

    def running(self):
        return self.running_

    def hold(self, name, reason):
        self.calls.append(("hold", name, reason))
        self.authority_.holds.setdefault(self.owner(name), [reason, False])
        self.authority_.publish()

    def release(self, name):
        self.calls.append(("release", name))
        self.authority_.holds.pop(self.owner(name), None)
        self.authority_.publish()

    def authority(self):
        return self.authority_.status


def make(clock, holds, **kwargs):
    return DownloadArmingLock(lambda: holds, monotonic=clock.monotonic, sleep=clock.sleep, poll_s=0.1, **kwargs)


def test_engage_waits_until_px4_was_told_and_release_until_px4_asked_again():
    clock = Clock()
    authority = FakeAuthority(clock, ask_every=3.0)
    holds = FakeHolds(authority)
    lock = make(clock, holds)
    started = clock.now
    assert lock.ready() is None
    assert lock.engage() is None
    # Confirmed only once PX4 asked after the hold was placed.
    assert clock.now - started >= 2.9
    assert holds.calls[0] == ("hold", HOLD_NAME, HOLD_REASON)
    assert lock.held() is None and lock.status()["acknowledged"] is True

    released_at = clock.now
    lock.release()
    assert holds.calls[-1] == ("release", HOLD_NAME)
    # Returned only once PX4 asked the authority after the release.
    assert clock.now - released_at >= 2.9
    assert lock.status()["engaged"] is False and lock.status()["detail"] == "released"


def test_no_download_without_a_registered_authority():
    clock = Clock()
    # III not booted: no status from the authority at all.
    silent = FakeAuthority(clock, publishes=False)
    lock = make(clock, FakeHolds(silent))
    refusal = lock.ready()
    assert "has not reported since the system daemon started" in refusal and "'iii system boot'" in refusal
    # A booted III is enough: no started stack needed.
    assert "'iii system start'" not in refusal
    assert "has not reported" in lock.engage()

    # The authority runs but PX4 is not there: it cannot hold, so no download.
    clock = Clock()
    unregistered = FakeAuthority(clock, registered=False)
    holds = FakeHolds(unregistered)
    lock = make(clock, holds)
    assert "not registered with PX4" in lock.ready()
    assert "not registered with PX4" in lock.engage()
    assert holds.calls == []  # nothing held to find out

    # A stale status: the authority stopped.
    clock = Clock()
    authority = FakeAuthority(clock)
    authority.publishes = False
    clock.now += 12.0
    assert "has not reported for 12 s" in make(clock, FakeHolds(authority)).ready()

    # No client at all.
    assert "arming hold client is not running" in DownloadArmingLock(lambda: None).ready()
    assert "arming hold client is not running" in make(Clock(), FakeHolds(FakeAuthority(Clock()), running=False)).ready()


def test_an_unconfirmed_hold_is_released_and_refused():
    clock = Clock()
    authority = FakeAuthority(clock, reports=False)  # registered, but PX4 never asks
    holds = FakeHolds(authority)
    lock = make(clock, holds, ack_timeout_s=10.0)
    refusal = lock.engage()
    assert "did not confirm within 10 s" in refusal
    assert "PX4 has not asked the arming authority since the hold was placed" in refusal
    assert holds.calls[-1] == ("release", HOLD_NAME)
    assert lock.status()["engaged"] is False
    started = clock.now
    lock.release()  # nothing to wait for
    assert clock.now == started


def test_held_follows_the_authority_and_release_is_bounded():
    clock = Clock()
    authority = FakeAuthority(clock)
    holds = FakeHolds(authority)
    lock = make(clock, holds, release_timeout_s=5.0)
    assert lock.engage() is None
    assert lock.held() is None
    # The DDS agent restarted: the registration is gone, the download must stop.
    authority.registered = False
    authority.publish()
    assert "not registered with PX4" in lock.held()
    authority.registered = True
    authority.publish()
    assert lock.held() is None
    # PX4 stops asking: the release waits at most release_timeout_s.
    authority.reports = False
    released_at = clock.now
    lock.release()
    assert 5.0 <= clock.now - released_at < 5.5
    assert "did not confirm" in lock.status()["detail"]
    assert lock.held() == "the hold is not placed"
