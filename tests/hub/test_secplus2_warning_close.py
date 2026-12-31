"""The warning close as a whole board: every close ratgdo makes goes through the opener's auto close timer,
which beeps and flashes before it closes the door, and the timer is off again however it ends.

AutoCloseOpener follows docs/security-plus-2.md. What no test here can tell is whether an opener takes a time
under a minute, and whether it counts from a time set with the door open."""

from __future__ import annotations

import ctypes
from pathlib import Path

import pytest

from tests.door_control.door import (
    DOOR_ACTION,
    GET_STATUS,
    OBST_1,
    TTC_ACTION,
    TTC_CLOSING_ALERT,
    TTC_COUNTDOWN,
    TTC_DISABLED,
    TTC_ENABLED_COUNTING,
    TTC_ENABLED_READY,
    TTC_GET_LIMIT,
    TTC_GET_STATE,
    TTC_INITIALIZING_DISABLED,
    TTC_LIMIT,
    TTC_SET_LIMIT,
    TTC_STATE,
)

from .firmware import CLOSED, CLOSING, OPEN, OPENING, STOPPED, boot, secplus_yaml
from .test_secplus2 import ANSWERS, BEAM_CLEAR, STATUS, SYNC_MS, Opener, Packet

YAML = (
    secplus_yaml(
        "secplusv2",
        """  on_warning_close:
    - text_sensor.template.publish: {id: warning, state: !lambda return status;}
    - lambda: if (problem) id(problems).publish_state(id(problems).state + status + "|");
""",
    )
    + """
sensor:
  - {platform: ratgdo, type: openings, id: openings, name: Openings}
number:
  - {platform: ratgdo, type: client_id, name: Client ID}
  - {platform: ratgdo, type: rolling_code_counter, name: Rolling code}
  - platform: template
    name: Delay
    min_value: 1
    max_value: 60
    step: 1
    initial_value: 3
    optimistic: true
    restore_value: true
    on_value:
      - lambda: id(hub).set_warning_close_seconds(x);
switch:
  - {platform: ratgdo, type: hold_auto_close, name: Hold}
  - platform: template
    name: Warn
    optimistic: true
    restore_mode: RESTORE_DEFAULT_ON
    turn_on_action:
      - lambda: id(hub).set_warn_before_closing(true);
    turn_off_action:
      - lambda: id(hub).set_warn_before_closing(false);
select:
  - {platform: ratgdo, type: ttc_limit, name: Auto close time}
cover:
  - {platform: ratgdo, name: Door}
text_sensor:
  - {platform: ratgdo, type: ttc_state, name: Auto close}
  - {platform: template, id: warning, name: Warning}
  - {platform: template, id: problems, name: Problems}
"""
)

ALERT_MS = 8000
TRAVEL_MS = 12000
DISABLE = Packet(TTC_ACTION, 1, 5)
ACK = Packet(TTC_STATE, 1, 1)


def set_limit(seconds: int) -> Packet:
    return Packet(TTC_SET_LIMIT, 1, 0, seconds)


class AutoCloseOpener(Opener):
    """An opener with its auto close timer. The flags are what can go wrong."""

    def __init__(self, firmware: ctypes.CDLL, door: int = OPEN) -> None:
        super().__init__(firmware, dict(ANSWERS))
        self.door = door
        self.ttc = TTC_DISABLED
        self.limit = 0
        self.minimum = 1  # a shorter time becomes this one
        self.starts = True  # counts from a time set with the door open
        self.ignores_off = 0  # how many "off" it misses
        self.reports_counting = True
        self.loses_replies = 0  # how many answers to our state queries get lost
        self.due: list[tuple[int, str]] = []
        self.answered = False
        self.beeped_ms = 0
        self.closed_by_timer = 0
        self.answers[Packet(GET_STATUS)] = self.status()
        del self.answers[Packet(TTC_GET_STATE, 1)]
        del self.answers[Packet(TTC_GET_LIMIT, 1)]

    def status(self) -> Packet:
        return Packet(STATUS, self.door, BEAM_CLEAR, 0)

    def say(self, *packet: int) -> None:
        self.put(self.wire(Packet(*packet)))

    def move(self, door: int) -> AutoCloseOpener:
        self.door = door
        self.answers[Packet(GET_STATUS)] = self.status()
        self.put(self.wire(self.status()))
        if door == CLOSING:
            self.at(TRAVEL_MS, "closed")
        return self

    def at(self, ms: int, what: str) -> None:
        self.due.append((self.now + ms, what))

    def drop(self, *what: str) -> None:
        self.due = [entry for entry in self.due if entry[1] not in what]

    def state(self, ttc: int) -> None:
        self.ttc = ttc
        self.say(TTC_STATE, 0, ttc)

    def count(self) -> None:
        """The countdown starts: the time left, the check for a wall control, then the state."""
        self.answered = False
        self.say(TTC_COUNTDOWN, 0, 0, self.limit)
        self.say(TTC_GET_STATE)
        self.ttc = TTC_ENABLED_COUNTING
        if self.reports_counting:
            self.at(200, "counting")
        self.at(self.limit * 1000, "zero")

    def heard(self, data: bytes) -> None:
        before = len(self.received)
        super().heard(data)
        for packet in self.received[before:]:
            if packet.command == TTC_SET_LIMIT:
                self.limit = max(packet.byte2, self.minimum)
                self.ttc = TTC_ENABLED_READY
                if self.starts and self.door == OPEN:
                    self.count()
            elif packet == DISABLE:
                if self.ignores_off:
                    self.ignores_off -= 1
                    continue
                self.drop("zero", "alert over", "counting")
                self.ttc = TTC_DISABLED
            elif packet == ACK:
                self.answered = True
            elif packet == Packet(TTC_GET_STATE, 1):
                if self.loses_replies:
                    self.loses_replies -= 1
                    continue
                self.say(TTC_STATE, 0, self.ttc)
            elif packet == Packet(TTC_GET_LIMIT, 1):
                self.say(TTC_LIMIT, 0, 0, self.limit)
            elif packet.command == DOOR_ACTION and packet.byte1 == 1:
                self.pressed(packet.nibble)

    def pressed(self, action: int) -> None:
        if action in (0, 2) and self.door == OPEN:
            self.drop("zero", "alert over")
            self.move(CLOSING)
        elif action in (1, 2) and self.door == CLOSED:
            self.move(OPENING)

    def wait(self, ms: int) -> AutoCloseOpener:
        end = self.now + ms
        while self.now < end:
            super().wait(1)
            for entry in [entry for entry in self.due if entry[0] <= self.now]:
                self.due.remove(entry)
                self.happens(entry[1])
        return self

    def happens(self, what: str) -> None:
        if what == "counting":
            self.say(TTC_STATE, 0, TTC_ENABLED_COUNTING)
        elif what == "zero" and not self.answered:
            self.state(TTC_DISABLED)
        elif what == "zero":
            self.state(TTC_CLOSING_ALERT)
            self.at(ALERT_MS, "alert over")
        elif what == "alert over":
            self.beeped_ms += ALERT_MS
            self.closed_by_timer += 1
            self.ttc = TTC_ENABLED_READY
            self.move(CLOSING)
        elif what == "closed" and self.door == CLOSING:
            self.move(CLOSED)

    # What the tests look at
    def sent(self, command: int) -> list[Packet]:
        return [packet for packet in self.received if packet.command == command]

    def sent_ms(self, packet: Packet) -> list[int]:
        return [
            ms
            for ms, sent in zip(self.received_ms, self.received, strict=True)
            if sent == packet
        ]

    @property
    def presses(self) -> list[Packet]:
        return [packet for packet in self.sent(DOOR_ACTION) if packet.byte1 == 1]

    @property
    def status_text(self) -> str:
        return self.text("Warning")

    @property
    def problems(self) -> list[str]:
        return self.text("Problems").split("|")[:-1]


@pytest.fixture
def opener(firmware: ctypes.CDLL) -> AutoCloseOpener:
    opener = AutoCloseOpener(firmware).wait(SYNC_MS)
    opener.received.clear()
    opener.received_ms.clear()
    assert firmware.door_state() == OPEN
    return opener


def assert_timer_off(opener: AutoCloseOpener) -> None:
    assert opener.ttc == TTC_DISABLED
    assert opener.text("Auto close") == "Disabled"


@pytest.mark.parametrize("command", [("Door", 0), ("Toggle", 1)])
def test_a_close_warns_first(opener: AutoCloseOpener, command: tuple[str, int]) -> None:
    opener.command(*command).wait(60_000)
    assert opener.sent(TTC_SET_LIMIT) == [set_limit(3)]
    assert opener.beeped_ms == ALERT_MS
    assert opener.presses == []
    assert opener.firmware.door_state() == CLOSED
    assert_timer_off(opener)
    assert (opener.status_text, opener.problems) == ("Closed", [])
    assert opener.sent(TTC_ACTION) == [DISABLE]


def test_the_steps_shown(opener: AutoCloseOpener) -> None:
    opener.command("Door", 0).wait(1000)
    assert opener.status_text == "Starting the warning"
    opener.wait(3000)
    assert opener.status_text == "Warning: the door is about to close"
    assert opener.firmware.door_state() == OPEN
    opener.wait(ALERT_MS)
    assert opener.status_text == "Closing"
    assert opener.sent(TTC_ACTION) == []  # not while the door moves


def test_the_delay_is_the_time_sent(opener: AutoCloseOpener) -> None:
    opener.command("Delay", 8).command("Door", 0).wait(40_000)
    assert opener.sent(TTC_SET_LIMIT) == [set_limit(8)]
    assert opener.firmware.door_state() == CLOSED


def test_the_check_is_answered_without_a_counting_report(
    opener: AutoCloseOpener,
) -> None:
    opener.reports_counting = False
    opener.command("Door", 0).wait(40_000)
    assert opener.closed_by_timer == 1


def test_switch_off_closes_at_once(opener: AutoCloseOpener) -> None:
    opener.command("Warn", 0).command("Door", 0).wait(1000)
    assert len(opener.presses) == 1
    assert opener.sent(TTC_SET_LIMIT) == []
    assert opener.firmware.door_state() == CLOSING


def test_a_second_close_changes_nothing(opener: AutoCloseOpener) -> None:
    opener.command("Door", 0).wait(5000).command("Door", 0).wait(40_000)
    assert opener.sent(TTC_SET_LIMIT) == [set_limit(3)]
    assert opener.presses == []
    assert opener.firmware.door_state() == CLOSED


def test_opening_is_as_before(firmware: ctypes.CDLL) -> None:
    opener = AutoCloseOpener(firmware, CLOSED).wait(SYNC_MS)
    opener.received.clear()
    opener.command("Door", 1).wait(1000)
    assert firmware.door_state() == OPENING
    assert opener.sent(TTC_SET_LIMIT) == opener.sent(TTC_ACTION) == []


@pytest.mark.parametrize("after_ms", [1000, 6000])
@pytest.mark.parametrize("command", [("Door", 1), ("Toggle", 1), ("stop", 0)])
def test_open_stop_and_toggle_call_it_off(
    opener: AutoCloseOpener, command: tuple[str, int], after_ms: int
) -> None:
    opener.command("Door", 0).wait(after_ms)
    if command[0] == "stop":
        opener.firmware.stop_door()
    else:
        opener.command(*command)
    opener.wait(60_000)
    assert opener.closed_by_timer == 0
    assert opener.firmware.door_state() == OPEN
    assert_timer_off(opener)
    assert (opener.status_text, opener.problems) == ("Cancelled", [])


def test_a_wall_press_calls_it_off(opener: AutoCloseOpener) -> None:
    opener.command("Door", 0).wait(5000).send(DOOR_ACTION, 2, 1, 1)
    opener.wait(60_000)
    assert opener.closed_by_timer == 0
    assert_timer_off(opener)


def test_a_blocked_beam_calls_it_off(opener: AutoCloseOpener) -> None:
    opener.command("Door", 0).wait(5000).send(OBST_1, 0, 0, 0x08)
    opener.wait(60_000)
    assert opener.closed_by_timer == 0
    assert_timer_off(opener)
    assert opener.problems == ["Not closed: something blocked the sensor beam"]


def test_a_door_that_goes_back_up_turns_the_timer_off(opener: AutoCloseOpener) -> None:
    opener.command("Door", 0).wait(15_000)
    assert opener.firmware.door_state() == CLOSING
    opener.move(OPENING).wait(10_000).move(OPEN).wait(120_000)
    assert opener.closed_by_timer == 1  # no second time
    assert_timer_off(opener)
    assert opener.problems == ["Not closed: the door stopped or went back up"]


def test_an_opener_that_does_not_count(opener: AutoCloseOpener) -> None:
    opener.starts = False
    opener.command("Door", 0).wait(60_000)
    assert opener.sent(TTC_SET_LIMIT) == [set_limit(3)]  # asked once
    assert opener.firmware.door_state() == OPEN
    assert_timer_off(opener)
    assert opener.problems == ["Not closed: the opener did not start its timer"]


def test_an_opener_that_takes_a_minute_at_least(opener: AutoCloseOpener) -> None:
    opener.minimum = 60
    opener.command("Door", 0).wait(120_000)
    assert opener.closed_by_timer == 0
    assert_timer_off(opener)
    assert opener.problems == ["Not closed: the opener did not take so short a time"]


@pytest.mark.parametrize("missed", [1, 4])
def test_off_is_sent_until_the_opener_reports_it(
    opener: AutoCloseOpener, missed: int
) -> None:
    opener.ignores_off = missed
    opener.command("Door", 0).wait(80_000)
    tries = opener.sent_ms(DISABLE)
    assert len(tries) == missed + 1
    gaps = [b - a for a, b in zip(tries, tries[1:], strict=False)]
    assert gaps == pytest.approx([5000] * missed, abs=250)
    assert_timer_off(opener)
    assert (opener.status_text, opener.problems) == ("Closed", [])


@pytest.mark.parametrize("lost", [1, 2, 5])
def test_no_second_off_once_the_opener_reported_it(
    opener: AutoCloseOpener, lost: int
) -> None:
    """From an opener's log: it reported off unasked, the answer to the read-back was lost, and the
    second "off" made it beep."""
    opener.command("Door", 0).wait(20_000)
    opener.loses_replies = lost
    while not opener.sent(TTC_ACTION):
        opener.wait(50)
    opener.wait(300).state(TTC_DISABLED)
    opener.wait(1000)
    assert opener.status_text == "Closing"  # not taken as the answer to a read-back
    opener.wait(20_000)
    assert opener.sent(TTC_ACTION) == [DISABLE]
    assert_timer_off(opener)
    assert (opener.status_text, opener.problems) == ("Closed", [])


def test_a_lost_answer_is_asked_for_again_before_another_off(
    opener: AutoCloseOpener,
) -> None:
    opener.command("Door", 0).wait(20_000)
    opener.loses_replies = 1
    opener.wait(20_000)
    assert opener.sent(TTC_ACTION) == [DISABLE]
    assert opener.status_text == "Closed"


def test_without_any_report_off_goes_out_again(opener: AutoCloseOpener) -> None:
    opener.command("Door", 0).wait(20_000)
    opener.loses_replies = 3
    opener.wait(20_000)
    assert opener.sent(TTC_ACTION) == [DISABLE] * 2
    assert opener.status_text == "Closed"


def test_a_timer_reported_on_again_gets_another_off(opener: AutoCloseOpener) -> None:
    opener.command("Door", 0).wait(20_000)
    opener.loses_replies = 3
    while not opener.sent(TTC_ACTION):
        opener.wait(50)
    opener.wait(300).state(TTC_DISABLED)
    opener.wait(1000).state(TTC_ENABLED_READY)
    opener.wait(20_000)
    assert opener.sent(TTC_ACTION) == [DISABLE] * 2
    assert_timer_off(opener)


def test_a_timer_that_stays_on_is_reported(opener: AutoCloseOpener) -> None:
    opener.ignores_off = 8
    opener.command("Door", 0).wait(60_000)
    still_on = "The opener's auto close timer may still be on"
    assert opener.problems == [still_on]
    # No other close until it is off
    opener.command("Door", 0).wait(1000)
    assert opener.sent(TTC_SET_LIMIT) == [set_limit(3)]
    opener.wait(240_000)
    tries = opener.sent_ms(DISABLE)
    assert [b - a for a, b in zip(tries, tries[1:], strict=False)] == pytest.approx(
        [5000] * 5 + [60_000] * 3, abs=250
    )
    assert opener.problems[-1] == "The opener's auto close timer is off again"
    assert_timer_off(opener)


def test_a_door_that_opens_gets_a_try_at_once(opener: AutoCloseOpener) -> None:
    opener.ignores_off = 6
    opener.command("Door", 0).wait(70_000)
    opener.received.clear()
    opener.received_ms.clear()
    start = opener.now
    opener.command("Door", 1).wait(3000)
    assert opener.firmware.door_state() == OPENING
    assert [ms - start < 1000 for ms in opener.sent_ms(DISABLE)] == [True]
    assert_timer_off(opener)


@pytest.mark.parametrize("off_s", [0, 5, 12])
def test_a_restart_halfway_turns_the_timer_off(
    library: Path, tmp_path: Path, off_s: int
) -> None:
    """The power goes, so nothing more is saved, and the timer stays on."""
    with boot(library, tmp_path) as firmware:
        opener = AutoCloseOpener(firmware).wait(SYNC_MS)
        opener.command("Door", 0).wait(500 + off_s * 1000)
        assert opener.sent(TTC_SET_LIMIT)
        assert opener.sent(TTC_ACTION) == []
    with boot(library, tmp_path) as firmware:
        opener = AutoCloseOpener(firmware, CLOSED)
        opener.ttc = TTC_ENABLED_READY
        opener.wait(15_000)
        assert opener.sent(TTC_ACTION) == [DISABLE]
        assert_timer_off(opener)
        assert opener.status_text == "A timer left by a restart was turned off"
    with boot(library, tmp_path) as firmware:
        opener = AutoCloseOpener(firmware, CLOSED).wait(15_000)
        assert opener.sent(TTC_ACTION) == []  # done with


def test_a_countdown_left_by_a_restart_does_not_close(
    library: Path, tmp_path: Path
) -> None:
    with boot(library, tmp_path) as firmware:
        AutoCloseOpener(firmware).wait(SYNC_MS).command("Door", 0).wait(300)
    with boot(library, tmp_path) as firmware:
        opener = AutoCloseOpener(firmware)
        opener.limit = 30
        opener.at(2000, "zero")
        opener.count()
        opener.wait(60_000)
        assert opener.sent(TTC_STATE) == []
        assert opener.closed_by_timer == 0
        assert_timer_off(opener)


REFUSALS = [
    pytest.param(lambda o: o.move(STOPPED), "the door is not fully open", id="partly"),
    pytest.param(
        lambda o: o.send(OBST_1, 0, 0, 0x08),
        "something blocks the sensor beam",
        id="beam",
    ),
    pytest.param(
        lambda o: o.state(TTC_ENABLED_READY), "Auto close time has to be Off", id="on"
    ),
    pytest.param(
        lambda o: o.state(TTC_INITIALIZING_DISABLED),
        "the opener's timer cannot run now (beam or power)",
        id="init",
    ),
]


@pytest.mark.parametrize(("make", "why"), REFUSALS)
@pytest.mark.parametrize("command", [("Door", 0), ("Toggle", 1)])
def test_a_close_that_cannot_warn_is_refused(
    opener: AutoCloseOpener, make, why: str, command: tuple[str, int]
) -> None:
    make(opener)
    opener.wait(200)
    opener.command(*command).wait(30_000)
    assert opener.presses == opener.sent(TTC_SET_LIMIT) == []
    assert opener.problems == [f"Not closed: {why}"]


def test_a_partial_close_is_refused(opener: AutoCloseOpener) -> None:
    opener.command("Door", 0.5).wait(5000)
    assert opener.presses == opener.sent(TTC_SET_LIMIT) == []
    assert opener.problems == ["Not moved: a partial close cannot give the warning"]


def test_a_busy_line_leaves_the_door_open(opener: AutoCloseOpener) -> None:
    opener.line_busy().command("Door", 0).wait(15_000)
    opener.line_busy(False).wait(30_000)
    assert opener.sent(TTC_SET_LIMIT) == []
    assert opener.problems == ["Not closed: the opener's line is busy"]
    # and the next one works
    opener.command("Door", 0).wait(40_000)
    assert opener.firmware.door_state() == CLOSED


def test_one_called_off_before_it_went_out(opener: AutoCloseOpener) -> None:
    opener.line_busy().command("Door", 0).wait(1000).command("Toggle")
    opener.line_busy(False).wait(30_000)
    assert opener.sent(TTC_SET_LIMIT) == opener.sent(TTC_ACTION) == opener.presses == []
    assert opener.status_text == "Cancelled"


def test_the_beam_is_checked_again_as_it_goes_out(opener: AutoCloseOpener) -> None:
    opener.line_busy().command("Door", 0).wait(500)
    opener.send(OBST_1, 0, 0, 0x08).line_busy(False).wait(30_000)
    assert opener.sent(TTC_SET_LIMIT) == []


def test_auto_close_settings_wait_for_the_end(opener: AutoCloseOpener) -> None:
    opener.command("Door", 0).wait(2000).command("Hold", 1).command(
        "Auto close time", 3
    )
    opener.wait(60_000)
    assert opener.sent(TTC_SET_LIMIT) == [set_limit(3)]
    assert opener.sent(TTC_ACTION) == [DISABLE]


def test_the_stock_auto_close_still_answers(opener: AutoCloseOpener) -> None:
    """Set with the door closed, as the select does it."""
    opener.move(CLOSED).wait(500)
    opener.command("Auto close time", 1).wait(5000)
    assert opener.sent(TTC_SET_LIMIT) == [set_limit(60)]
    opener.received.clear()
    opener.move(OPENING).wait(100).move(OPEN)
    opener.count()
    opener.wait(1000)
    assert opener.sent(TTC_STATE) == [ACK]
    opener.wait(70_000)
    assert opener.closed_by_timer == 1
