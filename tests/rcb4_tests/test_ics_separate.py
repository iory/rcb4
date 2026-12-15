"""Tests for separating ICS servos that share an ID, on a simulated line."""

import math
import random
import statistics

import pytest

from rcb4 import ics_separate
from rcb4.protocol import ics as protocol

NOMINAL = 1250000
#: Share of fast bytes a simulated servo takes inside the plateau.
TAKEN = 0.4
#: The plateau measured on two KRS servos: always below, never above.
PLATEAU = (0.045, 0.09)
#: At 115200 bps there is no plateau: each servo stops taking bytes around
#: its own speed (they differed by 0.4 %), within about this much.
EDGE = 0.045
EDGE_SPREAD = 0.002
EDGE_WIDTH = 0.0008


class FakeServo:
    """A servo with its own calibration bytes."""

    def __init__(self, servo_id, rng, baudrate):
        self.servo_id = servo_id
        self.baudrate = baudrate
        self.edge = rng.gauss(EDGE, EDGE_SPREAD)
        eeprom = [rng.randrange(16) for _ in range(protocol.EEPROM_BYTES)]
        eeprom[0], eeprom[1] = ics_separate.EEPROM_HEADER
        self.eeprom = eeprom


class FakeLine:
    """Servos on one line; replies of several are ORed, as measured."""

    def __init__(self, ids, seed=0, plateau=PLATEAU, baudrate=NOMINAL, parked=()):
        self.rng = random.Random(seed)
        self.servos = [FakeServo(i, self.rng, baudrate) for i in ids]
        self.servos += [FakeServo(i, self.rng, ics_separate.PARK_BAUDRATE) for i in parked]
        self.baudrate = baudrate
        self.plateau = plateau
        self.id_writes = 0

    def fast_baudrates(self):
        return ics_separate.fast_baudrates(self.baudrate)

    def _takes(self, fast_baudrate, servo):
        if fast_baudrate is None:
            return True
        offset = fast_baudrate / self.baudrate - 1
        if self.baudrate == ics_separate.WORK_BAUDRATE:
            chance = 1 / (1 + math.exp((offset - servo.edge) / EDGE_WIDTH))
            return self.rng.random() < chance
        if offset < self.plateau[0]:
            return True
        if offset > self.plateau[1]:
            return False
        return self.rng.random() < TAKEN

    def set_baudrate(self, baudrate):
        self.baudrate = baudrate

    def _listening(self):
        return [s for s in self.servos if s.baudrate == self.baudrate]

    def answers(self, servo_id, spaced=False):
        return any(s.servo_id == servo_id for s in self._listening())

    def write_eeprom(self, servo_id, values, spaced=False):
        targets = [s for s in self._listening() if s.servo_id == servo_id]
        assert len(targets) == 1, "an EEPROM write must reach exactly one servo"
        codes = {code: rate for rate, code in protocol.EEPROM_BAUD_CODES.items()}
        targets[0].eeprom = list(values)
        targets[0].servo_id = protocol.eeprom_value(values, "id")
        targets[0].baudrate = codes[protocol.eeprom_value(values, "baud")]
        return True

    def read_eeprom(self, servo_id, fast_baudrate=None):
        replying = [s for s in self._listening()
                    if s.servo_id == servo_id and self._takes(fast_baudrate, s)]
        if not replying:
            return None
        values = [0] * protocol.EEPROM_BYTES
        for servo in replying:
            values = [a | b for a, b in zip(values, servo.eeprom)]
        return values

    def write_id(self, new_id, fast_baudrate=None):
        self.id_writes += 1
        for servo in self._listening():
            if self._takes(fast_baudrate, servo):
                servo.servo_id = new_id


@pytest.fixture(autouse=True)
def no_waiting(monkeypatch):
    monkeypatch.setattr(ics_separate.time, "sleep", lambda seconds: None)


def ids_of(line):
    return sorted(s.servo_id for s in line.servos)


def test_two_servos_sharing_an_id_are_separated():
    line = FakeLine([0, 0])
    result = ics_separate.separate_ids(line, count=2)
    assert result == ids_of(line)
    assert len(set(result)) == 2


def test_servos_already_apart_get_no_id_write():
    line = FakeLine([3, 7])
    assert ics_separate.separate_ids(line, count=2) == [3, 7]
    assert line.id_writes == 0


@pytest.mark.parametrize("servos", [3, 4])
def test_a_handful_of_servos_is_separated(servos):
    line = FakeLine([5] * servos, seed=servos)
    result = ics_separate.separate_ids(line, count=servos)
    assert len(set(ids_of(line))) == servos
    assert result == ids_of(line)


def test_expected_rounds_are_what_the_module_says():
    for servos, expected in ics_separate.ROUNDS_EXPECTED.items():
        rounds = []
        for seed in range(200):
            line = FakeLine([0] * servos, seed=seed)
            ics_separate.separate_ids(line, max_rounds=10000)
            rounds.append(line.id_writes)
        assert statistics.median(rounds) == pytest.approx(expected, abs=max(1, expected * 0.25))


def test_too_many_servos_are_refused_before_any_write():
    line = FakeLine([0] * 6)
    with pytest.raises(ics_separate.IcsSeparationError, match="too many"):
        ics_separate.separate_ids(line, count=6)
    assert line.id_writes == 0


def test_wrong_count_is_reported():
    line = FakeLine([0, 0])
    with pytest.raises(ics_separate.IcsSeparationError, match="3 were expected"):
        ics_separate.separate_ids(line, count=3)


def test_no_marginal_speed_is_an_error_not_a_guess():
    line = FakeLine([0, 0], plateau=(0.0600001, 0.0600002))
    with pytest.raises(ics_separate.IcsSeparationError, match="at no speed"):
        ics_separate.separate_ids(line)
    assert line.id_writes == 0


def test_only_parity_zero_command_bytes_are_sent_fast():
    for servo_id in ics_separate.splitting_ids(range(protocol.MAX_ID + 1)):
        assert bin(protocol.CMD_ID | servo_id).count("1") % 2 == 0
    assert 1 in ics_separate.splitting_ids(range(4))
    assert 0 not in ics_separate.splitting_ids(range(4))


def test_fast_baudrates_are_what_the_adapter_can_make():
    rates = ics_separate.fast_baudrates(NOMINAL)
    assert rates == [1297297, 1315068, 1333333, 1352113, 1371429]


def test_parking_separates_many_servos_and_spares_those_already_parked():
    work = ics_separate.WORK_BAUDRATE
    line = FakeLine([0] * 22, seed=1, baudrate=work, parked=[1, 4])
    for servo in line.servos:
        if servo.baudrate == work:
            servo.eeprom[26:28] = [0, protocol.EEPROM_BAUD_CODES[work]]
    result = ics_separate.separate_ids_by_parking(line, count=22, max_rounds=400)
    assert len(result) == 22
    assert not set(result) & {1, 4}
    assert all(s.baudrate == ics_separate.PARK_BAUDRATE for s in line.servos)
    assert len({s.servo_id for s in line.servos}) == 24
    assert line.id_writes < 5 * 22


def test_parking_is_refused_at_another_rate():
    line = FakeLine([0, 0])
    with pytest.raises(ics_separate.IcsSeparationError, match="only be set aside"):
        ics_separate.separate_ids_by_parking(line)


#: Bytes of a read, an EEPROM write and an ID write, by command bits.
COMMAND_LENGTH = {0xA0: 2, 0xC0: 66, 0xE0: 4}


class RestartServo:
    """A servo that restarts when a command stays unfinished for its own time limit."""

    def __init__(self, servo_id, limit, rng):
        self.servo_id = servo_id
        self.limit = limit
        eeprom = [rng.randrange(16) for _ in range(protocol.EEPROM_BYTES)]
        eeprom[0], eeprom[1] = ics_separate.EEPROM_HEADER
        self.eeprom = protocol.with_eeprom_value(eeprom, "id", servo_id)
        self.buffer = []
        self.since = None
        self.deaf_until = None

    def advance(self, now):
        if self.buffer and now >= self.since + self.limit:
            self.buffer = []
            self.deaf_until = self.since + self.limit + ics_separate.DEAF_TIME
        if self.deaf_until is not None and now >= self.deaf_until:
            self.deaf_until = None

    def feed(self, value, now):
        """Take one byte; returns the reply the command it completes gives, if any."""
        self.advance(now)
        if self.deaf_until is not None:
            return None
        if not self.buffer:
            command = value & 0xE0
            mine = value & 0x1F == self.servo_id or (command == 0xE0 and value != 0xFF)
            if command in COMMAND_LENGTH and mine:
                self.buffer = [value]
                self.since = now
            return None
        self.buffer.append(value)
        command = self.buffer[0] & 0xE0
        if command == 0xC0 and self.buffer[1] != protocol.SC_EEPROM:
            self.buffer = []
            return None
        if len(self.buffer) < COMMAND_LENGTH[command]:
            return None
        data, self.buffer = self.buffer, []
        head = data[0] & protocol.REPLY_MASK
        if command == 0xA0 and data[1] == protocol.SC_EEPROM:
            return bytes([head, 0] + self.eeprom)
        if command == 0xA0 and data[1] == protocol.SC_STRETCH:
            return bytes([head, 1, 60])
        if command == 0xC0:
            self.eeprom = data[2:]
            self.servo_id = protocol.eeprom_value(self.eeprom, "id")
            return bytes([head, 0])
        if command == 0xE0 and data[1:] == [protocol.SC_ID_WRITE] * 3:
            self.servo_id = data[0] & 0x1F
            self.eeprom = protocol.with_eeprom_value(self.eeprom, "id", self.servo_id)
            return bytes([data[0]])
        return None


class RestartLine:
    """A line with its own clock, on which servos restart, are deaf and wake up."""

    BYTE = 11 / NOMINAL

    def __init__(self, limits, seed=0):
        rng = random.Random(seed)
        self.servos = [RestartServo(servo_id, limit, rng) for servo_id, limit in limits]
        self.baudrate = NOMINAL
        self.clock = 0.0
        self.received = bytearray()

    def now(self):
        return self.clock

    def wait_until(self, deadline):
        self.clock = max(self.clock, deadline)

    def rest(self, seconds):
        self.clock += seconds

    def discard_input(self):
        self.received = bytearray()

    def _put(self, data):
        replies = []
        for value in data:
            self.clock += self.BYTE
            for servo in self.servos:
                reply = servo.feed(value, self.clock)
                if reply is not None:
                    replies.append(reply)
        if len(replies) == 1:
            return replies[0]
        if replies:
            return bytes(list(replies[0][:2]) + [0xF8] * (len(replies[0]) - 2))
        return b""

    def send(self, data):
        self.received += bytes(data) + self._put(data)

    def receive(self, length, timeout):
        return bytes(self.received[:length])

    def _exchange(self, command, reply_length):
        reply = self._put(command)
        if not reply:
            self.clock += ics_separate.REPLY_MARGIN
        return reply

    def answers(self, servo_id):
        reply = self._exchange(protocol.build_read(servo_id, protocol.SC_STRETCH), 3)
        return bool(reply)

    def read_eeprom(self, servo_id):
        reply = self._exchange(protocol.build_read(servo_id, protocol.SC_EEPROM), 66)
        values = list(reply[2:])
        if len(reply) == 66 and ics_separate.valid_eeprom(values):
            return values
        return None


def test_restart_separates_servos_that_wake_half_a_millisecond_apart_and_keeps_calibrations():
    limits = [(9, 0.935), (9, 1.022), (9, 1.031), (9, 1.0315), (9, 1.050), (9, 1.062), (9, 1.082), (9, 1.105)]
    line = RestartLine(limits + [(6, 1.050)])
    before = sorted(tuple(servo.eeprom[:56] + servo.eeprom[58:]) for servo in line.servos)
    result = ics_separate.separate_ids_by_restart(line, count=9)
    assert len(result) == 9
    assert sorted(servo.servo_id for servo in line.servos) == result
    assert sorted(tuple(servo.eeprom[:56] + servo.eeprom[58:]) for servo in line.servos) == before


def test_restart_leaves_servos_with_their_own_id_alone():
    line = RestartLine([(0, 1.05), (3, 1.06), (5, 1.07)])
    before = [list(servo.eeprom) for servo in line.servos]
    assert ics_separate.separate_ids_by_restart(line, count=3) == [0, 3, 5]
    assert [servo.eeprom for servo in line.servos] == before
