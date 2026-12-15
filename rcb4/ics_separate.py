"""Give ICS servos that share an ID their own IDs without unplugging any.

The ICS ID command has no address: ``E0|new 01 01 01`` renumbers every servo
that hears it, which is why the manual says to connect one servo at a time.
This module makes only *some* of them hear it.

A servo samples each bit at its own rate. When the host sends one byte a few
percent too fast, the servo reads the parity bit where the stop bit already
is. For a byte whose parity bit is 0 that is a parity error, and a servo then
takes the byte only now and then (measured on two KRS servos at 1.25 Mbps: 30
to 50 % of the time for a byte sent 5.2 to 8.2 % fast, always at 3.8 %, never
at 9.7 %). Whether it does is chance, anew for every byte and every servo. A
servo that drops the byte drops the whole command and is as before.

Two things are built from that:

* **Splitting.** The command byte of an ID write is sent fast. Servos that
  take it move to the new ID, the others stay.
* **Counting.** The sub-command byte of an EEPROM read is sent fast. One
  servo answers some of the reads, always with the same 64 values. Several
  servos answer in changing company, and as their EEPROMs differ (each holds
  its own factory calibration) the answers differ. Nothing is written.

The ID write reaches every servo on the line, also those that are already
alone. So a servo found alone has to be taken out of its reach:

* **At 115200 bps** (:func:`separate_ids_by_parking`) it is written its
  final ID and 1.25 Mbps in one EEPROM write. A servo at 1.25 Mbps reads
  every 115200 bps bit as eleven equal bits, never as a command, so it is
  safe there, and every round is kept. All servos end up at 1.25 Mbps.
* **By restarting** (:func:`separate_ids_by_restart`, any rate, any number)
  nothing is left to chance and nothing but the ID is written. A servo that
  is left with an unfinished command restarts when a time limit of its own
  runs out (0.935 to 1.105 s on eight KRS servos, the same every time for
  each), and is deaf for 150 ms. Only the servos of the ID the command was
  addressed to do so. They wake up one after the other, and an ID write sent
  in between is taken by those awake only: the group is split in two by
  time, and halving the time splits it down to single servos. What makes
  this work, each learnt by breaking it:

  - The unfinished command is the start of an EEPROM write, ``C0|id 00``.
    A servo holding it takes the next 64 bytes for data, whatever they are,
    so it cannot take them for a command. That is how servos of the other
    IDs are kept out of reach of the ID write: they are handed such a start
    of their own half a second in. A servo holding a one-byte start of a
    read is no good for it: any next byte ends that command.
  - During the last 65 ms before it hears again, a restarting servo looks
    at the line every 10 ms. If it finds traffic there, it disturbs the
    line until its power is cycled. An EEPROM read and write in that time
    (70 and 68 bytes) hit such a moment every few runs; the ID write and
    its answer are 5 bytes.
  - Fewer than 64 bytes may follow the start of an EEPROM write, or the
    servo writes them. A cycle sends two per other ID and four more.

  How these were measured, on KRS servos at 1.25 Mbps:

  - One servo, restarted, woke up 1130.5 ms in. A burst of 100 zero bytes
    (0.9 ms), started at every millisecond from 1040 to 1136 ms, disturbed
    the line when started at 1068, 1079, 1088, 1090, 1099, 1109 and 1119 ms
    and at no other time. A single byte never did, at 0.05 ms steps around
    the wake-up and at 1 ms steps before it.
  - A disturbed line shows as replies that break off after some bytes, as
    extra bytes, and as servos with their own ID no longer answering. It
    stays so until the servo power is cycled; cycling the USB hub port of
    the adapter (``uhubctl -a off``, then ``on``) did it as well.
  - A servo holding ``A0|id`` did not take an ID write sent 2 ms later, but
    a servo of the group holding ``A0|id`` was awake and took the ID write
    after the byte meant for another ID had ended its command.
  - An EEPROM write is acknowledged after 0.33 s and the servo answers
    again at once; it reloads its RAM values from the EEPROM.
  - Eight servos given one ID were separated 20 times out of 20, in 55 s
    and 9 cycles each, with every calibration unchanged. The two closest
    woke up 0.5 ms apart. Other rates and other servo types are untested.

* **By chance** (:func:`separate_ids`, superseded) nothing can be set aside:
  there is no rate that fast traffic cannot reach, and servos sharing an ID
  cannot be moved to 115200 bps (an EEPROM write carries the factory
  calibration, which would be copied to all of them). Each round then moves
  a chance selection of *all* servos, which works for a handful only (see
  ``ROUNDS_EXPECTED``). At 1.25 Mbps it also depends on the line: with two
  servos a byte sent 5 to 8 % fast was taken 30 to 50 % of the time, with
  eight servos connected it was always taken and no usable speed was left.

Rates must not be mixed in any other way. A servo at 1.25 Mbps decodes
625 kbps traffic as arbitrary bytes, and ICS has no checksum: when that was
tried, one servo took such bytes for a position command and drove to its
limit.

Only bytes whose parity bit is 0 are ever sent fast. Sampled late, such a byte
can only turn into one with its top bit clear, which is no command; a byte
with parity bit 1 could turn into another command.
"""

from __future__ import annotations

from collections import namedtuple
import time

import serial
import serial.tools.list_ports

from rcb4.protocol import ics as protocol
from rcb4.protocol.framing import ProtocolError

#: USB vendor and product ID of the Kondo Dual USB Adapter HS.
DUAL_USB_VID = 0x165C
DUAL_USB_PID = 0x0008
#: Baud rates an ICS servo can be set to.
ICS_BAUDRATES = tuple(sorted(protocol.EEPROM_BAUD_CODES))
#: The adapter's FT232H derives its rate from this clock ...
FTDI_BASE_CLOCK = 12000000
#: ... divided by a number with this many steps per unit.
FTDI_DIVISOR_STEPS = 8
#: How much too fast the byte may be sent, as a share of the nominal rate.
#: Below the range every servo takes it, above it none does.
FAST_RANGE = (0.025, 0.105)
#: A speed is usable when the share of reads answered by *anything* at the ID
#: is inside this range. Several servos together answer more often than one,
#: so only "always" and "almost never" are ruled out.
USEFUL_ANSWER_RATE = (0.1, 0.97)
#: Reads that must also have gone unanswered before an ID counts as one
#: servo: proof that the reads were sent at a speed where answering is chance.
SINGLE_SILENCES = 5
#: Answer rate aimed at when choosing how fast to send.
TARGET_ANSWER_RATE = 0.5
#: Reads used to measure the answer rate at one speed.
RATE_TRIALS = 32
#: Identical answers needed before an ID counts as one servo. Two servos give
#: the same answer this often with a chance below 1e-4 at any answer rate.
SINGLE_ANSWERS = 14
#: Reads allowed while collecting those answers.
CENSUS_TRIALS = 300
#: Plain reads to decide whether anything is at an ID.
PRESENCE_READS = 3
#: Seconds to wait around a change of the host's baud rate, so that the byte
#: before it has left the adapter and the byte after it is sent at the new one.
BAUD_SETTLE = 0.003
#: Seconds a servo may stay silent while it writes its EEPROM.
BUSY_TIMEOUT = 2.0
#: Seconds between two tries while waiting for that.
BUSY_POLL = 0.02
#: Extra seconds allowed for a reply on top of its length on the wire.
REPLY_MARGIN = 0.008
#: Seconds between two bytes of a command sent "spaced". A servo listening at
#: :data:`WORK_BAUDRATE` then sees each byte of a :data:`PARK_BAUDRATE`
#: command as one lone glitch, which it can only read as ``FF``.
BYTE_GAP = 0.001
#: Rate at which servos can be set aside, and the rate they are set aside at.
#: A servo at the park rate reads every bit of the work rate as eleven equal
#: bits, that is as a zero byte or a framing error, never as a command.
#: Measured: 6620 packets at 115200 bps left a servo at 1.25 Mbps untouched.
#: The other way round, and between 625 kbps and 1.25 Mbps, traffic does turn
#: into commands: a servo drove to its limit that way.
WORK_BAUDRATE = 115200
PARK_BAUDRATE = 1250000
#: The restart method. Times are seconds after the first byte of the
#: unfinished command and were measured on eight KRS servos at 1.25 Mbps.
#: Shortest and longest time limit after which a servo left with an
#: unfinished command restarts.
RESTART_LIMITS = (0.935, 1.105)
#: A restarted servo hears again this much later.
DEAF_TIME = 0.150
#: Allowance around the measured times for servos not measured.
RESTART_MARGIN = 0.020
#: Between these times servos wake up: before the first nobody is awake,
#: after the second everybody is.
RESTART_RANGE = (RESTART_LIMITS[0] + DEAF_TIME - RESTART_MARGIN,
                 RESTART_LIMITS[1] + DEAF_TIME + RESTART_MARGIN)
#: When the servos of the other IDs are handed their unfinished command:
#: long before any servo of the group looks at the line, and late enough
#: that they still hold it at the end of :data:`RESTART_RANGE`.
RESTART_SHIELD_AT = 0.5
#: Seconds allowed on top of the latest wake-up before the line is used
#: again; a servo also needs about 0.33 s to store its new ID.
RESTART_AFTER_WAKE = 0.245
#: Everything has restarted and hears again, and the ID is written.
RESTART_CYCLE = RESTART_SHIELD_AT + RESTART_LIMITS[1] + DEAF_TIME + RESTART_AFTER_WAKE
#: Two servos whose wake-up times are closer than this cannot be told apart
#: (the timing from a PC is good to a few tens of microseconds).
RESTART_FINEST = 0.00005
#: Wake-up times drift by milliseconds with temperature. A group whose
#: range has shrunk to nothing is searched over the whole range again, this
#: many times in all.
RESTART_RESETS = 3
#: Silence before reads that decide whether an ID is one servo, and after
#: replies of several servos have run into each other.
RESTART_SETTLE = 1.5
#: Plain reads that must agree for an ID to count as one servo.
SINGLE_READS = 10
#: Cycles to spend before giving up. Eight servos sharing one ID took 9.
RESTART_CYCLES = 100
#: Bits on the wire per byte: start, 8 data, parity, stop.
BITS_PER_BYTE = 11
#: First two EEPROM values of every servo.
EEPROM_HEADER = (0x5, 0xA)
#: Most servos the method is offered for. Simulated with every servo taking
#: the ID write 4 times in 10, the median number of rounds is
#: :data:`ROUNDS_EXPECTED`.
MAX_SERVOS = 4
#: Median rounds by number of servos, from tests/rcb4_tests/test_ics_separate.py.
ROUNDS_EXPECTED = {2: 1, 3: 4, 4: 12}
#: ID writes to try before giving up.
MAX_ROUNDS = 150

EMPTY = "empty"
SINGLE = "single"
SHARED = "shared"

Census = namedtuple("Census", "state eeprom answered trials")


class IcsSeparationError(ProtocolError):
    """The servos could not be given their own IDs."""


def fast_baudrates(nominal):
    """Rates the adapter can make that are a little above ``nominal``.

    Parameters
    ----------
    nominal : int
        Baud rate the servos listen at.

    Returns
    -------
    list of int
        Rates inside :data:`FAST_RANGE`, slowest first.
    """
    rates = set()
    lowest = int(FTDI_BASE_CLOCK * FTDI_DIVISOR_STEPS / (nominal * (1 + FAST_RANGE[1])))
    highest = int(FTDI_BASE_CLOCK * FTDI_DIVISOR_STEPS / (nominal * (1 + FAST_RANGE[0]))) + 1
    for steps in range(lowest, highest + 1):
        rate = round(FTDI_BASE_CLOCK * FTDI_DIVISOR_STEPS / steps)
        if FAST_RANGE[0] <= rate / nominal - 1 <= FAST_RANGE[1]:
            rates.add(rate)
    return sorted(rates)


def parity_bit(byte):
    """The even parity bit sent with ``byte``."""
    return bin(byte).count("1") % 2


def splitting_ids(candidates):
    """The IDs whose ID-write command byte is safe to send fast.

    Parameters
    ----------
    candidates : iterable of int
        IDs to choose from.

    Returns
    -------
    list of int
        Those whose command byte ``E0|id`` has parity bit 0.
    """
    return [i for i in candidates if parity_bit(protocol.CMD_ID | i) == 0]


def valid_eeprom(values):
    """Whether ``values`` can be the EEPROM of one servo."""
    return (
        values is not None
        and len(values) == protocol.EEPROM_BYTES
        and max(values) <= 0x0F
        and tuple(values[:2]) == EEPROM_HEADER
    )


def find_adapter():
    """Device name of the first Dual USB Adapter, or raise."""
    for port in serial.tools.list_ports.comports():
        if port.vid == DUAL_USB_VID and port.pid == DUAL_USB_PID:
            return port.device
    raise IcsSeparationError("no Kondo Dual USB Adapter found")


class IcsLine:
    """An ICS line on which single bytes can be sent at another baud rate.

    Parameters
    ----------
    device : str
        Serial device of the adapter.
    baudrate : int
        Rate the servos listen at.
    """

    def __init__(self, device, baudrate):
        self.port = serial.Serial(device, baudrate, parity=serial.PARITY_EVEN)
        self.port.set_low_latency_mode(True)
        self.baudrate = baudrate
        self.set_baudrate(baudrate)

    def close(self):
        """Close the serial port."""
        self.port.close()

    def now(self):
        """Seconds on the clock :meth:`wait_until` uses."""
        return time.perf_counter()

    def wait_until(self, deadline):
        """Return when :meth:`now` reaches ``deadline``, to a fraction of a millisecond."""
        while time.perf_counter() < deadline:
            pass

    def rest(self, seconds):
        """Send nothing for ``seconds``."""
        time.sleep(seconds)

    def send(self, data):
        """Put ``data`` on the line and wait for no answer."""
        self.port.write(bytes(data))
        self.port.flush()

    def receive(self, length, timeout):
        """Up to ``length`` bytes that arrived, own echo included."""
        self.port.timeout = timeout
        return self.port.read(length)

    def discard_input(self):
        """Forget what has arrived so far."""
        self.port.reset_input_buffer()

    def set_baudrate(self, baudrate):
        """Listen and talk at ``baudrate`` from now on."""
        self.baudrate = baudrate
        self.port.baudrate = baudrate
        time.sleep(BAUD_SETTLE)

    def fast_baudrates(self):
        """Rates a single byte can be sent at instead, slowest first."""
        return fast_baudrates(self.baudrate)

    def _exchange(self, command, reply_length, fast_index=None, fast_baudrate=None,
                  timeout=None, spaced=False):
        """Send ``command`` and return what follows its loopback.

        Parameters
        ----------
        command : bytes
            Bytes to send.
        reply_length : int
            Bytes the servo answers with.
        fast_index : int, optional
            Index of the one byte to send at ``fast_baudrate``.
        fast_baudrate : int, optional
            Rate for that byte.
        timeout : float, optional
            Seconds to wait for the answer. By default the time the answer
            takes on the wire plus :data:`REPLY_MARGIN`.
        spaced : bool, optional
            Send the bytes :data:`BYTE_GAP` apart.

        Returns
        -------
        bytes
            The reply, shorter than ``reply_length`` if the servo was silent.
        """
        command = bytes(command)
        if timeout is None:
            wire = BITS_PER_BYTE * (len(command) + reply_length) / self.baudrate
            timeout = wire + REPLY_MARGIN
        self.port.timeout = timeout
        self.port.reset_input_buffer()
        if spaced:
            for value in command:
                self.port.write(bytes((value,)))
                self.port.flush()
                time.sleep(BYTE_GAP)
        elif fast_index is None:
            self.port.write(command)
            self.port.flush()
        else:
            parts = (
                (command[:fast_index], self.baudrate),
                (command[fast_index:fast_index + 1], fast_baudrate),
                (command[fast_index + 1:], self.baudrate),
            )
            for data, baudrate in parts:
                if self.port.baudrate != baudrate:
                    time.sleep(BAUD_SETTLE)
                    self.port.baudrate = baudrate
                    time.sleep(BAUD_SETTLE)
                if data:
                    self.port.write(data)
                    self.port.flush()
        received = self.port.read(len(command) + reply_length)
        return received[len(command):]

    def answers(self, servo_id, spaced=False):
        """Whether anything answers a plain stretch read at ``servo_id``.

        Parameters
        ----------
        servo_id : int
            ID to ask.
        spaced : bool, optional
            Send the bytes :data:`BYTE_GAP` apart.
        """
        command = protocol.build_read(servo_id, protocol.SC_STRETCH)
        expected = command[0] & protocol.REPLY_MASK
        for _ in range(PRESENCE_READS):
            reply = self._exchange(command, 3, spaced=spaced)
            if reply and reply[0] == expected:
                return True
        return False

    def anything_answers(self):
        """Whether any servo answers the ID read at the current rate."""
        for _ in range(PRESENCE_READS):
            if self._exchange(protocol.build_id_read(), 1):
                return True
        return False

    def read_eeprom(self, servo_id, fast_baudrate=None):
        """Read the EEPROM at ``servo_id``.

        Parameters
        ----------
        servo_id : int
            ID to read.
        fast_baudrate : int, optional
            Send the sub-command byte at this rate, so that each servo
            answers only by chance.

        Returns
        -------
        list of int or None
            What came back after the two header bytes (64 values from one
            servo, anything from several), or None if nothing answered.
        """
        command = protocol.build_read(servo_id, protocol.SC_EEPROM)
        index = None if fast_baudrate is None else 1
        reply = self._exchange(command, 2 + protocol.EEPROM_BYTES, index, fast_baudrate)
        if not reply:
            return None
        return list(reply[2:])

    def write_eeprom(self, servo_id, values, spaced=False):
        """Write the EEPROM of the one servo at ``servo_id`` and wait for it.

        Never for an ID several servos share: the 64 values include each
        servo's own factory calibration, which a servo does overwrite.

        Parameters
        ----------
        servo_id : int
            ID of the servo.
        values : list of int
            The 64 EEPROM values.
        spaced : bool, optional
            Send the bytes :data:`BYTE_GAP` apart.

        Returns
        -------
        bool
            Whether the servo acknowledged the write.
        """
        command = protocol.build_eeprom_write(servo_id, values)
        reply = self._exchange(command, 2, timeout=BUSY_TIMEOUT, spaced=spaced)
        return len(reply) == 2 and reply[0] == command[0] & protocol.REPLY_MASK

    def write_id(self, new_id, fast_baudrate=None):
        """Send the ID write, which has no address.

        Parameters
        ----------
        new_id : int
            ID every servo that takes the command gets.
        fast_baudrate : int, optional
            Send the command byte at this rate, so that each servo takes the
            command only by chance. ``new_id`` must then be one of
            :func:`splitting_ids`.
        """
        command = protocol.build_id_write(new_id)
        if fast_baudrate is not None and parity_bit(command[0]) != 0:
            raise IcsSeparationError(
                f"ID {new_id} cannot be written fast: its command byte has parity bit 1")
        index = None if fast_baudrate is None else 0
        self._exchange(command, 1, index, fast_baudrate)


def answer_rate(line, servo_id, fast_baudrate, trials=RATE_TRIALS):
    """Share of fast EEPROM reads at ``servo_id`` that anything answers."""
    answered = sum(
        1 for _ in range(trials) if line.read_eeprom(servo_id, fast_baudrate) is not None)
    return answered / trials


def find_fast_baudrate(line, servo_id):
    """Choose the speed at which the servos at ``servo_id`` answer by chance.

    The answer rate falls as the byte is sent faster, so the speed is found
    by halving the list of :meth:`IcsLine.fast_baudrates`.

    Parameters
    ----------
    line : IcsLine
        The line.
    servo_id : int
        An ID at least one servo answers at.

    Returns
    -------
    int
        Index into :meth:`IcsLine.fast_baudrates`.

    Raises
    ------
    IcsSeparationError
        If at no speed the answer rate is inside :data:`USEFUL_ANSWER_RATE`.
    """
    rates = line.fast_baudrates()
    low = 0
    high = len(rates) - 1
    best = None
    best_distance = None
    measured = {}
    while low <= high:
        middle = (low + high) // 2
        rate = answer_rate(line, servo_id, rates[middle])
        measured[rates[middle]] = rate
        if USEFUL_ANSWER_RATE[0] <= rate <= USEFUL_ANSWER_RATE[1]:
            distance = abs(rate - TARGET_ANSWER_RATE)
            if best is None or distance < best_distance:
                best = middle
                best_distance = distance
        if rate > TARGET_ANSWER_RATE:
            low = middle + 1
        else:
            high = middle - 1
    if best is None:
        tried = ", ".join(
            f"{rate} bps {share:.0%}" for rate, share in sorted(measured.items()))
        raise IcsSeparationError(" ".join([
            f"at no speed do the servos at ID {servo_id} answer only some of the time",
            f"({tried}); the adapter's steps may be too coarse for these servos",
        ]))
    return best


def census(line, servo_id, fast_baudrate):
    """Count the servos at ``servo_id`` as none, one or several.

    Parameters
    ----------
    line : IcsLine
        The line.
    servo_id : int
        ID to look at.
    fast_baudrate : int
        Speed for the sub-command byte of the reads, from
        :func:`find_fast_baudrate`.

    Returns
    -------
    Census
        ``state`` is :data:`EMPTY`, :data:`SINGLE` or :data:`SHARED`;
        ``eeprom`` is the servo's EEPROM when it is alone.

    Raises
    ------
    IcsSeparationError
        If the servos answered too rarely or too often to tell.
    """
    if not line.answers(servo_id):
        return Census(EMPTY, None, 0, 0)
    first = None
    answered = 0
    for trial in range(1, CENSUS_TRIALS + 1):
        values = line.read_eeprom(servo_id, fast_baudrate)
        if values is None:
            continue
        answered += 1
        if not valid_eeprom(values):
            return Census(SHARED, None, answered, trial)
        if first is None:
            first = values
        elif values != first:
            return Census(SHARED, None, answered, trial)
        if answered >= SINGLE_ANSWERS and trial - answered >= SINGLE_SILENCES:
            plain = line.read_eeprom(servo_id)
            if plain != first:
                return Census(SHARED, None, answered, trial)
            return Census(SINGLE, first, answered, trial)
    raise IcsSeparationError(" ".join([
        f"ID {servo_id} answered {answered} of {CENSUS_TRIALS} fast reads,",
        "which does not tell one servo from several",
    ]))


def census_at_own_speed(line, servo_id, fast_baudrate):
    """:func:`census`, choosing the speed again if this ID needs another.

    Servos differ a little in the speed at which they start dropping bytes
    (0.4 % between two KRS servos), so a speed chosen with one group can be
    too fast or too slow for what is left of it.

    Parameters
    ----------
    line : IcsLine
        The line.
    servo_id : int
        ID to look at.
    fast_baudrate : int
        Speed to try first.

    Returns
    -------
    Census
        As :func:`census`.
    """
    try:
        return census(line, servo_id, fast_baudrate)
    except IcsSeparationError:
        rates = line.fast_baudrates()
        return census(line, servo_id, rates[find_fast_baudrate(line, servo_id)])


def wait_until_answering(line, servo_ids):
    """Wait until a servo at one of ``servo_ids`` answers again.

    Returns
    -------
    bool
        False if all stayed silent for :data:`BUSY_TIMEOUT`.
    """
    deadline = time.monotonic() + BUSY_TIMEOUT
    while time.monotonic() < deadline:
        for servo_id in servo_ids:
            if line.answers(servo_id):
                return True
        time.sleep(BUSY_POLL)
    return False


def detect_baudrate(line):
    """The baud rate at which servos answer, set on ``line``.

    625 kbps is tried last: servos at 1.25 Mbps can take traffic at half
    their rate for commands.
    """
    for baudrate in sorted(ICS_BAUDRATES, key=lambda rate: (rate == 625000, rate)):
        line.set_baudrate(baudrate)
        if line.anything_answers():
            return baudrate
    raise IcsSeparationError("no ICS servo answers at any baud rate")


def separate_ids_by_parking(line, count=None, max_rounds=MAX_ROUNDS, report=None):
    """Give every servo at :data:`WORK_BAUDRATE` its own ID at :data:`PARK_BAUDRATE`.

    A servo found alone at its ID is written its final ID and the park rate
    in one EEPROM write. From then on it cannot take the ID writes meant for
    the rest, so every round is kept and the rounds grow with the number of
    servos, not faster. Servos already at the park rate are left alone and
    their IDs are not given out again.

    Parameters
    ----------
    line : IcsLine
        The line, set to :data:`WORK_BAUDRATE`.
    count : int, optional
        Number of servos at the work rate. When given, the result is checked
        against it.
    max_rounds : int, optional
        ID writes to try before giving up.
    report : callable, optional
        Called with one line of text per step.

    Returns
    -------
    list of int
        The IDs given out, each to one servo now at :data:`PARK_BAUDRATE`.
        The line is left at that rate.

    Raises
    ------
    IcsSeparationError
        If the servos could not be separated. Those set aside until then
        stay at the park rate with their final IDs, the others at the work
        rate.
    """
    if report is None:
        def report(text):
            return None
    if line.baudrate != WORK_BAUDRATE:
        raise IcsSeparationError(
            f"servos can only be set aside from {WORK_BAUDRATE} bps, not {line.baudrate}")
    all_ids = range(protocol.MAX_ID + 1)
    line.set_baudrate(PARK_BAUDRATE)
    taken = [i for i in all_ids if line.answers(i, spaced=True)]
    line.set_baudrate(WORK_BAUDRATE)
    if taken:
        report(f"IDs already in use at {PARK_BAUDRATE} bps: {', '.join(str(i) for i in taken)}")
    occupied = [i for i in all_ids if line.answers(i)]
    if not occupied:
        raise IcsSeparationError(f"no servo answers at {WORK_BAUDRATE} bps")
    report(f"IDs answering at {WORK_BAUDRATE} bps: {', '.join(str(i) for i in occupied)}")
    rates = line.fast_baudrates()
    index = find_fast_baudrate(line, occupied[0])
    counting_rate = rates[index]
    report(" ".join([
        f"one byte at {counting_rate} bps ({counting_rate / WORK_BAUDRATE - 1:+.2%})",
        "is taken only some of the time",
    ]))
    park_code = protocol.EEPROM_BAUD_CODES[PARK_BAUDRATE]
    parked = {}
    rounds = 0
    while True:
        shared = []
        for servo_id in occupied:
            result = census_at_own_speed(line, servo_id, counting_rate)
            if result.state == SHARED:
                shared.append(servo_id)
            elif result.state == SINGLE:
                final_id = servo_id
                if final_id in taken or final_id in parked:
                    free = [i for i in all_ids if i not in taken and i not in parked]
                    if not free:
                        raise IcsSeparationError("all 32 IDs of ICS are in use")
                    final_id = free[0]
                wanted = protocol.with_eeprom_value(result.eeprom, "id", final_id)
                wanted = protocol.with_eeprom_value(wanted, "baud", park_code)
                if not line.write_eeprom(servo_id, wanted):
                    raise IcsSeparationError(
                        f"the servo at ID {servo_id} did not take its new EEPROM")
                time.sleep(BUSY_POLL)
                if line.answers(servo_id):
                    raise IcsSeparationError(
                        f"ID {servo_id} still answers at {WORK_BAUDRATE} bps after its servo was set aside")
                parked[final_id] = wanted
                report(f"ID {servo_id} is one servo: set aside as ID {final_id} at {PARK_BAUDRATE} bps")
        occupied = shared
        if not occupied:
            break
        if rounds >= max_rounds:
            raise IcsSeparationError(
                f"still shared after {rounds} ID writes: {', '.join(str(i) for i in occupied)}")
        new_id = splitting_ids(i for i in all_ids if i not in occupied)[0]
        rounds += 1
        used = rates[index]
        line.write_id(new_id, used)
        wait_until_answering(line, occupied + [new_id])
        time.sleep(BUSY_POLL)
        stayed = [i for i in occupied if line.answers(i)]
        moved = line.answers(new_id)
        if not moved:
            outcome = "nobody moved"
            index = max(index - 1, 0)
        elif not stayed:
            outcome = "everybody moved"
            index = min(index + 1, len(rates) - 1)
        else:
            outcome = "some moved"
        occupied = sorted(stayed + ([new_id] if moved else []))
        report(" ".join([
            f"round {rounds}: ID write {new_id} at {used} bps: {outcome};",
            f"IDs answering: {', '.join(str(i) for i in occupied)}",
        ]))
    line.set_baudrate(PARK_BAUDRATE)
    for final_id in sorted(parked):
        found = None
        if wait_until_answering(line, [final_id]):
            found = line.read_eeprom(final_id)
        if found is None or not protocol.same_eeprom(found, parked[final_id]):
            raise IcsSeparationError(
                f"ID {final_id} does not read back at {PARK_BAUDRATE} bps as it was written")
    if count is not None and len(parked) != count:
        raise IcsSeparationError(" ".join([
            f"{len(parked)} servos were found ({', '.join(str(i) for i in sorted(parked))})",
            f"but {count} were expected",
        ]))
    return sorted(parked)


def is_one_servo(line, servo_id):
    """Whether plain EEPROM reads at ``servo_id`` are clean and all the same.

    Two servos answering together have never produced that: their replies
    overlap out of step.
    """
    first = None
    for _ in range(SINGLE_READS):
        values = line.read_eeprom(servo_id)
        if first is None:
            first = values
        if values is None or values != first or not valid_eeprom(values):
            line.rest(RESTART_SETTLE)
            return False
    return True


def unfinished_command(servo_id):
    """Start of an EEPROM write to ``servo_id``.

    A servo holding it takes the next 64 bytes for data, and restarts when
    they do not come.
    """
    return bytes([protocol.CMD_WRITE | servo_id, protocol.SC_EEPROM])


def split_cycle(line, servo_id, new_id, others, at):
    """Restart the servos at ``servo_id`` and give ``new_id`` to those awake again at ``at``.

    Parameters
    ----------
    line : IcsLine
        The line.
    servo_id : int
        The shared ID.
    new_id : int
        A free ID.
    others : list of int
        Every other ID on the line. Their servos are kept from taking the ID
        write by an unfinished command of their own.
    at : float
        Seconds after the start at which the ID write is sent.

    Raises
    ------
    IcsSeparationError
        If the cycle would send a waiting servo as many bytes as an EEPROM
        write has.
    """
    id_write = protocol.build_id_write(new_id)
    following = sum(len(unfinished_command(i)) for i in others) + len(id_write) + 1
    if following >= protocol.EEPROM_BYTES:
        raise IcsSeparationError(
            f"too many IDs on the line ({len(others) + 1}) to keep the others out of reach")
    line.discard_input()
    start = line.now()
    line.send(unfinished_command(servo_id))
    for index, other in enumerate(others):
        line.wait_until(start + RESTART_SHIELD_AT + index * BYTE_GAP)
        line.send(unfinished_command(other))
    line.wait_until(start + at)
    line.send(id_write)
    line.wait_until(start + RESTART_CYCLE)
    line.discard_input()


def separate_ids_by_restart(line, count=None, max_rounds=RESTART_CYCLES, report=None):
    """Give every servo its own ID through the order in which servos restart.

    Works at any baud rate and for any number of servos sharing an ID,
    because nothing is left to chance: a servo left with an unfinished
    command restarts after a time limit of its own, so the servos of an ID
    wake up one after the other, and an ID write sent in between is taken by
    those awake only. Halving the time splits a group down to single servos.
    Only IDs are written; servos that already have their own ID keep it.

    Parameters
    ----------
    line : IcsLine
        The line, set to the servos' baud rate.
    count : int, optional
        Number of servos on the line. When given, the result is checked
        against it.
    max_rounds : int, optional
        Restart cycles to spend before giving up.
    report : callable, optional
        Called with one line of text per step.

    Returns
    -------
    list of int
        The IDs on the line, each of one servo.

    Raises
    ------
    IcsSeparationError
        If servos could not be told apart, or the line got disturbed. Servos
        moved until then keep their new IDs.
    """
    if report is None:
        def report(text):
            return None
    all_ids = range(protocol.MAX_ID + 1)
    occupied = [i for i in all_ids if line.answers(i)]
    if not occupied:
        raise IcsSeparationError(f"no servo answers at {line.baudrate} bps")
    line.rest(RESTART_SETTLE)
    groups = [(i, RESTART_RANGE[0], RESTART_RANGE[1])
              for i in occupied if not is_one_servo(line, i)]
    report(" ".join([
        f"IDs answering: {', '.join(str(i) for i in occupied)};",
        f"shared: {', '.join(str(g[0]) for g in groups) if groups else 'none'}",
    ]))
    cycles, resets = 0, 0
    while groups:
        servo_id, low, high = groups.pop(0)
        if high - low < RESTART_FINEST:
            resets += 1
            if resets > RESTART_RESETS:
                raise IcsSeparationError(" ".join([
                    f"servos at ID {servo_id} wake up within",
                    f"{RESTART_FINEST * 1e6:.0f} us of each other",
                ]))
            low, high = RESTART_RANGE
        if cycles >= max_rounds:
            raise IcsSeparationError(
                f"ID {servo_id} is still shared after {max_rounds} cycles")
        occupied = [i for i in all_ids if line.answers(i)]
        free = [i for i in all_ids if i not in occupied]
        if not free:
            raise IcsSeparationError("all 32 IDs of ICS are in use")
        others = [i for i in occupied if i != servo_id]
        at = (low + high) / 2
        split_cycle(line, servo_id, free[0], others, at)
        cycles += 1
        after = [i for i in all_ids if line.answers(i)]
        moved, stayed = free[0] in after, servo_id in after
        lost = [i for i in others if i not in after]
        if lost or not (moved or stayed):
            raise IcsSeparationError(" ".join([
                f"after a cycle on ID {servo_id} only",
                f"{', '.join(str(i) for i in after) if after else 'nothing'} answers:",
                "the line is disturbed. Switch the servo power off and on and start again",
            ]))
        line.rest(RESTART_SETTLE)
        parts = []
        if moved:
            parts.append((free[0], low, at))
        if stayed:
            parts.append((servo_id, at, high))
        singles = [part[0] for part in parts if is_one_servo(line, part[0])]
        groups.extend(part for part in parts if part[0] not in singles)
        report(" ".join([
            f"  ID {servo_id}, awake {at * 1000:.2f} ms in:",
            f"{'some' if moved and stayed else 'all' if moved else 'none'}",
            f"(now ID {free[0]})" if moved else "",
            f"-- one servo each: {', '.join(str(i) for i in singles)}" if singles else "",
        ]).replace("  (", " (").rstrip())
    line.rest(BUSY_POLL)
    ids = [i for i in all_ids if line.answers(i)]
    still = [i for i in ids if not is_one_servo(line, i)]
    if still:
        raise IcsSeparationError(f"still shared: {', '.join(str(i) for i in still)}")
    if count is not None and len(ids) != count:
        raise IcsSeparationError(" ".join([
            f"{len(ids)} servos were found ({', '.join(str(i) for i in ids)})",
            f"but {count} were expected",
        ]))
    return ids


def separate_ids(line, count=None, max_rounds=MAX_ROUNDS, report=None):
    """Give every servo on the line its own ID.

    Every round renumbers a chance selection of *all* servos, so no servo is
    sure to keep its ID, and which servo ends up with which ID is left to
    chance.

    Parameters
    ----------
    line : IcsLine
        The line, set to the rate the servos answer at.
    count : int, optional
        Number of servos on the line. When given, the result is checked
        against it.
    max_rounds : int, optional
        ID writes to try before giving up.
    report : callable, optional
        Called with one line of text per step.

    Returns
    -------
    list of int
        The IDs in use afterwards, each by one servo.

    Raises
    ------
    IcsSeparationError
        If the servos could not be separated. They are then left as the last
        round put them: all answering, some still sharing an ID.
    """
    if report is None:
        def report(text):
            return None
    if count is not None and count > MAX_SERVOS:
        raise IcsSeparationError(" ".join([
            f"{count} servos are too many for this method: every round renumbers a",
            f"chance selection of all of them, which works for up to {MAX_SERVOS}",
        ]))
    all_ids = range(protocol.MAX_ID + 1)
    occupied = [i for i in all_ids if line.answers(i)]
    if not occupied:
        raise IcsSeparationError(f"no servo answers at {line.baudrate} bps")
    report(f"IDs answering at {line.baudrate} bps: {', '.join(str(i) for i in occupied)}")
    rates = line.fast_baudrates()
    index = find_fast_baudrate(line, occupied[0])
    counting_rate = rates[index]
    report(" ".join([
        f"one byte at {counting_rate} bps ({counting_rate / line.baudrate - 1:+.1%})",
        "is taken only some of the time",
    ]))
    rounds = 0
    while True:
        shared = [i for i in occupied if census_at_own_speed(line, i, counting_rate).state == SHARED]
        if not shared:
            break
        if rounds >= max_rounds:
            raise IcsSeparationError(
                f"still shared after {rounds} ID writes: {', '.join(str(i) for i in shared)}")
        new_id = splitting_ids(i for i in all_ids if i not in occupied)[0]
        rounds += 1
        used = rates[index]
        line.write_id(new_id, used)
        wait_until_answering(line, occupied + [new_id])
        time.sleep(BUSY_POLL)
        stayed = [i for i in occupied if line.answers(i)]
        moved = line.answers(new_id)
        if not moved:
            outcome = "nobody moved"
            index = max(index - 1, 0)
        elif not stayed:
            outcome = "everybody moved"
            index = min(index + 1, len(rates) - 1)
        else:
            outcome = "some moved"
        occupied = sorted(stayed + ([new_id] if moved else []))
        report(" ".join([
            f"round {rounds}: ID write {new_id} at {used} bps: {outcome};",
            f"IDs answering: {', '.join(str(i) for i in occupied)}",
        ]))
    if count is not None and len(occupied) != count:
        raise IcsSeparationError(" ".join([
            f"{len(occupied)} servos were found ({', '.join(str(i) for i in occupied)})",
            f"but {count} were expected",
        ]))
    return occupied
