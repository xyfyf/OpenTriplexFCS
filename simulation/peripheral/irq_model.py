# SPDX-License-Identifier: GPL-3.0-or-later
"""A one-request DMA device and synthetic level-triggered interrupt line."""

from dataclasses import dataclass
from enum import IntEnum
import struct

from model import MASK, VALUE


class Port(IntEnum):
    TIMER = 0
    STARTED = 4
    DMA_DEST = 8
    DMA_CONTROL = 12
    PENDING = 16
    ACK = 20
    PUBLISH = 24
    RESULT = 28
    UNMASK_AT = 32
    CONSUME_AT = 36
    AT_SERVICE_ONLY = 40
    SINK_REPORT = 44


REQUEST = 23
DEADLINE = 320
MAX_AGE = 96
MAX_READS = 8


class ReplayError(ValueError):
    """Diagnostics that do not include host arguments, file names or task data."""


def check(condition, message):
    if not condition:
        raise ReplayError(message)


@dataclass(frozen=True)
class Faults:
    delay: int | None = 32
    line_delay: int = 0
    unmask_at: int = 0
    consume_at: int = 0
    old_by: int = 0
    sample_id: int = REQUEST
    drop_first_ack: bool = False
    at_service_only: bool = False
    sink_guard: bool = False
    origin: int = 0


@dataclass(frozen=True)
class ReadbackFaults(Faults):
    sink_guard: bool = True
    report_delay: int | None = 0
    report_override: int | None = None

    def __post_init__(self):
        check(self.sink_guard is True, "readback requires gated sink")
        check(self.report_delay is None or
              (type(self.report_delay) is int and self.report_delay >= 0), "invalid report delay")
        check(self.report_override is None or
              (type(self.report_override) is int and 0 <= self.report_override <= MASK
               and self.report_delay is not None), "invalid report override")


class InterruptDevice:
    def __init__(self, faults, buffer):
        self.faults = faults
        self.buffer = buffer
        self.tick = 0
        self.destination = self.start = self.complete = self.stamp = None
        self.pending = self.active = False
        self.entries, self.acks, self.returns = [], [], []
        self.service = self.last_timer = self.first_unmasked = None
        self.cancelled = self.write_attempt = self.published = self.result = None
        self.report_reads = []

    @property
    def timer(self):
        return (self.faults.origin + self.tick) & MASK

    def advance(self):
        check(self.result is None, "tick after result")
        self.tick += 1
        f = self.faults
        if (self.start is not None and self.complete is None and self.cancelled is None
                and f.delay is not None and self.tick - self.start >= f.delay):
            self.complete = self.tick
            self.stamp = (self.timer - f.old_by) & MASK
            self.pending = True
            return self.destination, struct.pack(">III", self.stamp, VALUE, f.sample_id)
        return None

    def dispatch(self, masked):
        if not masked and self.first_unmasked is None:
            self.first_unmasked = self.tick
        if (not masked and not self.active and self.pending
                and self.tick >= self.complete + self.faults.line_delay):
            self.active = True
            self.entries.append(self.tick)
            return True
        return False

    def exception_return(self):
        check(self.active and len(self.acks) == len(self.entries), "return without acknowledgement")
        self.active = False
        self.returns.append(self.tick)

    def read(self, offset, size):
        check(size == 4 and self.result is None, "invalid IRQ read")
        if offset == Port.SINK_REPORT:
            f = self.faults
            check(isinstance(f, ReadbackFaults) and self.write_attempt is not None
                  and not self.active and self.tick > self.write_attempt, "invalid report read")
            if self.report_reads:
                last = self.report_reads[-1]
                check(len(self.report_reads) < MAX_READS and last["word"] == 0
                      and last["tick"] < self.tick, "extra report read")
            word = 0
            if f.report_delay is not None and self.tick - self.write_attempt >= f.report_delay:
                word = (f.sample_id << 16) | (1 if self.published is not None else 2)
                if f.report_override is not None:
                    word = f.report_override
            self.report_reads.append(dict(tick=self.tick, word=word))
            return word
        if offset == Port.TIMER:
            if self.active:
                check(self.service is None, "duplicate mailbox transfer")
                self.service = self.tick
            else:
                self.last_timer = self.tick
            return self.timer
        if offset == Port.STARTED and self.start is not None:
            return (self.faults.origin + self.start) & MASK
        if offset == Port.PENDING and self.active:
            return int(self.pending)
        if offset == Port.UNMASK_AT:
            return self.faults.unmask_at
        if offset == Port.CONSUME_AT:
            return self.faults.consume_at
        if offset == Port.AT_SERVICE_ONLY:
            return int(self.faults.at_service_only)
        raise ValueError("invalid IRQ read register or context")

    def write(self, offset, size, value):
        check(size == 4 and self.result is None and 0 <= value <= MASK, "invalid IRQ write")
        if offset == Port.ACK:
            check(self.active and self.pending and value == 1 and len(self.acks) < len(self.entries),
                  "invalid acknowledgement")
            self.acks.append(self.tick)
            if not (self.faults.drop_first_ack and len(self.acks) == 1):
                self.pending = False
            return
        check(not self.active, "unexpected IRQ write")
        if offset == Port.DMA_DEST and self.destination is None and value == self.buffer:
            self.destination = value
        elif (offset == Port.DMA_CONTROL and self.destination is not None
              and self.start is None and value == REQUEST):
            self.start = self.tick
        elif offset == Port.DMA_CONTROL and self.start is not None and not value and self.cancelled is None:
            self.pending = False
            self.cancelled = self.tick
        elif offset == Port.PUBLISH and self.write_attempt is None and value == VALUE:
            check(self.service is not None and not self.pending and self.cancelled is None,
                  "publication without completed service")
            self.write_attempt = self.tick
            # Optional extra hardware assumption. The sink owns the original
            # timestamp and can atomically reject the write on its own clock read.
            if not self.faults.sink_guard or ((self.timer - self.stamp) & MASK) <= MAX_AGE:
                self.published = self.tick
        elif offset == Port.RESULT and self.start is not None and not self.pending:
            self.result = value
        else:
            raise ValueError("invalid IRQ write register or sequence")


def evaluate_report(d, rejected):
    """Audit the observed MMIO trace independently of the receiver's response code."""
    f = d.faults
    if d.write_attempt is None:
        check(not d.report_reads, "report without write")
        return dict(report_reads=[], task_report="not-requested", report_disagrees=False)
    check(1 <= len(d.report_reads) <= MAX_READS, "report read count")
    due = None if f.report_delay is None else d.write_attempt + f.report_delay
    expected = REQUEST * 65536 + 1 + int(rejected)
    if f.report_override is not None:
        expected = f.report_override
    previous, word = d.write_attempt, 0
    for item in d.report_reads:
        check(type(item) is dict and type(item.get("tick")) is int
              and type(item.get("word")) is int, "invalid report trace")
        tick = item["tick"]
        check(word == 0 and previous < tick < d.tick, "report order")
        word = item["word"]
        check(word == (expected if due is not None and tick >= due else 0), "incorrect report word")
        previous = tick
    check(word or len(d.report_reads) == MAX_READS, "premature report timeout")
    request, status = divmod(word, 65536)
    want = 7
    if request == REQUEST and status in (1, 2):
        want = 4 + status
    check(type(d.result) is int and d.result == want, "task report mismatch")
    report = {5: "accepted", 6: "rejected", 7: "unknown"}[want]
    return dict(report_reads=d.report_reads, task_report=report,
                report_disagrees=(want == 5 and rejected) or (want == 6 and not rejected))


def evaluate(device):
    """Compare executed firmware with an independent decision and ordering oracle."""
    d, f = device, device.faults
    check(d.result is not None and not d.active and not d.pending and d.start is not None
          and d.last_timer is not None, "incomplete transaction")
    check(len(d.entries) == len(d.acks) == len(d.returns), "incomplete interrupt")
    if d.complete is not None:
        check(d.complete - d.start == f.delay and d.stamp == (f.origin + d.complete - f.old_by) & MASK,
              "DMA timing or timestamp")
    else:
        check(f.delay is None or (d.cancelled is not None and d.cancelled < d.start + f.delay),
              "missing DMA completion")
    if d.entries:
        check(d.complete is not None and d.first_unmasked is not None and d.service is not None
              and d.entries[0] == max(d.complete + f.line_delay, d.first_unmasked)
              and d.entries[0] < d.service < d.acks[0], "interrupt not delivered when eligible")
        check(len(d.entries) == 1 + int(f.drop_first_ack), "acknowledgement count")
        for i, (enter, ack, resume) in enumerate(zip(d.entries, d.acks, d.returns)):
            check(enter < ack < resume and (not i or d.returns[i - 1] < enter),
                  "invalid interrupt transaction order")
    else:
        check(d.service is None, "service without interrupt")
    if d.first_unmasked is not None:
        check(d.first_unmasked - d.start >= f.unmask_at, "unmasked too early")

    def age(tick):
        if tick is None or d.complete is None or tick < d.complete:
            return None
        return (tick + f.origin - d.stamp) & MASK

    service_age = age(d.service)
    decision_age = age(d.last_timer)
    elapsed = d.last_timer - d.start
    if elapsed >= DEADLINE:
        want = 3
    else:
        check(d.service is not None and d.service <= d.last_timer and elapsed >= f.consume_at,
              "result before service or consumption")
        if f.sample_id != REQUEST:
            want = 4
        else:
            want = 2 if (service_age if f.at_service_only else decision_age) > MAX_AGE else 1
    readback = isinstance(f, ReadbackFaults)
    if not readback or want != 1:
        check(d.result == want, "decision mismatch")
    check((d.write_attempt is not None) == (want == 1) and
          (d.cancelled is not None) == (want == 3), "decision or publication mismatch")
    if d.cancelled is not None:
        check(d.last_timer < d.cancelled <= d.tick and
              (not d.returns or d.returns[-1] < d.cancelled), "early cancellation")
    rejected = False
    if d.write_attempt is not None:
        check(d.last_timer < d.write_attempt <= d.tick and d.returns[-1] < d.write_attempt,
              "publication outside completed transaction")
        rejected = f.sink_guard and ((d.write_attempt - d.complete + f.old_by) & MASK) > MAX_AGE
    check(d.published == (None if rejected else d.write_attempt), "sink disposition")
    report = evaluate_report(d, rejected) if readback else {}
    outcome = {1: "published", 2: "stale", 3: "timeout", 4: "wrong-transfer"}[want]
    return {
        "outcome": "sink-rejected" if rejected else outcome, "task_result": d.result,
        "ticks": d.tick, "dma_start": d.start, "dma_complete": d.complete,
        "first_unmasked": d.first_unmasked, "irq_enter": d.entries,
        "irq_ack_write": d.acks, "irq_return": d.returns, "service": d.service,
        "decision": d.last_timer, "write_attempt": d.write_attempt, "published": d.published,
        "sink_rejected": rejected, "cancelled": d.cancelled, "age_at_write": age(d.write_attempt),
        "elapsed": elapsed, "age_at_service": service_age, "age_at_decision": decision_age,
        "age_at_publication": age(d.published),
        "expired_at_publication": d.published is not None and age(d.published) > MAX_AGE,
        **report,
    }
