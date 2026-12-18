# SPDX-License-Identifier: GPL-3.0-or-later
"""Synthetic 32-bit MMIO device. One tick per attempted ARM instruction."""

from dataclasses import dataclass
from enum import IntEnum
import struct

BASE = 0x40000000
MASK = 0xffffffff
VALUE = 0x1248abcd


class Reg(IntEnum):
    TIMER = 0
    CAUSE = 4
    DMA_DEST = 8
    DMA_CONTROL = 12
    DMA_STATUS = 16
    WATCHDOG = 20
    PUBLISH = 24
    RESULT = 28


@dataclass(frozen=True)
class Stimulus:
    delay: int | None = 24        # None suppresses completion
    age: int = 0                  # sample age at completion
    origin: int = 0               # timer origin, modulo 2**32
    frozen: bool = False


class Device:
    """The host retains the reset cause. All other device state is per boot."""

    def __init__(self, stimulus, buffer, restarted=False):
        self.stimulus = stimulus
        self.buffer = buffer
        self.restarted = restarted
        self.ticks = 0
        self.watchdog = None
        self.armed = None
        self.expired = False
        self.destination = None
        self.started = None
        self.done = False
        self.cancelled = False
        self.published = None
        self.result = None
        self.timer_reads = 0
        self.last_poll = None
        self.first_timer = None
        self.last_timer = None
        self.stamp = None

    @property
    def timer(self):
        return (self.stimulus.origin + (0 if self.stimulus.frozen else self.ticks)) & MASK

    def tick(self):
        """Return one DMA transfer, or None. Reset wins a simultaneous completion."""
        if self.expired or self.result is not None:
            raise ValueError("execution after stop")
        self.ticks += 1
        if self.watchdog is not None and self.ticks >= self.watchdog:
            self.expired = True
            return None
        delay = self.stimulus.delay
        if (self.started is not None and not self.done and not self.cancelled
                and delay is not None and self.ticks - self.started >= delay):
            self.done = True
            self.stamp = (self.timer - self.stimulus.age) & MASK
            return self.destination, struct.pack(">II", self.stamp, VALUE)
        return None

    def read(self, offset, size):
        if self.expired or self.result is not None or size != 4:
            raise ValueError("stopped device or non-word MMIO read")
        if offset == Reg.TIMER:
            self.timer_reads += 1
            if self.first_timer is None:
                self.first_timer = self.timer
            self.last_timer = self.timer
            return self.timer
        if offset == Reg.CAUSE:
            return int(self.restarted)
        if offset == Reg.DMA_STATUS:
            self.last_poll = self.ticks
            return int(self.done)
        raise ValueError("invalid MMIO read")

    def write(self, offset, size, value):
        if self.expired or self.result is not None or size != 4 or not 0 <= value <= MASK:
            raise ValueError("invalid MMIO word")
        if offset == Reg.DMA_DEST and value == self.buffer and self.started is None:
            self.destination = value
        elif offset == Reg.DMA_CONTROL and value == 1 and self.destination is not None and self.started is None:
            self.started = self.ticks
        elif offset == Reg.DMA_CONTROL and value == 0 and self.started is not None:
            self.cancelled = True
        elif offset == Reg.WATCHDOG:
            if value:
                self.armed = self.ticks
            self.watchdog = self.ticks + value if value else None
        elif offset == Reg.PUBLISH and self.published is None:
            self.published = value
        elif offset == Reg.RESULT and self.result is None:
            self.result = value
        else:
            raise ValueError(f"invalid MMIO write at offset {offset:#x}, value {value:#x}")
