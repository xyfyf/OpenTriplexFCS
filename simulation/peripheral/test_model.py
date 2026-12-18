# SPDX-License-Identifier: GPL-3.0-or-later
"""Standard-library tests for the synthetic device. No emulator or compiler."""

import unittest

from model import MASK, Device, Reg, Stimulus

BUFFER = 0x20000


def start(stimulus):
    device = Device(stimulus, BUFFER)
    device.write(Reg.DMA_DEST, 4, BUFFER)
    device.write(Reg.DMA_CONTROL, 4, 1)
    return device


class ModelTest(unittest.TestCase):
    def test_rollover_and_single_big_endian_transfer(self):
        device = start(Stimulus(delay=2, origin=MASK - 1, age=1))
        self.assertEqual(device.read(Reg.TIMER, 4), MASK - 1)
        self.assertIsNone(device.tick())
        self.assertEqual(device.read(Reg.TIMER, 4), MASK)
        self.assertEqual(device.read(Reg.DMA_STATUS, 4), 0)
        self.assertEqual(device.tick(), (BUFFER, bytes.fromhex("ffffffff1248abcd")))
        self.assertEqual(device.read(Reg.TIMER, 4), 0)
        self.assertEqual(device.read(Reg.DMA_STATUS, 4), 1)
        self.assertIsNone(device.tick())

    def test_cancel_discards_pending_transfer(self):
        device = start(Stimulus(delay=2))
        self.assertIsNone(device.tick())
        device.write(Reg.DMA_CONTROL, 4, 0)
        for _ in range(10):
            self.assertIsNone(device.tick())
        self.assertFalse(device.done)

    def test_watchdog_wins_collision_on_frozen_timer(self):
        device = start(Stimulus(delay=3, frozen=True, origin=9))
        device.write(Reg.WATCHDOG, 4, 3)
        for _ in range(2):
            self.assertIsNone(device.tick())
            self.assertFalse(device.expired)
            self.assertEqual(device.read(Reg.TIMER, 4), 9)
        self.assertIsNone(device.tick())
        self.assertTrue(device.expired)
        self.assertFalse(device.done)
        with self.assertRaises(ValueError):
            device.write(Reg.PUBLISH, 4, 1)
        after = Device(device.stimulus, BUFFER, restarted=True)
        self.assertEqual(after.read(Reg.CAUSE, 4), 1)
        self.assertIsNone(after.started)
        self.assertIsNone(after.published)

    def test_watchdog_disarm_and_rearm(self):
        device = Device(Stimulus(), BUFFER)
        self.assertEqual(device.read(Reg.CAUSE, 4), 0)
        device.write(Reg.WATCHDOG, 4, 2)
        device.tick()
        device.write(Reg.WATCHDOG, 4, 0)
        device.tick()
        self.assertFalse(device.expired)
        device.write(Reg.WATCHDOG, 4, 1)
        device.tick()
        self.assertTrue(device.expired)

    def test_missing_dma_never_reports_done(self):
        device = start(Stimulus(delay=None))
        for _ in range(300):
            self.assertIsNone(device.tick())
        self.assertEqual(device.read(Reg.DMA_STATUS, 4), 0)

    def test_invalid_mmio(self):
        device = Device(Stimulus(), BUFFER)
        for offset, size, value in (
                (Reg.TIMER, 4, 1), (Reg.DMA_CONTROL, 4, 1), (Reg.DMA_DEST, 4, BUFFER + 4),
                (Reg.WATCHDOG, 2, 1), (Reg.WATCHDOG, 4, -1), (Reg.RESULT, 4, MASK + 1), (32, 4, 0)):
            with self.subTest(offset=offset, size=size), self.assertRaises(ValueError):
                device.write(offset, size, value)
        for offset, size in ((Reg.TIMER, 1), (Reg.RESULT, 4), (1, 4), (32, 4)):
            with self.subTest(offset=offset, size=size), self.assertRaises(ValueError):
                device.read(offset, size)
        self.assertIsNone(device.started)
        self.assertIsNone(device.destination)
        self.assertIsNone(device.watchdog)

    def test_duplicate_start_and_writes_after_result(self):
        device = start(Stimulus())
        with self.assertRaises(ValueError):
            device.write(Reg.DMA_CONTROL, 4, 1)
        device.write(Reg.RESULT, 4, 3)
        with self.assertRaises(ValueError):
            device.tick()
        with self.assertRaises(ValueError):
            device.write(Reg.PUBLISH, 4, 1)
        self.assertIsNone(device.published)


if __name__ == "__main__":
    unittest.main()
