# SPDX-License-Identifier: GPL-3.0-or-later
"""Exercise the IRQ device and decision checks using only the standard library."""

import unittest

from irq_model import DEADLINE, MAX_AGE, REQUEST, Faults, InterruptDevice, Port, evaluate
from model import MASK, VALUE


BUFFER = 0x20000


def launch(**options):
    device = InterruptDevice(Faults(delay=1, **options), BUFFER)
    device.write(Port.DMA_DEST, 4, BUFFER)
    device.write(Port.DMA_CONTROL, 4, REQUEST)
    return device


def serve(device, repeat=False):
    device.advance()
    if not device.dispatch(False):
        raise ValueError("missing IRQ")
    device.advance()
    if not repeat:
        device.read(Port.TIMER, 4)
    device.advance()
    device.write(Port.ACK, 4, 1)
    device.advance()
    device.exception_return()


def decide(device, age, result):
    while device.tick < age + device.complete:
        device.advance()
    device.read(Port.TIMER, 4)
    device.advance()
    if result == 1:
        device.write(Port.PUBLISH, 4, VALUE)
    elif result == 3:
        device.write(Port.DMA_CONTROL, 4, 0)
    device.advance()
    device.write(Port.RESULT, 4, result)
    return evaluate(device)


class InterruptTests(unittest.TestCase):
    def test_masked_level_and_wrap(self):
        device = launch(origin=MASK)
        self.assertEqual(device.advance(), (BUFFER, bytes.fromhex("000000001248abcd00000017")))
        self.assertTrue(device.pending)
        self.assertFalse(device.dispatch(True))
        self.assertIsNone(device.advance())
        self.assertTrue(device.dispatch(False))
        self.assertEqual(device.read(Port.PENDING, 4), 1)
        self.assertFalse(device.dispatch(False))
        with self.assertRaises(ValueError):
            device.exception_return()

    def test_latency_and_ack(self):
        device = launch(line_delay=3)
        for _ in range(3):
            device.advance()
            self.assertFalse(device.dispatch(False))
        serve(device)
        self.assertEqual(device.entries, [4])
        self.assertFalse(device.pending)
        self.assertFalse(device.dispatch(False))
        self.assertEqual(decide(device, 8, 1)["outcome"], "published")

    def test_retry_without_duplicate_service(self):
        device = launch(drop_first_ack=True)
        serve(device)
        self.assertTrue(device.pending)
        serve(device, repeat=True)
        self.assertEqual(device.entries, [1, 5])
        self.assertEqual(device.acks, [3, 7])
        self.assertFalse(device.pending)
        self.assertEqual(decide(device, 10, 1)["service"], 2)

    def test_invalid_context_and_address(self):
        device = InterruptDevice(Faults(), BUFFER)
        for offset, size, value in ((Port.DMA_DEST, 4, BUFFER + 4), (Port.DMA_DEST, 2, BUFFER),
                                    (Port.ACK, 4, 1), (Port.DMA_CONTROL, 4, REQUEST),
                                    (Port.PUBLISH, 4, VALUE)):
            with self.subTest(offset=offset), self.assertRaises(ValueError):
                device.write(offset, size, value)
        with self.assertRaises(ValueError):
            device.read(Port.PENDING, 4)

    def test_bad_acknowledgement(self):
        device = launch()
        device.advance()
        self.assertTrue(device.dispatch(False))
        with self.assertRaises(ValueError):
            device.write(Port.ACK, 4, 0)
        device.write(Port.ACK, 4, 1)
        with self.assertRaises(ValueError):
            device.write(Port.ACK, 4, 1)
        with self.assertRaises(ValueError):
            device.write(Port.PUBLISH, 4, VALUE)

    def test_cancel_pending_and_future_transfer(self):
        for already_pending in (False, True):
            device = launch()
            if already_pending:
                device.advance()
            device.write(Port.DMA_CONTROL, 4, 0)
            self.assertFalse(device.dispatch(False))
            self.assertIsNone(device.advance())
            self.assertEqual(device.complete is not None, already_pending)
            with self.assertRaises(ValueError):
                device.write(Port.PUBLISH, 4, VALUE)

    def test_decision_boundary_and_known_exposure(self):
        device = launch()
        serve(device)
        boundary = decide(device, MAX_AGE, 1)
        self.assertTrue(boundary["expired_at_publication"])
        device = launch()
        serve(device)
        self.assertEqual(decide(device, MAX_AGE + 1, 2)["outcome"], "stale")
        device = launch(at_service_only=True)
        serve(device)
        self.assertTrue(decide(device, MAX_AGE + 1, 1)["expired_at_publication"])

    def test_reject_wrong_publication_and_sequence(self):
        for options, age in (({}, MAX_AGE + 1), ({"sample_id": REQUEST - 1}, 20), ({}, DEADLINE)):
            device = launch(**options)
            serve(device)
            with self.subTest(options=options, age=age), self.assertRaisesRegex(ValueError, "decision"):
                decide(device, age, 1)

    def test_reject_forged_service_order(self):
        device = launch()
        serve(device)
        device.acks[0] = device.entries[0]
        with self.assertRaisesRegex(ValueError, "eligible"):
            decide(device, 12, 1)

    def test_sink_uses_write_tick_across_wrap(self):
        for decision, rejected in ((MAX_AGE - 1, False), (MAX_AGE, True)):
            device = launch(sink_guard=True, origin=MASK - 16)
            serve(device)
            record = decide(device, decision, 1)
            self.assertEqual(record["age_at_write"], decision + 1)
            self.assertEqual(record["sink_rejected"], rejected)
            self.assertEqual(record["published"] is None, rejected)
            self.assertEqual(record["task_result"], 1)

    def test_receiving_expired_guarded_write_is_rejected(self):
        device = launch(sink_guard=True)
        serve(device)
        decide(device, MAX_AGE, 1)
        device.published = device.write_attempt
        with self.assertRaisesRegex(ValueError, "sink disposition"):
            evaluate(device)


if __name__ == "__main__":
    unittest.main()
