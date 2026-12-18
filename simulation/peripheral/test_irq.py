# SPDX-License-Identifier: GPL-3.0-or-later
"""Exercise the IRQ device and decision checks using only the standard library."""

import unittest

from irq_model import (DEADLINE, MAX_AGE, MAX_READS, REQUEST, Faults, InterruptDevice,
                       Port, ReadbackFaults, evaluate)
from model import MASK, VALUE


BUFFER = 0x20000


def launch(faults=Faults, **options):
    device = InterruptDevice(faults(delay=1, **options), BUFFER)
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


def attempt(age, **options):
    device = launch(ReadbackFaults, **options)
    serve(device)
    while device.tick < device.complete + age - 1:
        device.advance()
    device.read(Port.TIMER, 4)
    device.advance()
    device.write(Port.PUBLISH, 4, VALUE)
    return device


def poll(device):
    device.advance()
    return device.read(Port.SINK_REPORT, 4)


def finish(device, result):
    device.advance()
    device.write(Port.RESULT, 4, result)
    return evaluate(device)


class ReadbackTests(unittest.TestCase):
    def test_gate_boundaries_and_wrap(self):
        for age, code, word in ((96, 5, 0x00170001), (97, 6, 0x00170002)):
            device = attempt(age, origin=MASK - 45)
            self.assertEqual(poll(device), word)
            record = finish(device, code)
            self.assertEqual(record["sink_rejected"], code == 6)
            self.assertEqual(record["published"] is not None, code == 5)
            self.assertFalse(record["report_disagrees"])

    def test_lost_reply_is_unknown_even_if_already_published(self):
        for age in (96, 97):
            device = attempt(age, report_delay=None)
            self.assertEqual([poll(device) for _ in range(8)], [0] * 8)
            with self.assertRaises(ValueError):
                poll(device)
            self.assertEqual(finish(device, 7)["task_report"], "unknown")
            for forged in (1, 5, 6):
                device.result = forged
                with self.assertRaisesRegex(ValueError, "task report"):
                    evaluate(device)

    def test_transition_at_or_after_last_read(self):
        for delay, code, last in ((8, 6, 0x00170002), (9, 7, 0)):
            device = attempt(97, report_delay=delay)
            self.assertEqual([poll(device) for _ in range(MAX_READS)], [0] * 7 + [last])
            self.assertIsNone(finish(device, code)["published"])

    def test_stale_id_and_malformed_words_never_confirm(self):
        for word in (1, 0x00160001, 0x00180001, 0x00170000, 0x00170003, 0x00170101, MASK):
            with self.subTest(word=word):
                device = attempt(97, report_override=word)
                self.assertEqual(poll(device), word)
                self.assertEqual(finish(device, 7)["task_report"], "unknown")
                device.result = 5
                with self.assertRaisesRegex(ValueError, "task report"):
                    evaluate(device)

    def test_dishonest_report_does_not_change_gate(self):
        for age, word, code in ((97, 0x00170001, 5), (96, 0x00170002, 6)):
            device = attempt(age, report_override=word)
            self.assertEqual(poll(device), word)
            record = finish(device, code)
            self.assertTrue(record["report_disagrees"])
            self.assertEqual(record["published"] is None, age == 97)
            self.assertEqual(record["sink_rejected"], age == 97)

    def test_invalid_report_access(self):
        for device in (launch(), launch(ReadbackFaults)):
            with self.assertRaises(ValueError):
                poll(device)
        device = attempt(96)
        with self.assertRaises(ValueError):
            device.read(Port.SINK_REPORT, 4)
        device.advance()
        with self.assertRaises(ValueError):
            device.read(Port.SINK_REPORT, 2)
        with self.assertRaises(ValueError):
            device.write(Port.SINK_REPORT, 4, 1)
        self.assertEqual(poll(device), 0x00170001)
        with self.assertRaises(ValueError):
            poll(device)
        with self.assertRaises(ValueError):
            device.write(Port.PUBLISH, 4, VALUE)

    def test_missing_reads_and_premature_timeout(self):
        with self.assertRaisesRegex(ValueError, "read count"):
            finish(attempt(96), 5)
        device = attempt(96, report_delay=None)
        for _ in range(7):
            poll(device)
        with self.assertRaisesRegex(ValueError, "premature"):
            finish(device, 7)

    def test_reject_forged_trace_or_result(self):
        device = attempt(97, report_delay=2)
        self.assertEqual((poll(device), poll(device)), (0, 0x00170002))
        finish(device, 6)
        for forged in (1, 5, 7, 6.0):
            device.result = forged
            with self.assertRaisesRegex(ValueError, "task report"):
                evaluate(device)
        device.result = 6
        for field, value in (("word", 0x00170001), ("word", float(0x00170002)),
                             ("tick", float(device.report_reads[-1]["tick"])),
                             ("tick", device.write_attempt),
                             ("tick", device.tick), ("tick", device.report_reads[0]["tick"])):
            previous = device.report_reads[-1][field]
            device.report_reads[-1][field] = value
            with self.assertRaisesRegex(ValueError, "report"):
                evaluate(device)
            device.report_reads[-1][field] = previous

    def test_no_feedback_before_write(self):
        device = launch(ReadbackFaults, sample_id=REQUEST - 1)
        serve(device)
        self.assertEqual(decide(device, 10, 4)["task_report"], "not-requested")
        device.report_reads.append(dict(tick=device.tick - 1, word=0x00170001))
        with self.assertRaisesRegex(ValueError, "without write"):
            evaluate(device)

    def test_invalid_readback_configuration(self):
        for options in (dict(sink_guard=False), dict(report_delay=-1), dict(report_delay=True),
                        dict(report_override=MASK + 1), dict(report_override=-1),
                        dict(report_override=1, report_delay=None)):
            with self.subTest(options=options), self.assertRaises(ValueError):
                ReadbackFaults(**options)


if __name__ == "__main__":
    unittest.main()
