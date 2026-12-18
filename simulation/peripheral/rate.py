# SPDX-License-Identifier: GPL-3.0-or-later
"""Execute the vertical-rate backup alone on a big-endian Cortex-R5F model."""

from pathlib import Path
import sys

from r5f import FLAGS, Machine, Options, Target, execute as run_target
from rate_cases import INPUT, OUTPUT, RateCheck, Reply, boundaries, cases
from rate_trace import replay_trace
from receiver import HOST, SCRIPT, ReplayError, check
from receiver_trace import TraceError


SCHEMA = "opentriplex-rate-instructions-1"
SOURCES = ("simulation/peripheral/rate_task.c", "simulation/distributed/rate_backup.c")
TOOLS = (*HOST, "simulation/peripheral/rate.py", "simulation/peripheral/rate_cases.py",
         "simulation/peripheral/rate_trace.py", "simulation/distributed/execute.py",
         "simulation/reference/check.py", "simulation/reference/dynamics.py")
FUNCTION = "d13_rate_backup"
MATH = ("musl/src/math/fabs.c", "include/generic-musl/math.h")
COMMANDS = [[*FLAGS, "-Wconversion", *SOURCES, "@libc/" + MATH[0],
             "-Wl,--gc-sections", "-Wl,--build-id=none", "-Wl,-e,start", "-T", SCRIPT, "-o", "rate.elf"]]
TARGET = Target("rate", SCHEMA, SOURCES, TOOLS, MATH, (FUNCTION,), COMMANDS, INPUT.size, OUTPUT.size)


class Lane(Machine):
    def __init__(self, program):
        super().__init__(TARGET, program)
        self.state = RateCheck()
        self.error = 0.

    def step(self, sample):
        data = sample.pack()
        check(self.calls[FUNCTION] or sample.tick == 0, "rate lane requires initialization")
        reply = Reply.unpack(self.call(data))
        check(self.counts[FUNCTION] == 1, "unexpected rate function call count")
        self.state = sample.advance(self.state)
        self.error = max(self.error, reply.compare(self.state))
        return reply

    def summary(self):
        return dict(**super().summary(), max_reference_error=self.error)


def campaign(program):
    records = []
    for name, samples, checkpoints in cases():
        lane = Lane(program)
        rows = []
        for k, sample in enumerate(samples):
            try:
                rows.append(lane.step(sample))
            except (ValueError, ReplayError) as error:
                raise ReplayError(f"{name} step {k} failed rate replay") from error
        boundaries(name, rows, checkpoints)
        records.append(dict(case=name, steps=len(rows), max_age=max(r.age for r in rows),
                            ready_count=sum(r.ready for r in rows),
                            first_ready=next((k for k, r in enumerate(rows) if r.ready), None),
                            refusals=[k for k, r in enumerate(rows) if r.refusal],
                            recoveries=[k for k, r in enumerate(rows) if r.recovered], **lane.summary()))
    return records


def execute(options):
    return run_target(options, TARGET, campaign, Lane, replay_trace)


def main():
    parser = Options(prog="rate.py", description=__doc__)
    parser.add_argument("--zig", default="zig", help="trusted Zig executable")
    parser.add_argument("--out", type=Path, help="new directory outside the checkout")
    parser.add_argument("--trace", type=Path, help="also check one supported distributed case")
    try:
        receipt = execute(parser.parse_args())
        for record in receipt["records"]:
            print("PASS", record["case"], "steps", record["steps"], "ready", record["ready_count"])
        if "trace" in receipt:
            row = receipt["trace"]
            print("PASS trace", row["frames"], "frames, three lanes, ready", row["ready_count"],
                  "host used", row["recorded_used_count"], "ready but unused", row["ready_but_unused_count"])
        return 0
    except ImportError:
        print("Rate replay requires Unicorn 2.1.4 and pyelftools 0.33.", file=sys.stderr)
    except Exception as error:
        print("Rate replay failed.", str(error) if isinstance(error, (ReplayError, TraceError))
              else type(error).__name__, file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
