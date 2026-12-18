# SPDX-License-Identifier: GPL-3.0-or-later
"""Execute outer-station loss evidence and short extrapolation on a big-endian R5F."""

import sys
from pathlib import Path

from loss_cases import INPUT, OUTPUT, NO_TRIAL, PUBLISHED, Reply, Witness, boundaries, cases
from loss_trace import replay_trace
from r5f import FLAGS, Machine, Options, Target, execute as run_target, outside
from receiver import HOST, ROOT, SCRIPT, ReplayError, check
from receiver_trace import TraceError


SCHEMA = "opentriplex-loss-instructions-1"
SOURCES = ("simulation/peripheral/loss_task.c", "simulation/distributed/descent.c")
TOOLS = (*HOST, "simulation/peripheral/loss.py", "simulation/peripheral/loss_cases.py",
         "simulation/peripheral/loss_trace.py", "simulation/distributed/execute.py",
         "simulation/reference/check.py", "simulation/reference/dynamics.py")
FUNCTIONS = ("d13_coast", "d13_observe_loss", "d13_published", "d13_interrupted")
COMPENSATION = ("common_decay", "response_fraction")
MATH = ("sin", "cos", "__sin", "__cos", "__rem_pio2", "__rem_pio2_large", "floor",
        "scalbn", "sqrt", "sqrt_data", "__math_invalid", "fabs", "fmax", "fmin")
LIBM = tuple("musl/src/math/" + name + ".c" for name in MATH)
MATH_HEADERS = ("musl/src/include/features.h", "musl/include/features.h", "musl/src/internal/libm.h",
                "musl/arch/generic/fp_arch.h", "musl/src/math/sqrt_data.h", "include/generic-musl/math.h")
# Keep conversion diagnostics on the project code. Zig's bundled math sources
# use deliberate narrowing conversions and their own internal musl headers.
COMMANDS = [[*FLAGS, "-Wconversion", "-c", name, "-o", f"unit{i}.o"] for i, name in enumerate(SOURCES)]
COMMANDS.append([*FLAGS, "-isystem", "@libc/musl/src/internal", "-isystem", "@libc/musl/arch/generic",
                 "-include", "@libc/musl/src/include/features.h", "unit0.o", "unit1.o",
                 *("@libc/" + n for n in LIBM), "-Wl,--gc-sections", "-Wl,--build-id=none",
                 "-Wl,-e,start", "-T", SCRIPT, "-o", "loss.elf"])
TARGET = Target("loss", SCHEMA, SOURCES, TOOLS, (*LIBM, *MATH_HEADERS), (*FUNCTIONS, *COMPENSATION), COMMANDS,
                INPUT.size, OUTPUT.size)


def check_calls(calls, coast, outcome):
    expected = (int(coast), int(outcome != NO_TRIAL), int(outcome == PUBLISHED), int(outcome != PUBLISHED))
    check(tuple(calls[n] for n in FUNCTIONS) == expected, "unexpected loss function calls")


class Lane(Machine):
    """One persistent D13Descent instance. The publication result is an input."""
    def __init__(self, program):
        super().__init__(TARGET, program)
        self.config = None

    def step(self, sample):
        data = sample.pack()
        if sample.boot:
            self.config = (sample.confirm, sample.mode)
            self.coast = sample.boot == 3
        check(self.config == (sample.confirm, sample.mode), "missing boot or configuration change")
        raw = self.call(data)
        check_calls(self.counts, self.coast, sample.outcome)
        if sample.mode != "compensated" or sample.outcome == NO_TRIAL:
            check(not any(self.counts[n] for n in COMPENSATION), "unexpected compensation call")
        return Reply.unpack(raw)


def campaign(program):
    records = []
    for name, samples, expected in cases():
        lane = Lane(program)
        witness = Witness()
        rows, confirmed = [], []
        for k, sample in enumerate(samples):
            reply = lane.step(sample)
            try:
                witness.verify(sample, reply)
            except (ValueError, ReplayError):
                raise ReplayError(f"reference mismatch in {name} at step {k}") from None
            if reply.evidence[2] and reply.evidence[1]:
                confirmed.append((k, reply.evidence[2]))
            rows.append(reply)
        check(confirmed == expected, "unexpected loss confirmation in " + name)
        if expected and samples[0].mode == "compensated":
            check(all(lane.calls[n] for n in COMPENSATION), "missing compensation calls")
        boundaries(name, rows)
        records.append(dict(case=name, steps=len(rows), confirmed=confirmed,
                            reference_mps=[rows[k].evidence[8] for k, _ in confirmed],
                            max_age=max(r.coast[1] for r in rows),
                            substitutions=[k for k, r in enumerate(rows) if r.coast[2]], **lane.summary()))
    return records


def execute(options):
    return run_target(options, TARGET, campaign, Lane, replay_trace)


def main():
    parser = Options(prog="loss.py", description=__doc__)
    parser.add_argument("--zig", default="zig", help="trusted Zig executable")
    parser.add_argument("--out", type=Path, help="new directory outside the checkout")
    parser.add_argument("--trace", type=Path, help="also check one supported distributed case")
    try:
        receipt = execute(parser.parse_args())
        for case in receipt["records"]:
            print("PASS", case["case"], "steps", case["steps"], "confirmed", case["confirmed"])
        if "trace" in receipt:
            row = receipt["trace"]
            print("PASS trace", row["frames"], "frames, three lanes,", row["interrupted"], "interruptions")
        return 0
    except ImportError:
        print("Loss replay requires Unicorn 2.1.4 and pyelftools 0.33.", file=sys.stderr)
    except Exception as error:
        print("Loss replay failed.", str(error) if isinstance(error, (ReplayError, TraceError))
              else type(error).__name__, file=sys.stderr)
    return 1


if __name__ == "__main__":
    sys.exit(main())
