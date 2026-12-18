# SPDX-License-Identifier: GPL-3.0-or-later
"""Distinguish intervention, published decisions, actuator requests and motion."""
import csv
import io

import metrics
from conditions import require


REPORT = "recovery.csv"
INPUTS = ("id", "family", "terminal", "fault", "station", "onset_frame", "end_exclusive",
          "cap_n", "evidence_policy", "rate_backup", "feedback_noise_n", "thrust_tau_ms",
          "latch_us", "climb_feedforward")
TIMES = ("first_hold", "first_limit", "first_wrong", "first_zero", "first_post_clear_zero",
         "first_ready", "first_rate_use", "first_refusal", "first_recovered")
EXTRA = (*TIMES, "max_hold_frames", "wrong_lane_frames", "post_clear_frames",
         "post_clear_zero_frames", "post_clear_active_lane_frames", "derated_steps",
         "rate_ready_lane_frames", "rate_used_lane_frames", "rate_used_frames",
         "rate_selected_frames", "rate_refusal_lane_frames", "rate_recovered_lane_frames",
         "peak_rate_error_mps")
FIELDS = (*INPUTS, *metrics.FIELDS, *EXTRA)


def disturbance(case):
    candidates = [e for e in case["events"] if e["kind"] in ("station-loss", "station-cap")]
    require(len(candidates) <= 1, "recovery report requires a single propulsion event")
    if not candidates:
        return {}, None
    fault, = candidates
    mask = fault["stations"]
    require(mask in (1, 8), "recovery report requires one outer station")
    return fault, mask.bit_length()-1


class Collector:
    """Read each frame once, using only the prior body state for sensor-time error."""
    def __init__(self, case):
        self.case = case
        self.fault, self.station = disturbance(case)
        self.counts = dict.fromkeys(EXTRA, 0)
        self.counts.update(dict.fromkeys((*TIMES, "peak_rate_error_mps")))
        self.consecutive = 0

    def mark(self, key, k):
        if self.counts[key] is None:
            self.counts[key] = k

    def __call__(self, item, row, prior, request):
        counts = self.counts
        k = item["frame"]
        if int(row["held"]):
            self.mark("first_hold", k)
            self.consecutive += 1
            counts["max_hold_frames"] = max(counts["max_hold_frames"], self.consecutive)
        else:
            self.consecutive = 0
        if int(row["limits"]):
            self.mark("first_limit", k)
        active = [x[2] if x else 0 for x in item["descent"]]
        wrong = sum(bool(mask and mask != self.fault.get("stations")) for mask in active)
        if wrong:
            counts["wrong_lane_frames"] += wrong
            self.mark("first_wrong", k)
        if self.station is not None:
            j = self.station
            new = item["command"][j]
            if new == 0:
                self.mark("first_zero", k)
            if k >= self.fault["end"]:
                counts["post_clear_frames"] += 1
                counts["post_clear_active_lane_frames"] += active.count(1 << j)
                if new == 0:
                    counts["post_clear_zero_frames"] += 1
                    self.mark("first_post_clear_zero", k)
            elif k >= self.fault["start"] and "thrust_n" in self.fault and item["plant"][1] != 3:
                # Only count committed intervals in which at least one
                # nonzero-duration phase is actually clipped by the plant.
                old = request[j] if request is not None else 2400.*9.80665/6.
                high = max(old, new) if self.case.get("latch_us") else new
                counts["derated_steps"] += int(high > self.fault["thrust_n"])
        backup = item.get("rate_backup", ())
        require(len(backup) == (3 if self.case["rate_backup"] else 0), "missing backup lanes")
        selected = {end[3] for end in item["end"][:6] if end[2]}
        used = set()
        for i, values in enumerate(backup):
            require(len(values) == 9 and all(type(x) is int and x in (0, 1) for x in values[3:7]),
                    "invalid rate disposition")
            ready, applied, refused, recovered = values[3:7]
            require(applied == int(ready and active[i] and item["height_source"][i] == 2),
                    "unpublished or unqualified backup")
            for key, word in (("ready", ready), ("refusal", refused), ("recovered", recovered)):
                if word:
                    self.mark("first_"+key, k)
                    counts[f"rate_{key}_lane_frames"] += 1
            if applied:
                require(prior is not None and prior[0] == k, "unavailable sensor-time velocity")
                self.mark("first_rate_use", k)
                counts["rate_used_lane_frames"] += 1
                used.add(i)
                counts["peak_rate_error_mps"] = max(counts["peak_rate_error_mps"] or 0.,
                                                    abs(values[8]-prior[8]))
        counts["rate_used_frames"] += bool(used)
        counts["rate_selected_frames"] += bool(selected & used)

    def preamble(self, v):
        fault = self.fault
        return (v.name, v.family, v.case["expect"]["status"], fault.get("kind", "none"),
                self.station, fault.get("start"), fault.get("end"), fault.get("thrust_n"),
                v.case["evidence_policy"], int(v.case["rate_backup"]),
                v.case.get("feedback_noise_n", 0), v.case["thrust_tau_ms"], v.case.get("latch_us", 0),
                int(v.case["climb_feedforward"]))


def extract(vectors, runs):
    out = io.StringIO()
    writer = csv.writer(out, lineterminator="\n")
    writer.writerow(FIELDS)
    for v in vectors:
        counters = Collector(v.case)
        result = metrics.measure(runs / v.name, v.case, counters)
        result.update(counters.counts)
        require(result["wrong_lane_frames"] ==
                sum(result[f"lane{i}_wrong_station_frames"] for i in range(3)),
                "inconsistent wrong station count")
        require(result["peak_request_step_n"] <= 800.+1.e-9 and
                result["switch_over_800_n_station_frames"] == 0, "receiver step exceeded")
        for key, expected in v.expected.items():
            require(result[key] == expected, f"{v.name} differs from regression field {key}")
        writer.writerow((*counters.preamble(v), *(result[k] for k in (*metrics.FIELDS, *EXTRA))))
    return out.getvalue().encode("ascii")
