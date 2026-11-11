"""Scoring of a run against ground truth (never fed back to perception or motion).

Per cap: its colour and expected bin; the decision perception published for it (matched to the cap at the
decision's conveyor_ref frame, nearest cap within 10 mm), its position error, its latency (decision time
minus the trigger time of the cap's last fully visible frame, both on the sim clock; classic's measured
processing time is added to the sim clock) and where the cap really was when it was published; the
planner's PickEvent; where the cap ended. Outcome: sorted (its bin: the colour's bin, or bin 3 for an off-colour cap), uncertain (bin 3, but it
had a class colour), wrong_bin, missed (overflow or lost, with the reason), on_belt (still travelling when
the run ended, left out of the rates).
"""
import csv
import json

import numpy as np

import delta_core

MATCH_MM = 10.0


class Scoring:
    def __init__(self, cell, frame_c, opts):
        self.cell, self.fc, self.o = cell, frame_c, opts
        self.frames = {}         # conveyor_count -> (trigger, ground truth labels)
        self.dec = {}            # cap id -> dict
        self.track_cap = {}      # track id -> cap id
        self.events = {}         # cap id -> PickEvent
        self.unmatched = 0

    def frame(self, trig, gt):
        self.frames[trig.conveyor_count] = (trig, gt)

    def decision(self, d):
        trig, gt = self.frames.get(d.conveyor_ref, (None, []))
        best, err = None, None
        for g in gt:
            x, y = self.fc.from_robot(g["world"])
            e = float(np.hypot(x - d.x_c, y - d.y_c))
            if best is None or e < err:
                best, err = g, e
        if best is None or err > MATCH_MM:
            self.unmatched += 1
            return
        self.track_cap[d.track_id] = best["id"]
        cap = next((c for c in self.cell.pool.caps if c is not None and c.id == best["id"]), None)
        x_now = float(self.cell.pool.pos(cap)[0]) if cap is not None else None    # where the cap is when published
        self.dec[best["id"]] = dict(track_id=d.track_id, bin=d.bin, confidence=d.confidence, n_frames=d.n_frames,
                                    pos_err_mm=err, latency_ms=(d.t_decision_pc - trig.t_trigger_mcu) * 1e-3,
                                    x_at_decision=x_now,
                                    decision_x_robot=self.fc.to_robot(d.x_c, d.y_c, d.conveyor_ref, d.conveyor_ref)[0])

    def pick(self, e):
        cid = self.track_cap.get(e.track_id)
        if cid is not None:
            self.events[cid] = e

    def rows(self):
        out = []
        for cap in self.cell.caps:
            d, e = self.dec.get(cap.id), self.events.get(cap.id)
            if cap.state == "bin":
                outcome = ("sorted" if cap.bin == cap.expected_bin else
                           "uncertain" if cap.bin == 3 else "wrong_bin")
            elif cap.state in ("overflow", "lost"):
                outcome = "missed"
            else:
                outcome = "on_belt"
            reason = ""
            if outcome == "missed":
                if d is None:
                    reason = "no decision"
                elif e is None:
                    reason = "robot busy"
                else:
                    reason = {delta_core.PickReason.TooLate: "too late", delta_core.PickReason.GripFailed: "grip failed",
                              delta_core.PickReason.Dropped: "dropped", delta_core.PickReason.Unreachable: "unreachable",
                              delta_core.PickReason.Placed: "lost after placing"}[e.reason]
            out.append(dict(
                cap_id=cap.id, colour=cap.colour, colour_class=cap.cls, expected_bin=cap.expected_bin, lane=cap.lane,
                diameter_mm=round(cap.diameter * 1e3, 2), height_mm=round(cap.height * 1e3, 2),
                mass_g=round(cap.mass * 1e3, 2), t_spawn_s=round(cap.t_spawn, 3),
                track_id=d["track_id"] if d else "", decision_bin=d["bin"] if d else "",
                confidence=round(d["confidence"], 3) if d else "", n_frames=d["n_frames"] if d else "",
                pos_err_mm=round(d["pos_err_mm"], 3) if d else "", decision_latency_ms=round(d["latency_ms"], 1) if d else "",
                x_at_decision_mm=round(d["x_at_decision"] * 1e3, 1) if d and d["x_at_decision"] is not None else "",
                pick_reason=str(e.reason).split(".")[-1] if e else "", attempts=e.attempts if e else "",
                grip_confirmed=e.grip_confirmed if e else "", t_pick_s=round(e.t_pick_us * 1e-6, 3) if e and e.t_pick_us else "",
                cycle_time_s=round(e.cycle_time_s, 3) if e and e.cycle_time_s else "",
                final=cap.state, final_bin=cap.bin if cap.state == "bin" else "", outcome=outcome, miss_reason=reason,
                slipped_mm=round(cap.slipped_mm, 2)))
        return out

    def summary(self, task):
        rows = self.rows()
        done = [r for r in rows if r["outcome"] != "on_belt"]
        n = max(len(done), 1)
        count = lambda k: sum(r["outcome"] == k for r in done)
        reasons = {}
        for r in done:
            if r["outcome"] == "missed":
                reasons[r["miss_reason"]] = reasons.get(r["miss_reason"], 0) + 1
        placed = [r for r in rows if r["final"] == "bin"]
        t_end = task.t
        picks = [e for e in task.events if e.reason == delta_core.PickReason.Placed]
        t0 = min((e.t_pick_us for e in picks), default=0) * 1e-6
        dec = list(self.dec.values())
        decided_known = [(self.dec[r["cap_id"]], r) for r in rows if r["cap_id"] in self.dec and r["colour_class"] != 255]
        colour_ok = sum(d["bin"] == r["expected_bin"] for d, r in decided_known if d["bin"] != 3)
        colour_n = sum(d["bin"] != 3 for d, r in decided_known)
        passed = [r for r in rows if r["outcome"] != "on_belt" or (r["cap_id"] in self.dec)]
        errs = np.array([d["pos_err_mm"] for d in dec]) if dec else np.zeros(1)
        lat = np.array([d["latency_ms"] for d in dec]) if dec else np.zeros(1)
        cyc = [e.cycle_time_s for e in picks if e.cycle_time_s > 0]
        return dict(
            sim_time_s=round(t_end, 3), caps_spawned=len(rows), caps_finished=len(done),
            sorted_correctly=count("sorted"), uncertain=count("uncertain"), wrong_bin=count("wrong_bin"),
            missed=count("missed"), missed_reasons=reasons,
            sorted_rate=count("sorted") / n, missed_rate=count("missed") / n, wrong_rate=count("wrong_bin") / n,
            picks_per_min=len(picks) / max(t_end - t0, 1e-9) * 60 if picks else 0.0,
            caps_in_bins=len(placed), pick_events=len(task.events),
            mean_cycle_s=float(np.mean(cyc)) if cyc else None,
            perception=dict(mode=self.o["perception"], decisions=len(task.decisions), matched=len(dec),
                            unmatched=self.unmatched,
                            detection_rate=len(dec) / max(len(passed), 1),
                            pos_err_rms_mm=float(np.sqrt(np.mean(errs ** 2))), pos_err_max_mm=float(errs.max()),
                            latency_p50_ms=float(np.percentile(lat, 50)), latency_p99_ms=float(np.percentile(lat, 99)),
                            latency_max_ms=float(lat.max()),
                            x_at_decision_max_mm=float(max((d["x_at_decision"] for d in dec if d["x_at_decision"] is not None),
                                                           default=float("nan")) * 1e3),
                            colour_accuracy=colour_ok / colour_n if colour_n else None,
                            uncertain_rate=sum(d["bin"] == 3 for d in dec) / max(len(dec), 1),
                            cpu_ms_mean=float(np.mean(task.cpu_ms)) if task.cpu_ms else None,
                            cpu_ms_p99=float(np.percentile(task.cpu_ms, 99)) if task.cpu_ms else None),
            robot=dict(missed_full_steps=task.cell.sim.missed_steps().tolist(), mcu_fault=int(task.out.fault) if task.out else 0,
                       mcu_rejects=len(task.mcu_rejects)),
            faults_injected=dict(task.cell.stats),
        )

    def write(self, task, run_dir):
        rows = self.rows()
        with open(f"{run_dir}/picks.csv", "w", newline="") as f:
            w = csv.DictWriter(f, fieldnames=list(rows[0].keys()) if rows else ["cap_id"])
            w.writeheader()
            w.writerows(rows)
        s = self.summary(task)
        json.dump(s, open(f"{run_dir}/summary.json", "w"), indent=1, default=float)
        return s
