"""Tracking and merging, shared by every mode (AI sheet 3.4, 3.5).

Detections of one frame (frame C, mm) are matched to tracks in belt-fixed coordinates b = x_c - s_b n:
same cap if |db| < 5 mm and |dy_c| < 5 mm. A track is decided after its last fully visible frame: the
next frame comes trigger_every_mm later, so when the cap would no longer be fully inside the view then,
this frame was its last and the decision is published now (also if a frame is lost or the cap was missed).
Exactly one decision per cap: a decided track keeps absorbing the cap's later partial views (they are
still published as observations) until it has left the view, and a track that was never fully visible
publishes no decision.
Decision: position = mean of b and y_c over the fully visible frames, referred to the last frame's count;
colour = sum of per-frame log-likelihoods, decided once; bin 3 when the combined confidence is below the
threshold, the colour is unknown, the diameter is outside 26 to 40 mm, the cap touched another, or fewer
than 2 fully visible observations.
"""
from dataclasses import dataclass, field

import numpy as np

from .contract import UNCERTAIN_BIN, UNKNOWN, CapDecision, CapObservation

GATE_MM = 5.0
DIAMETER_MM = (26.0, 40.0)
MIN_FRAMES = 2
EDGE_MARGIN_MM = 3.0


@dataclass
class Detection:
    x_c: float
    y_c: float
    diameter: float
    loglik: np.ndarray          # per class (3); all very low = unknown colour
    fully_visible: bool
    touching: bool = False
    unknown: bool = False


@dataclass
class Track:
    id: int
    b: list = field(default_factory=list)
    y: list = field(default_factory=list)
    d: list = field(default_factory=list)
    loglik: np.ndarray = None
    touching: bool = False
    unknown: int = 0
    n_full: int = 0
    last_n: int = 0             # conveyor count of the last frame it was fully visible in
    last_t: int = 0
    last_b: float = 0.0
    last_y: float = 0.0
    diameter_last: float = 0.0


class Merger:
    def __init__(self, frame_c, view_x, conf_threshold, model_version, classes=3, gate_mm=GATE_MM):
        self.fc, self.view_x, self.gate = frame_c, view_x, gate_mm
        self.thr, self.version, self.k = conf_threshold, model_version, classes
        self.tracks = {}
        self.closed = {}            # decided tracks, until they have left the view
        self.next_id = 1

    def frame(self, trig, dets):
        """One frame: returns (observations, decisions). Decisions carry t_decision_pc = 0 (set on publish)."""
        n, s_b = trig.conveyor_count, self.fc.s_b
        obs, used = [], set()
        # decided tracks stay until they have left the view, so their last partial views keep their id
        for tid in [k for k, t in self.closed.items() if t.last_b + s_b * n - 25 > self.view_x[1]]:
            del self.closed[tid]
        for det in dets:
            b = det.x_c - s_b * n
            closed = next((t for t in self.closed.values()
                           if abs(t.last_b - b) < self.gate and abs(t.last_y - det.y_c) < self.gate), None)
            if closed is not None:
                closed.last_b, closed.last_y = b, det.y_c
                cls, conf = self._class(det.loglik, det.unknown)
                obs.append(CapObservation(trig.frame_id, n, trig.t_trigger_mcu, closed.id, float(det.x_c), float(det.y_c),
                                          float(det.diameter), cls, conf, bool(det.fully_visible)))
                continue
            best, best_d = None, None
            for t in self.tracks.values():
                if t.id in used:
                    continue
                db, dy = abs(t.last_b - b), abs(t.last_y - det.y_c)
                if db < self.gate and dy < self.gate and (best is None or db + dy < best_d):
                    best, best_d = t, db + dy
            if best is None:
                best = Track(id=self.next_id, loglik=np.zeros(self.k))
                self.next_id += 1
                self.tracks[best.id] = best
            used.add(best.id)
            best.last_b, best.last_y = b, det.y_c
            cls, conf = self._class(det.loglik, det.unknown)
            obs.append(CapObservation(trig.frame_id, n, trig.t_trigger_mcu, best.id, float(det.x_c), float(det.y_c),
                                      float(det.diameter), cls, conf, bool(det.fully_visible)))
            if det.fully_visible:
                best.b.append(b)
                best.y.append(det.y_c)
                best.d.append(det.diameter)
                best.loglik = best.loglik + det.loglik
                best.unknown += int(det.unknown)
                best.touching |= det.touching
                best.n_full += 1
                best.last_n, best.last_t = n, trig.t_trigger_mcu
                best.diameter_last = det.diameter
        # decide the tracks whose cap will not be fully visible in the next frame
        decisions = []
        for t in list(self.tracks.values()):
            x_next = t.last_b + s_b * n + self.fc.trigger_mm
            r = (np.mean(t.d) if t.d else 30.0) / 2
            # margin: a detector calls a cap fully visible only a few pixels inside the border
            if x_next + r + EDGE_MARGIN_MM > self.view_x[1] or (t.id not in used and t.last_b + s_b * n > self.view_x[1]):
                if t.n_full > 0:                  # a track never fully visible is not a cap decision
                    decisions.append(self._decide(t))
                    self.closed[t.id] = t
                del self.tracks[t.id]
        return obs, decisions

    def _class(self, loglik, unknown):
        if unknown:
            return UNKNOWN, 0.0
        p = np.exp(loglik - loglik.max())
        p /= p.sum()
        k = int(p.argmax())
        return k, float(p[k])

    def _decide(self, t):
        if t.n_full == 0:
            x_c, y_c, ref = t.last_b + self.fc.s_b * t.last_n, t.last_y, t.last_n
            return CapDecision(t.id, float(x_c), float(y_c), int(ref), UNCERTAIN_BIN, 0.0, 0, 0, self.version)
        ref = t.last_n
        x_c = float(np.mean(t.b) + self.fc.s_b * ref)
        y_c = float(np.mean(t.y))
        cls, conf = self._class(t.loglik, t.unknown * 2 > t.n_full)
        d = float(np.mean(t.d))
        uncertain = (cls == UNKNOWN or conf < self.thr or not DIAMETER_MM[0] <= d <= DIAMETER_MM[1]
                     or t.touching or t.n_full < MIN_FRAMES)
        return CapDecision(t.id, x_c, y_c, int(ref), UNCERTAIN_BIN if uncertain else cls, float(conf),
                           int(t.n_full), 0, self.version)
