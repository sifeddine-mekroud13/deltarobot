"""perception:=truth. Reads the caps' poses from the sim at each trigger instant (the ground-truth labels of
that frame), converts them to frame C itself, and goes through the same merging and bin rule as every mode.
Made worse on purpose by pos_noise_mm, misclass_rate (and latency_ms, applied by the caller)."""
import numpy as np

from .contract import UNKNOWN
from .merge import Detection, Merger

VERSION = "truth-v1"
CONF = 0.97          # confidence of a correct colour; a misclassified cap gets the same (it does not know)


class TruthPerception:
    def __init__(self, frame_c, view_x, opts, rng):
        self.fc, self.rng = frame_c, rng
        self.noise = float(opts["pos_noise_mm"])
        self.misclass = float(opts["misclass_rate"])
        self.merger = Merger(frame_c, view_x, float(opts["conf_threshold"]), VERSION)

    def process(self, trig, image, labels):
        """labels: ground truth of this frame (sim). The image is not used."""
        dets = []
        for g in labels:
            x, y = self.fc.from_robot(g["world"])
            x += self.rng.normal(0, self.noise)
            y += self.rng.normal(0, self.noise)
            ll = np.full(3, np.log((1 - CONF) / 2))
            unknown = g["cls"] == UNKNOWN
            if not unknown:
                k = g["cls"]
                if self.rng.random() < self.misclass:
                    k = int(self.rng.choice([c for c in range(3) if c != k]))
                ll[k] = np.log(CONF)
            dets.append(Detection(x, y, g["diameter"] * 1e3 + self.rng.normal(0, self.noise), ll,
                                  g["fully_visible"], unknown=unknown))
        return self.merger.frame(trig, dets)
