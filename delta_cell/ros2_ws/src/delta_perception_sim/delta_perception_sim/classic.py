"""perception:=classic. OpenCV pipeline on the camera image, as AI sheet Section 3 describes:
  1. segment the caps at half resolution by colour distance from the belt in Lab (and by being darker than
     the belt there), clean up with morphology, find contours;
  2. undistort the detected points (intrinsics from the calibration; the image itself is not remapped);
  3. top-face circle of each blob (Hough circles in the blob, else the enclosing circle); reject by
     diameter (26 to 40 mm) and circularity; a blob holding more than one cap is marked touching;
  4. pixel -> frame C through the homography at the cap-top plane;
  5. colour: mean Lab over the inner 70 % of the top face, Mahalanobis distance to one Gaussian per class
     (fitted on labelled frames, fit()); far from every class = unknown (255);
  6. tracking, merging and the bin rule: merge.Merger (shared with the other modes).
"""
import warnings

import cv2
import numpy as np

from .frames import Calibration
from .merge import DIAMETER_MM, Detection, Merger

VERSION = "classic-v1"
GATE_MM_CLASSIC = 10.0
UNKNOWN_D2 = 30.0          # Mahalanobis^2 above this for every class: unknown colour
DARKER_L = 7.0             # Lab L below the belt's (at that pixel) by more than this: cap
TOUCHING_AREA = 1.7        # blob area / top-face area above this: more than one cap (a cap's visible side
                           # wall adds ~0.3 at the belt edge; two caps are >= 2)
BELT_EDGE_MM = 2.0         # segmentation only on the belt, this far inside its edges (belt plane)
BORDER_GAP_PX = 10         # top face this far from the border when its blob touches it (full-res px)
FIT_LEVEL = 100.0          # belt lightness the labelled frames are normalised to (8-bit L)
GAIN_STRIDE = 37           # every n-th belt pixel for the frame's light level (median: caps cover < 40 %)


def lab(img):
    return cv2.cvtColor(img, cv2.COLOR_RGB2LAB).astype(np.float32)


class ClassicPerception:
    def __init__(self, calib, frame_c, opts):
        self.cal, self.fc = calib, frame_c
        # association gate 10 mm instead of the AI sheet's 5 mm (3.4): the top-face fit occasionally jumps
        # more than 5 mm between frames and split a cap into two tracks; caps are >= 48 mm apart, so 10 mm
        # stays unambiguous. Reported in results/m3/REPORT.md.
        self.merger = Merger(frame_c, calib.view_x, float(opts["conf_threshold"]), VERSION, gate_mm=GATE_MM_CLASSIC)
        self.classes = None            # [(mean, inv_cov, logdet)] per class
        self.belt = None               # belt colour in Lab
        self.mm_per_px = None
        # belt region of the half-resolution image: the side plates beyond the belt edges differ from the belt
        # as much as a cap does, and a cap near the edge merged with them into one blob reaching the border
        belt_cal = Calibration(calib.intr, frame_c, plane_mm=0.0)
        hh, wh = calib.h // 2, calib.w // 2
        uu, vv = np.meshgrid(np.arange(wh) * 2 + 1.0, np.arange(hh) * 2 + 1.0)
        y = belt_cal.to_c(calib.undistort_points(np.column_stack([uu.ravel(), vv.ravel()])))[:, 1].reshape(hh, wh)
        self.roi = (np.abs(y - frame_c.belt_y_mm) <= frame_c.belt_half_mm - BELT_EDGE_MM).astype(np.uint8) * 255
        # sparse belt pixels for the light level of each frame (the LEDs vary from frame to frame)
        self._gain_px = np.flatnonzero(self.roi.ravel())[::GAIN_STRIDE]

    # ---- training on labelled frames -------------------------------------------------------------
    def fit(self, frames):
        """frames: [(image, labels)] with ground-truth labels (cls, pixel, radius_px)."""
        feats = {k: [] for k in range(3)}
        belt, lstack = [], []
        for img, labels in frames:
            L = self._lbhalf(img)
            mask = np.zeros(L.shape[:2], np.uint8)
            for lb in labels:
                u, v = lb["pixel"]
                cv2.circle(mask, (int(u / 2), int(v / 2)), int(lb["radius_px"] * 0.8), 255, -1)
            g = self._gain(L, ref=FIT_LEVEL)             # every labelled frame to one light level
            for lb in labels:
                u, v = lb["pixel"]
                if lb["fully_visible"] and lb["cls"] in feats:
                    feats[lb["cls"]].append((self._feature(L, u / 2, v / 2, lb["radius_px"] / 2), u / 2, v / 2, g))
            px = L[(mask == 0) & (self.roi > 0)].reshape(-1, 3).astype(np.float32)
            px[:, 0] /= g                                            # to the mean light level
            belt.append(np.median(px, axis=0))
            lchan = L[..., 0].astype(np.float32) / g
            lchan[mask > 0] = np.nan
            lstack.append(lchan)
        self.belt = np.median(np.array(belt), axis=0).astype(np.float32)
        # belt lightness per pixel (the LED light is not uniform): a cap clearly darker than the belt there is
        # a cap even when its colour is close to the belt's
        with np.errstate(all="ignore"), warnings.catch_warnings():
            warnings.simplefilter("ignore", RuntimeWarning)          # pixels under a cap in every frame
            bg = np.nanmedian(np.array(lstack), axis=0)
        bg = np.where(np.isnan(bg), np.nanmedian(bg), bg)
        self.bg_L = bg.astype(np.float32)                            # belt lightness per pixel at gain 1
        self.ref_L = float(np.median(self.bg_L.ravel()[self._gain_px]))
        self.classes = []
        for k in range(3):
            X = np.array([self._flat(f, u, v, g) for f, u, v, g in feats[k]])
            if len(X) < 3:
                raise ValueError(f"classic: too few labelled caps of class {k} to fit its colour ({len(X)})")
            cov = np.cov(X.T) + np.eye(3) * 4.0         # regularised: a few frames of a few caps
            self.classes.append((X.mean(0), np.linalg.inv(cov), float(np.log(np.linalg.det(cov)))))
        return self

    def _flat(self, f, u, v, g):
        """Colour feature with its lightness corrected for the LED light at that pixel and in that frame
        (flat field from the belt map): the same cap reads the same at the belt edge and in a dim frame."""
        h, w = self.bg_L.shape
        f = np.array(f, np.float64)
        f[0] *= self.ref_L / (self.bg_L[min(h - 1, max(0, int(v))), min(w - 1, max(0, int(u)))] * g)
        return f

    def _gain(self, L, ref):
        """Light level of a frame: median lightness of sparse belt-region pixels over ref."""
        return float(np.median(L[..., 0].ravel()[self._gain_px])) / ref

    @staticmethod
    def _lbhalf(img):
        """Lab (8-bit OpenCV scale) at half resolution: colour and segmentation need no more."""
        small = cv2.resize(img, (img.shape[1] // 2, img.shape[0] // 2), interpolation=cv2.INTER_AREA)
        return cv2.cvtColor(small, cv2.COLOR_RGB2LAB)

    @staticmethod
    def _feature(L, u, v, r):
        """Mean Lab over the inner 70 % of the top face (u, v, r in L's pixels)."""
        h, w = L.shape[:2]
        rr = max(2, int(0.7 * r))
        x0, y0, x1, y1 = max(0, int(u) - rr), max(0, int(v) - rr), min(w, int(u) + rr + 1), min(h, int(v) + rr + 1)
        roi = L[y0:y1, x0:x1]
        m = np.zeros(roi.shape[:2], np.uint8)
        cv2.circle(m, (int(u) - x0, int(v) - y0), rr, 255, -1)
        return np.array(cv2.mean(roi, mask=m)[:3])

    # ---- one frame ---------------------------------------------------------------------------------
    def detect(self, img):
        h, w = img.shape[:2]
        L = self._lbhalf(img)
        # this frame's light level: the belt model is scaled to it (real cameras: LED flicker, exposure)
        g = self._gain(L, ref=self.ref_L)
        belt = self.belt.copy()
        belt[0] *= g
        d = cv2.absdiff(L, np.full_like(L, 0) + np.clip(belt, 0, 255).astype(np.uint8)).astype(np.float32)
        dist2 = cv2.transform(d * d, np.ones((1, 3), np.float32))         # sum of squares per pixel
        dark = L[..., 0].astype(np.float32) < self.bg_L * g - DARKER_L
        mask = cv2.bitwise_or((dist2 > 25.0 ** 2).astype(np.uint8), dark.astype(np.uint8)) * 255
        k = cv2.getStructuringElement(cv2.MORPH_ELLIPSE, (5, 5))
        mask = cv2.bitwise_and(cv2.morphologyEx(cv2.morphologyEx(mask, cv2.MORPH_OPEN, k), cv2.MORPH_CLOSE, k),
                               self.roi)
        cnts, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
        dets = []
        px_per_mm = 1.0 / self._mm_per_px()
        r_lo, r_hi = DIAMETER_MM[0] / 2 * px_per_mm * 0.8, DIAMETER_MM[1] / 2 * px_per_mm * 1.25
        for c in cnts:
            area = 4 * cv2.contourArea(c)                                   # full-resolution pixels
            if area < np.pi * r_lo ** 2 * 0.5:
                continue
            (cu, cv_), r_enc = cv2.minEnclosingCircle(c)
            cu, cv_, r_enc = 2 * cu, 2 * cv_, 2 * r_enc
            if abs(self.cal.to_c(self.cal.undistort_points([[cu, cv_]]))[0][1] - self.fc.belt_y_mm) > self.fc.belt_half_mm:
                continue                                                    # centre off the belt
            u, v, r = self._top_face(L[..., 0], cu, cv_, r_enc, r_lo, r_hi)
            # touching: the blob's enclosing circle is much larger than the top face. A single cap off the camera
            # axis also shows its side (~1.1 to 1.2x); two caps side by side are ~2x.
            touching = r_enc > r_hi * 1.3 or area > TOUCHING_AREA * np.pi * r * r
            # fully visible (AI sheet 1.1) = the top face is inside the image. On the grey belt the blob also holds
            # the cap's dark side wall, so the blob reaches the border a few mm before the top face does: judge the
            # top-face circle, with a wider gap where the blob touches the border, since a circle fitted inside a
            # cap cut by the border sits right against it (that gave a decision 1.5 s late).
            bx, by, bw, bh = cv2.boundingRect(c)
            hh, wh = L.shape[:2]
            at_border = bx <= 1 or by <= 1 or bx + bw >= wh - 1 or by + bh >= hh - 1
            gap = BORDER_GAP_PX if at_border else 2
            full = u - r >= gap and u + r < w - gap and v - r >= gap and v + r < h - gap
            (x_c, y_c), edge = self.cal.to_c(self.cal.undistort_points([[u, v], [u + r, v]]))
            d_mm = 2 * float(np.hypot(*(edge - [x_c, y_c])))
            ll, unknown = self._colour(L, u / 2, v / 2, r / 2, g)
            dets.append((area, Detection(float(x_c), float(y_c), d_mm, ll, bool(full), touching=bool(touching),
                                         unknown=unknown)))
        # one detection per cap: a cap's shaded side can form its own blob next to the top face, and the
        # top-face fit in it finds the same circle. Keep the larger blob of any two closer than half a cap.
        out = []
        for area, det in sorted(dets, key=lambda x: -x[0]):
            if all(np.hypot(det.x_c - o.x_c, det.y_c - o.y_c) > 0.5 * max(det.diameter, o.diameter) for o in out):
                out.append(det)
        return out

    def _mm_per_px(self):
        if self.mm_per_px is None:
            a, b = self.cal.to_c([[self.cal.w / 2, self.cal.h / 2], [self.cal.w / 2 + 100, self.cal.h / 2]])
            self.mm_per_px = float(np.hypot(*(b - a))) / 100
        return self.mm_per_px

    def _top_face(self, light_half, cu, cv_, r_enc, r_lo, r_hi):
        """The top face is the brightest, sharpest circle of the blob (the camera also sees the cap's side
        near the image edges): Hough circles on the half-resolution lightness in the blob's box (centres to
        about half a pixel, 0.15 mm at full scale), else the enclosing circle. Arguments and result in
        full-resolution pixels."""
        pad = 2
        hu, hv, hr = cu / 2, cv_ / 2, r_enc / 2
        x0, y0 = max(0, int(hu - hr) - pad), max(0, int(hv - hr) - pad)
        roi = light_half[y0:int(hv + hr) + pad, x0:int(hu + hr) + pad]
        roi = cv2.GaussianBlur(roi, (3, 3), 1.0)
        circles = cv2.HoughCircles(roi, cv2.HOUGH_GRADIENT, dp=1, minDist=r_lo / 2, param1=60, param2=12,
                                   minRadius=int(r_lo / 2), maxRadius=int(min(r_hi, r_enc * 1.05) / 2))
        if circles is not None:
            u, v, r = circles[0][0]
            return 2 * float(u + x0), 2 * float(v + y0), 2 * float(r)
        return float(cu), float(cv_), float(r_enc)

    def _colour(self, L, u, v, r, g):
        f = self._flat(self._feature(L, u, v, r), u, v, g)
        d2 = np.array([float((f - m) @ ic @ (f - m)) for m, ic, _ in self.classes])
        ll = np.array([-0.5 * d2[k] - 0.5 * self.classes[k][2] for k in range(3)])
        return ll, bool(d2.min() > UNKNOWN_D2)

    def process(self, trig, image, labels=None):
        """labels are ignored (classic must not read ground truth)."""
        dets = [] if image is None else self.detect(image)
        return self.merger.frame(trig, dets)
