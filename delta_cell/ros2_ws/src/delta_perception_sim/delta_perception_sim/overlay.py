"""Camera window: the live overhead view with what the robot receives drawn on it, plus a top-view panel of
the robot side. Everything drawn comes from the published messages (CapObservationArray, CapDecision, the
MCU state for the conveyor count and the cup position, the planner's target), never from the sim's internal
state, so the window shows exactly what the robot gets. The counters use the ground truth (debug topic).

Left: live camera image; each cap of the latest frame (observation) as a circle moved to where the
conveyor has carried it since, with colour, track id and confidence. Right: top view, robot frame, from the
camera to the bins: every decided cap at its predicted position (decision + conveyor count), the pick
window, the cup, and a line from the cup to the cap it is going for.
"""
import cv2
import numpy as np

CLASS_BGR = [(40, 40, 220), (220, 90, 30), (235, 235, 235)]       # drawn colour per class (red, blue, white)
UNKNOWN_BGR = (0, 200, 255)
INK = (30, 30, 30)
PANEL_BG = (245, 245, 242)


def _cls_colour(k):
    return CLASS_BGR[k] if 0 <= k < 3 else UNKNOWN_BGR


class Overlay:
    def __init__(self, calib, frame_c, cfg, class_names, scale=0.5, panel_w=400, counters_w=190):
        self.cal, self.fc, self.cfg = calib, frame_c, cfg
        self.names = list(class_names) + ["?"]
        self.scale, self.panel_w, self.counters_w = scale, panel_w, counters_w
        c = cfg["cell"]
        self.x_range = (frame_c.X0 + calib.view_x[0] * 1e-3, c["belt_x_range"][1] + 0.01)
        self.y_range = (c["belt_centre_y"] - c["belt_width"] / 2 - 0.01, c["bins_y"] + c["bin_size"] / 2 + 0.01)

    # ---- image side -----------------------------------------------------------------------------------
    def camera(self, img_rgb, observations, obs_count, count_now, target_id):
        img = cv2.cvtColor(img_rgb, cv2.COLOR_RGB2BGR) if img_rgb.ndim == 3 else cv2.cvtColor(img_rgb, cv2.COLOR_GRAY2BGR)
        f = img.shape[1] / self.cal.w                               # image may be a scaled render of the camera
        shift = self.fc.s_b * (count_now - obs_count)               # mm the belt moved since that frame
        for o in observations:
            if not o.fully_visible and not 20 <= o.diameter <= 45:
                continue          # partial view at the image edge with no usable size: not drawn
            uv = self.cal.to_px([[o.x_c + shift, o.y_c]])[0] * f
            edge = self.cal.to_px([[o.x_c + shift + o.diameter / 2, o.y_c]])[0] * f
            r = int(np.hypot(*(edge - uv)))
            col = _cls_colour(o.colour_class)
            th = 3 if o.track_id == target_id else 1
            cv2.circle(img, (int(uv[0]), int(uv[1])), r, col, th if o.fully_visible else 1, cv2.LINE_AA)
            label = f"#{o.track_id} {self.names[o.colour_class if o.colour_class < 3 else 3]} {o.colour_conf:.2f}"
            cv2.putText(img, label, (int(uv[0] - r), int(uv[1] - r - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (255, 255, 255), 3, cv2.LINE_AA)
            cv2.putText(img, label, (int(uv[0] - r), int(uv[1] - r - 8)), cv2.FONT_HERSHEY_SIMPLEX, 0.45, INK, 1, cv2.LINE_AA)
        s = self.scale / f
        return img if abs(s - 1) < 1e-6 else cv2.resize(img, None, fx=s, fy=s, interpolation=cv2.INTER_AREA)

    # ---- top-view panel -----------------------------------------------------------------------------------
    def _px(self, x, y, h):
        (x0, x1), (y0, y1) = self.x_range, self.y_range
        # flow upward (as in the camera image), +y to the left
        u = (y1 - y) / (y1 - y0) * (self.panel_w - 20) + 10
        v = (x1 - x) / (x1 - x0) * (h - 20) + 10
        return int(u), int(v)

    def panel(self, h, decisions, count_now, cup_xy, target_id, window_mm, counters):
        c = self.cfg["cell"]
        p = np.full((h, self.panel_w + self.counters_w, 3), PANEL_BG, np.uint8)
        yb0, yb1 = c["belt_centre_y"] - c["belt_width"] / 2, c["belt_centre_y"] + c["belt_width"] / 2
        cv2.rectangle(p, self._px(self.x_range[1], yb1, h), self._px(self.x_range[0], yb0, h), (200, 215, 200), -1)
        w0, w1 = (v * 1e-3 for v in window_mm)
        cv2.rectangle(p, self._px(w1, yb1, h), self._px(w0, yb0, h), (120, 120, 120), 1)
        cv2.putText(p, "pick window", self._px(w1, yb0, h), cv2.FONT_HERSHEY_SIMPLEX, 0.4, (90, 90, 90), 1, cv2.LINE_AA)
        hb = c["bin_size"] / 2
        for k, bx in enumerate(c["bins_x"]):
            a, b = self._px(bx + hb, c["bins_y"] + hb, h), self._px(bx - hb, c["bins_y"] - hb, h)
            cv2.rectangle(p, a, b, _cls_colour(k) if k < 3 else (150, 150, 150), 2)
            cv2.putText(p, f"bin {k}", (a[0], b[1] + 14), cv2.FONT_HERSHEY_SIMPLEX, 0.4, INK, 1, cv2.LINE_AA)
        target_xy = None
        for d in decisions:
            x, y = self.fc.to_robot(d.x_c, d.y_c, count_now, d.conveyor_ref)
            if not self.x_range[0] <= x <= self.x_range[1]:
                continue
            u, v = self._px(x, y, h)
            r = max(4, int(15e-3 / (self.x_range[1] - self.x_range[0]) * (h - 20)))
            cv2.circle(p, (u, v), r, _cls_colour(d.bin if d.bin < 3 else 9), -1 if d.bin < 3 else 2, cv2.LINE_AA)
            cv2.circle(p, (u, v), r, INK, 1, cv2.LINE_AA)
            cv2.putText(p, f"#{d.track_id}", (u + r + 2, v + 4), cv2.FONT_HERSHEY_SIMPLEX, 0.35, INK, 1, cv2.LINE_AA)
            if d.track_id == target_id:
                target_xy = (u, v)
        if cup_xy is not None:
            cu = self._px(cup_xy[0], cup_xy[1], h)
            cv2.drawMarker(p, cu, (0, 0, 0), cv2.MARKER_CROSS, 14, 2)
            if target_xy is not None:
                cv2.line(p, cu, target_xy, (0, 0, 0), 2, cv2.LINE_AA)
        x0, y = self.panel_w + 10, 24
        cv2.line(p, (self.panel_w, 0), (self.panel_w, h), (200, 200, 200), 1)
        for k, v in counters.items():
            cv2.putText(p, f"{k}", (x0, y), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (90, 90, 90), 1, cv2.LINE_AA)
            cv2.putText(p, f"{v}", (x0, y + 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, INK, 2, cv2.LINE_AA)
            y += 48
        return p

    def compose(self, cam_img, panel):
        h = max(cam_img.shape[0], panel.shape[0])
        out = np.full((h, cam_img.shape[1] + panel.shape[1], 3), PANEL_BG, np.uint8)
        out[:cam_img.shape[0], :cam_img.shape[1]] = cam_img
        out[:panel.shape[0], cam_img.shape[1]:] = panel
        return out
