"""Frame C (AI sheet 2.3): origin on the belt surface directly below the camera's optical centre, x_c along
the flow, y_c across, mm. The robot side converts with x_R = x_c + X0 + s_b (n - n_ref), y_R = y_c + Y0.

Camera to frame C, as the AI team calibrates on the real cell (AI sheet 3.1): intrinsics (from the MJCF
camera here; the sim lens has no distortion) and a homography from undistorted pixels to frame C on the
cap-top plane, fitted on a grid of points (the printed dot grid on a cap-thick spacer).
"""
import cv2
import numpy as np


class FrameC:
    def __init__(self, cfg):
        c = cfg["cell"]
        self.X0, self.Y0 = c["camera_pos"][0], c["camera_pos"][1]       # m, nominal (measured in calibration)
        cv = c["conveyor"]                                               # mm per conveyor step, exact from the drive
        self.s_b = np.pi * cv["roller_diameter"] * 1e3 / (cv["ratio"] * cv["steps_per_rev"] * cv["microsteps"])
        self.belt_z = c["belt_z"]
        self.cap_top_mm = 1e3 * sum(c["caps"]["height"]) / 2             # spacer thickness: mid cap height
        self.trigger_mm = c["trigger_every_mm"]
        self.deadline_x = c["decision_deadline_x"]
        self.belt_half_mm = c["belt_width"] / 2 * 1e3                    # belt edges at y_c = belt_y_mm +- this
        self.belt_y_mm = (c["belt_centre_y"] - self.Y0) * 1e3

    def from_robot(self, p):
        """Robot-frame point (m) -> (x_c, y_c) mm."""
        return (p[0] - self.X0) * 1e3, (p[1] - self.Y0) * 1e3

    def to_robot(self, x_c, y_c, n_now, n_ref):
        return (x_c * 1e-3 + self.X0 + self.s_b * 1e-3 * (n_now - n_ref), y_c * 1e-3 + self.Y0)


class Calibration:
    """Pixel <-> frame C on the cap-top plane, from the camera intrinsics and pose."""

    def __init__(self, intr, frame_c, plane_mm=None, grid_mm=10.0):
        self.intr = intr
        self.K = np.array(intr["K"])
        self.dist = np.array(intr["dist"])
        self.w, self.h = intr["size"]
        c, R = np.array(intr["centre"]), np.array(intr["R"])
        self.fc = frame_c
        self.plane_mm = frame_c.cap_top_mm if plane_mm is None else plane_mm
        z = frame_c.belt_z + self.plane_mm * 1e-3
        # dot grid on the plane, every grid_mm over the field of view
        xs = np.arange(-80, 81, grid_mm)
        ys = np.arange(-110, 111, grid_mm)
        P = np.array([[frame_c.X0 + x * 1e-3, frame_c.Y0 + y * 1e-3, z] for x in xs for y in ys])
        pc = (P - c) @ R
        uv = np.column_stack([self.w / 2 + self.K[0, 0] * pc[:, 0] / -pc[:, 2], self.h / 2 - self.K[1, 1] * pc[:, 1] / -pc[:, 2]])
        inside = (uv[:, 0] >= 0) & (uv[:, 0] < self.w) & (uv[:, 1] >= 0) & (uv[:, 1] < self.h)
        C = np.array([[x, y] for x in xs for y in ys], dtype=np.float64)
        self.H, _ = cv2.findHomography(uv[inside], C[inside])
        self.Hinv = np.linalg.inv(self.H)
        self.residual_mm = float(np.abs(self.to_c(uv[inside]) - C[inside]).max())
        corners = self.to_c(np.array([[0, 0], [self.w, 0], [0, self.h], [self.w, self.h]], float))
        self.view_x = (float(corners[:, 0].min()), float(corners[:, 0].max()))   # frame C x seen (mm)

    def undistort(self, img):
        return cv2.undistort(img, self.K, self.dist)

    def undistort_points(self, uv):
        """Pixel points of the raw image -> undistorted pixels (positions need it; colours do not)."""
        uv = np.asarray(uv, np.float64).reshape(-1, 1, 2)
        if not np.any(self.dist):
            return uv.reshape(-1, 2)
        return cv2.undistortPoints(uv, self.K, self.dist, P=self.K).reshape(-1, 2)

    def to_c(self, uv):
        uv = np.asarray(uv, np.float64).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(uv, self.H).reshape(-1, 2)

    def to_px(self, xy_c):
        xy = np.asarray(xy_c, np.float64).reshape(-1, 1, 2)
        return cv2.perspectiveTransform(xy, self.Hinv).reshape(-1, 2)
