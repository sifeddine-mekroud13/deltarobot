"""Overhead camera: OV9782 colour global shutter, 1280 x 800, image long axis across the belt
(robot.yaml cell.camera, Tech Sheet E15, AI sheet 2.2). Renders the MJCF camera "overhead".

Lighting: the real camera is lit by its two LED bars and shielded from room light (AI sheet 2.2), so the
camera renders from its own copy of the model with the room lights and the headlight off and only the
LED bars on. Per frame, the LED intensity varies by lighting_jitter (fraction) and the sensor adds noise.
Image orientation: rows run along the belt (flow toward the top of the image), columns across it
(+y of the robot frame to the left).

Ground truth for the AI team: for every cap in view, its id, colour, class, robot-frame top-centre
position, pixel position, radius in pixels and whether it is fully inside the image.
"""
import copy

import mujoco
import numpy as np


class Camera:
    def __init__(self, cfg, model, pool, rng, lighting_jitter=0.1, mono=False, noise_dn=2.0):
        c = cfg["cell"]
        self.w, self.h = c["camera"]["resolution"]
        self.src = model.m
        self.m = copy.deepcopy(model.m)
        self.d = model.d
        self.pool, self.rng = pool, rng
        self.jitter, self.mono, self.noise = float(lighting_jitter), mono, noise_dn
        m = self.m
        self.cam = m.camera("overhead").id
        self.leds = [m.light("leda").id, m.light("ledb").id]
        for i in range(m.nlight):
            if i not in self.leds:
                m.light_active[i] = 0
        m.vis.headlight.active = 0
        m.vis.quality.shadowsize = 0
        self.led_diffuse = m.light_diffuse[self.leds].copy()
        self.renderer = mujoco.Renderer(m, self.h, self.w)
        self.live_renderer = None
        self.cap_geoms = pool.geom + pool.vis
        fovy = np.radians(m.cam_fovy[self.cam])
        self.f = (self.h / 2) / np.tan(fovy / 2)                   # pixels (square pixels)
        self.K = np.array([[self.f, 0, self.w / 2], [0, self.f, self.h / 2], [0, 0, 1.0]])
        self.belt_z, self.belt_y, self.belt_w = c["belt_z"], c["belt_centre_y"], c["belt_width"]

    def _sync(self):
        """Copy what changes at run time (the caps' size, colour and bounds) into the camera's model."""
        g = self.cap_geoms
        for f in ("geom_size", "geom_rgba", "geom_rbound", "geom_aabb"):
            getattr(self.m, f)[g] = getattr(self.src, f)[g]

    def pose(self):
        """Camera centre and rotation (columns = camera x, y, z axes in the world; it looks along -z)."""
        return self.d.cam_xpos[self.cam].copy(), self.d.cam_xmat[self.cam].reshape(3, 3).copy()

    def project(self, pts):
        """World points (N, 3) -> pixel (u right, v down), with the image centre at (w/2, h/2)."""
        c, R = self.pose()
        pc = (np.atleast_2d(pts) - c) @ R
        z = -pc[:, 2]
        u = self.w / 2 + self.f * pc[:, 0] / z
        v = self.h / 2 - self.f * pc[:, 1] / z
        return np.column_stack([u, v])

    def capture(self):
        """Render one frame (RGB uint8 h x w x 3, or h x w if mono) and its ground-truth labels."""
        self._sync()
        k = 1 + self.rng.uniform(-self.jitter, self.jitter)
        self.m.light_diffuse[self.leds] = np.clip(self.led_diffuse * k, 0, 1)
        self.renderer.update_scene(self.d, camera=self.cam)
        img = self.renderer.render().astype(np.float32)
        if self.noise:
            img += self.rng.normal(0, self.noise, img.shape)
        img = np.clip(img, 0, 255).astype(np.uint8)
        if self.mono:
            img = (0.299 * img[..., 0] + 0.587 * img[..., 1] + 0.114 * img[..., 2]).astype(np.uint8)
        return img, self.labels()

    def render_live(self):
        """The view for the camera window: same camera, no jitter or noise, and no random draws (watching a
        run must not change it)."""
        self._sync()
        self.m.light_diffuse[self.leds] = self.led_diffuse
        if self.live_renderer is None:                  # half resolution: it is shown at half size
            self.live_renderer = mujoco.Renderer(self.m, self.h // 2, self.w // 2)
        self.live_renderer.update_scene(self.d, camera=self.cam)
        return self.live_renderer.render()

    def labels(self):
        out = []
        for cap in self.pool.caps:
            if cap is None or cap.state not in ("belt", "gripped"):
                continue
            p = self.pool.pos(cap)
            top = p + [0, 0, cap.height / 2]
            uv = self.project(top)[0]
            edge = self.project(top + [cap.diameter / 2, 0, 0])[0]
            r_px = float(np.hypot(*(edge - uv)))
            inside = (uv[0] - r_px >= 0 and uv[0] + r_px < self.w and uv[1] - r_px >= 0 and uv[1] + r_px < self.h)
            near = -r_px <= uv[0] < self.w + r_px and -r_px <= uv[1] < self.h + r_px
            if near:
                out.append(dict(id=cap.id, colour=cap.colour, cls=cap.cls, expected_bin=cap.expected_bin,
                                world=top.tolist(), pixel=uv.tolist(), radius_px=r_px, diameter=cap.diameter,
                                height=cap.height, fully_visible=bool(inside)))
        return out

    def intrinsics(self):
        """K (3x3) and the camera pose, as a calibration would give them (no lens distortion in the sim)."""
        c, R = self.pose()
        return dict(K=self.K.tolist(), dist=[0.0] * 5, centre=c.tolist(), R=R.tolist(), size=[self.w, self.h])
