"""Live MuJoCo viewer for a running DeltaSim, paced to wall-clock time.

Pacing only decides when the loop waits; the simulation itself never reads the wall clock, so a
run watched in the viewer is identical to the same run headless.
"""
import time

import mujoco
import mujoco.viewer


class LiveViewer:
    def __init__(self, sim, speed=1.0, follow=False, fps=30.0, shadows=False):
        self.sim, self.speed, self.follow = sim, speed, follow
        if not shadows:
            # Rendering only. The CAD scene with shadow maps takes ~20 ms per frame on an integrated GPU,
            # and sync() waits for the frame, so shadows would hold the sim below real time.
            sim.mdl.m.light_castshadow[:] = 0
        self.v = mujoco.viewer.launch_passive(sim.mdl.m, sim.mdl.d)
        self.every_us = int(1e6 / fps)
        self.next_sync = 0
        self.wall0 = self.t0 = None
        cam = self.v.cam
        cam.lookat[:] = [-0.06, 0.0, -0.25]
        cam.distance, cam.azimuth, cam.elevation = 0.75, 140, -25

    @property
    def running(self):
        return self.v.is_running()

    def __call__(self, sim):
        """on_tick hook: sync the viewer at ~fps and wait so sim time follows wall time x speed."""
        if sim.t_us < self.next_sync:
            return
        self.next_sync = sim.t_us + self.every_us
        if self.wall0 is None:
            self.wall0, self.t0 = time.perf_counter(), sim.t
        if self.follow:
            self.v.cam.lookat[:] = sim.mdl.d.xpos[sim.mdl.platform]
        self.v.sync()
        if self.speed and self.speed > 0:
            ahead = (sim.t - self.t0) / self.speed - (time.perf_counter() - self.wall0)
            if ahead > 0:
                time.sleep(ahead)
        if not self.v.is_running():
            raise KeyboardInterrupt

    def close(self, timeout=3.0):
        """Close and wait for the viewer's render thread: exiting while it still runs races with
        glfw.terminate() at interpreter exit and segfaults (MuJoCo 3.16, passive viewer)."""
        import glfw
        glfw.ERROR_REPORTING = "ignore"          # 'GLFW library is not initialized' at exit
        self.v.close()
        end = time.perf_counter() + timeout
        while self.v.is_running() and time.perf_counter() < end:
            time.sleep(0.02)
        time.sleep(0.3)
