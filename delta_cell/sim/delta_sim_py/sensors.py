"""Sensors the MCU reads: AS5600 encoders on the arm shafts, ADXL345 accelerometer on the platform."""
import numpy as np


class Encoders:
    """AS5600, 12 bit per arm-shaft revolution. counts = floor((theta - zero) / LSB [+ noise]) mod 4096.

    zero = joint angle at count 0; the MCU uses the same value to convert back (McuConfig.encoder_zero).
    """

    def __init__(self, cfg, rng, noise=True, zero=-np.pi):
        e = cfg["encoder"]
        self.counts = int(e["counts_per_rev"])
        self.lsb = 2 * np.pi / self.counts
        self.sigma = float(e["noise_lsb_rms"]) if noise else 0.0
        self.zero = float(zero)
        self.rng = rng

    def read(self, theta):
        x = (np.asarray(theta) - self.zero) / self.lsb
        if self.sigma > 0:
            x = x + self.rng.normal(0.0, self.sigma, size=x.shape)
        return np.mod(np.floor(x).astype(np.int64), self.counts).astype(np.int32)


def platform_linear_accel(m, d, site_id, sensor_adr):
    """Platform acceleration in the world frame from the accelerometer site (gravity removed).

    MuJoCo's accelerometer, like the ADXL345, reads proper acceleration in its own frame (+9.81 m/s^2
    up at rest); rotate it to the world frame and add gravity back.
    """
    a_site = d.sensordata[sensor_adr:sensor_adr + 3]
    R = d.site_xmat[site_id].reshape(3, 3)
    return R @ a_site + m.opt.gravity
