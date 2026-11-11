"""Watch the robot run pick-and-place cycles in the MuJoCo viewer, in real time (Milestone 2).

  python sim/tools/view_m2.py                         # 20 cycles at 40 m/s² (sized per move), real time
  python sim/tools/view_m2.py --a_max 60 --speed 0.25 # watch steps being lost, in slow motion
  python sim/tools/view_m2.py --follow --shaper
"""
import argparse
import os
import sys
import time

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.dirname(HERE))
from delta_sim_py.cycles import Feeder, plan_sequence, random_caps  # noqa: E402
from delta_sim_py.dynamics import Sizer  # noqa: E402
from delta_sim_py.robot import Robot  # noqa: E402
from delta_sim_py.sim import DeltaSim  # noqa: E402
from delta_sim_py.viewer import LiveViewer  # noqa: E402


def main(argv=None):
    robot = Robot.from_yaml()
    ap = argparse.ArgumentParser(description=__doc__.split("\n")[0])
    ap.add_argument("--cycles", type=int, default=20)
    ap.add_argument("--a_max", type=float, default=robot.cfg["motion"]["a_max"], help="m/s^2")
    ap.add_argument("--shaper", action="store_true", help="ZV shaper on (default off)")
    ap.add_argument("--stepper", choices=("realistic", "ideal"), default="realistic")
    ap.add_argument("--speed", type=float, default=1.0, help="real-time factor (0.5 = slow motion)")
    ap.add_argument("--follow", action="store_true", help="camera follows the platform")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--close", action="store_true", help="close the viewer when the cycles are done")
    args = ap.parse_args(argv)
    sim = DeltaSim(robot, shaper=args.shaper, stepper_model=args.stepper, seed=args.seed)
    viewer = LiveViewer(sim, speed=args.speed, follow=args.follow)
    try:
        sim.run_until(0.3, on_tick=viewer)
        caps = random_caps(robot, args.cycles, np.random.default_rng(args.seed), first=(0, 0.08, 0))
        segs = plan_sequence(robot, sim.home, caps, sim.t_us + 5000, a_max=args.a_max, sizer=Sizer(robot, sim.params))
        sim.run_until(segs[-1].t1 + 0.5, feed=Feeder(segs), on_tick=viewer)
        print(f"done: {sim.t:.2f} s simulated, fault {sim.mcu.fault()}, missed full steps {sim.missed_steps().tolist()}")
        while viewer.running and not args.close:
            viewer.v.sync()
            time.sleep(0.05)
    except KeyboardInterrupt:
        pass
    finally:
        viewer.close()


if __name__ == "__main__":
    main()
