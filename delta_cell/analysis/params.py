"""All design inputs in one place. Every number is either a datasheet value (with source)
or a design assumption (marked ASSUMPTION) that must be measured on the real parts."""
import numpy as np

G = 9.81
GVEC = np.array([0.0, 0.0, -G])
PHI = np.deg2rad([0.0, 120.0, 240.0])          # arm azimuths

# ---------------- task / performance targets ----------------
TASK_RADIUS = 0.12      # m, task cylinder radius (240 mm dia: 100 mm belt + side bins)
TASK_STROKE = 0.06      # m, vertical stroke of the task cylinder
CYCLE_D = 0.15          # m, horizontal transfer of the benchmark move (scaled Adept cycle)
CYCLE_H = 0.025         # m, lift height of the benchmark move
A_TARGET = 50.0         # m/s^2 core target, 100 stretch
A_STRETCH = 100.0
DWELL = 0.040           # s per pick and per place (vacuum build-up/release) ASSUMPTION, measure

# ---------------- geometry limits ----------------
R_PLATFORM = 0.030      # m, platform joint radius (suction fitting + 3 ball-joint pairs) ASSUMPTION
THETA_MIN, THETA_MAX = np.deg2rad(-40.0), np.deg2rad(85.0)   # joint travel (mechanical stops)
BALL_CONE = np.deg2rad(30.0)  # max rod deviation from perpendicular to the ball stud axis (rod ends)

# ---------------- mass budget (ASSUMPTIONS, weigh real parts) ----------------
RHO_CF = 1550.0                                  # kg/m^3 carbon tube
def tube_lambda(od, idd): return RHO_CF*np.pi*((od/2)**2-(idd/2)**2)
LAMBDA_LOWER = 2*tube_lambda(0.006, 0.004)       # kg/m, pair of 6x4 mm tubes per arm
LAMBDA_UPPER = tube_lambda(0.012, 0.010)         # kg/m, one 12x10 tube per upper arm
M_BALL = 0.003                                   # kg per ball joint (rod end + stud)
M_SPRINGS = 0.002                                # kg per arm (two preload springs)
M_PLATFORM = 0.035                               # kg platform body
M_TOOL = 0.015                                   # kg suction cup + fitting + tube share
M_PAYLOAD = 0.020                                # kg target payload (stretch 0.050)
M_ELBOW_BLOCK = 0.010                            # kg elbow block carrying 2 studs
I_HUB = 2.9e-6                                   # kg m^2 arm clamp hub (20 g, r_g 12 mm)

# ---------------- transmission ----------------
HTD_PITCH = 0.003            # m, HTD 3M
Z_SMALL = 15                 # motor pulley teeth (>= 14 recommended for 3M)
RHO_PULLEY_EFF = 700.0       # kg/m^3, ribbed printed PETG-CF pulley, effective density ASSUMPTION
PULLEY_T = 0.012             # m pulley face width incl. flanges
BELT_W = 0.009               # m belt width
ETA_BELT = 0.95              # belt efficiency
BELT_SPAN = 0.070            # m free span length (center distance class) ASSUMPTION from layout
# Gates PowerGrip HTD 3M, per 1 inch width: rec. working tension 285 N, tensile modulus 30,000 lb/in/in
# (fab.cba.mit.edu belt tensile properties table) -> scale with width
BELT_TWORK = 285.0*BELT_W/0.0254                 # N
BELT_EA = 30000*4.44822*BELT_W/0.0254            # N per unit strain

# ---------------- motor / drive (datasheets) ----------------
# ODrive D5312s 330KV (docs.odriverobotics.com/v/latest/hardware/odrive-motors.html)
KV = 330.0                 # rpm/V
KT = 0.025                 # Nm/A (phase amplitude)
GRAD = 730.83              # rpm/Nm speed/torque gradient
R_PHASE = 0.037            # ohm
I_MOTOR_CONT = 30.0        # A free air
I_MOTOR_PEAK = 60.0        # A, 3 s
J_ROTOR = 7.0e-5           # kg m^2  ASSUMPTION (not published): 110 g rotor ring at r=28 mm; measure
# ODrive S1 (docs.odriverobotics.com/v/latest/hardware/s1-datasheet.html)
M_MOD = 0.78               # max modulation depth
I_S1_FREE = 20.0           # A operating current, free air
I_S1_SPREADER = 40.0       # A with heat spreader plate (peak 40-80 A depending on bus voltage)
I_DESIGN_PEAK = 40.0       # A we design against (no reliance on the 80 A region)
I_DESIGN_RMS = 20.0        # A RMS we design against (free-air drive rating)
TAU_FRICTION_JOINT = 0.03  # Nm Coulomb at joint (bearings + belt) ASSUMPTION, identified later

# ---------------- structure ----------------
E_CF = 70e9                # Pa, conservative roll-wrapped carbon tube modulus
