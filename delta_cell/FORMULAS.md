# Formulas, models and the code that implements them

Every piece of maths in the project: the formula, what it is for, where it lives, and how it is written in the
code. Symbols follow the code. Sections go in the order a cap travels through the system.

Notation: `core/` = `core/include/delta_core/` (C++, header-only, `T` = double on the PC, float on the MCU);
`sim/` = `sim/delta_sim_py/`; `perc/` = `ros2_ws/src/delta_perception_sim/delta_perception_sim/`.
Numbers in brackets are the values from `config/robot.yaml` or the MJCF.

---

## 1. Geometry and kinematics — `core/kinematics.hpp` (mirrors `analysis/kinematics.py`)

**Robot frame:** origin at the base centre in the joint plane, z up, x along the belt flow (Tech Sheet 3, REP 103).

**Parameters:** base radius R [0.110 m], platform radius r [0.030 m], upper arm L1 [0.170 m], rod L2 [0.260 m],
arm azimuths φ_i [0°, 120°, 240°]. θ_i > 0 = arm down. Hard stops θ ∈ [−25°, +80°].

**Arm directions** (`u()`, `t()`):
u_i = (cos φ_i, sin φ_i, 0) (radial), t_i = (−sin φ_i, cos φ_i, 0) (hinge axis).

**Elbow position and derivatives** (`elbow`, `d_elbow`, `dd_elbow`):

    E_i(θ)   = u_i (R + L1 cos θ) − ẑ L1 sin θ
    dE/dθ    = −u_i L1 sin θ − ẑ L1 cos θ
    d²E/dθ²  = −u_i L1 cos θ + ẑ L1 sin θ

**Platform joint:** P_i = x + r u_i (`platform_joint`).

**Closure constraint** (the model of the robot): |P_i − E_i| = L2 for each arm.

**Inverse kinematics** (`ik`), per arm, in the arm's own frame (rotate x by −φ_i):

    px = cos φ x + sin φ y,  py = −sin φ x + cos φ y,  pz = z
    uu = R − r − px
    A = 2 uu L1,  B = 2 pz L1,  C = L2² − L1² − uu² − py² − pz²
    A cos θ + B sin θ = C   →   θ = atan2(B, A) + acos(C / √(A² + B²))      (elbow-out branch)

Unreachable if |C/ρ| > 1 (returns false). θ is wrapped to (−π, π].

**Forward kinematics** (`fk`): intersection of three spheres (trilateration). Centres p_i = E_i(θ_i) − r u_i,
radius L2. With e_x = (p2−p1)/d, i = e_x·(p3−p1), e_y = normalised (p3−p1 − i e_x), j its length, e_z = e_x × e_y:

    x = d/2,  y = (i² + j²)/(2j) − i x / j,  z = ±√(L2² − x² − y²)

The lower solution (smaller world z) is the platform.

**Joint rates from platform motion** (`ik_rates`), exact from differentiating the constraint, with s = P_i − E_i:

    θ̇  = s·ẋ / (s·E′)
    θ̈  = ( s·ẍ + |ẋ − E′θ̇|² − s·E″ θ̇² ) / (s·E′)

**Jacobian** (`jacobian`), ẋ = J θ̇: rows of S are s_iᵀ, b_i = s_i·E′_i; column k solves S·col = b_k e_k.
Condition number κ = cond(J) (`sim/tools/plan_cycle.py`: `np.linalg.cond`), 1.09–1.57 over the workspace.

**Used by:** planner (reachability), MCU (every tick), sizing, camera window (`fk` from encoder angles), M1.

---

## 2. Motion profile — `core/trajectory.hpp` (Tech Sheet 4; mirrors `analysis/trajectory.py`)

**7th-order rest-to-rest polynomial** (`septic`), τ = t/T ∈ [0, 1]:

    s(τ)   = 35τ⁴ − 84τ⁵ + 70τ⁶ − 20τ⁷
    s′(τ)  = 140τ³ − 420τ⁴ + 420τ⁵ − 140τ⁶
    s″(τ)  = 420τ² − 1680τ³ + 2100τ⁴ − 840τ⁵

s, s′, s″ and s‴ are zero at both ends: no step in velocity, acceleration or jerk.

**Integral** (`septic_integral`), used by the tracking blend: S(τ) = ∫₀^τ s = τ⁵ (7 − 14τ + 10τ² − 2.5τ³), S(1) = ½.

**Gate move** (`GateMove::eval`), from p0 to p1 with lift H [25 mm] over duration T:

    horizontal:  p(t) = p0 + (p1 − p0) s(t/T),   v = (p1−p0) s′/T,   a = (p1−p0) s″/T²
    lift (z):    + H s(t/h) for t ≤ h,  + H s((T−t)/h) for t > h,   h = T/2
    tracking:    + v0 (t − T S(τ)) + v1 T S(τ)      →  velocity + v0 + (v1 − v0) s(τ),  accel + (v1 − v0) s′/T

The cup reaches belt speed v1 at the pick with no velocity step. The end point shifts by (v0 + v1) T/2.

**Duration from a_max** (`duration_for_accel`): acceleration scales as 1/T², so with the peak a_unit of a unit-time
move (801 samples):  T = √(a_unit / a_max).

**Plan** (`GateMove::plan`): aim p1 = target − (v0+v1) T/2; iterate T from `duration_for_accel` 4 times (the aim
depends on T); then while the sampled peak (2001 samples) exceeds a_max: T ← T √(peak/a_max) × 1.0001.

**ZV input shaper** (`ZVShaper::design`, Tech Sheet 4.5), mode f [65.6 Hz], damping ζ [0.055]:

    K  = exp(−ζπ / √(1−ζ²))
    A1 = 1/(1+K),  A2 = K/(1+K),  t2 = 1 / (2 f √(1−ζ²))      (half the damped period)
    r_s(t) = A1 r(t) + A2 r(t − t2)                             (`apply`, and `Mcu::shaped`)

Off by default (`shaper=off`); ZVD is not implemented.

**Mode identification** (`sim/tools/identify_mode.py`): a step response is fitted (scipy `curve_fit`, start from
the FFT peak) with a(t) = A e^(−ζωt) cos(ω√(1−ζ²) t + φ) + c, ω = 2πf.

---

## 3. Dynamics and move sizing — `core/dynamics.hpp` (Tech Sheet 6, 7; mirrors `analysis/dynamics.py` `exact()`)

**Mass model** (`MassModel`, filled by `sim/dynamics.py mass_model()` from the MJCF bodies):
- platform m_P (with cup, sensor, balls) + payload [20 g design];
- each rod (two per arm): uniform bar m_bar + point mass m_end at each end, chosen to match the rod's mass m,
  centre and transverse inertia I⊥ about its centre:  m_end = 3 (I⊥ − m L2²/12) / L2²,  m_bar = m − 2 m_end;
- upper arm about its hinge (parallel axis, hinge along body y): I_arm = I_yy,c + m (c_x² + c_z²),
  first moments arm_mx = m c_x, arm_mz = m c_z;
- J_armature (rotor + 20T pulley reflected), gear = ratio × efficiency [6 × 0.95 = 5.7], ratio [6],
  damping c = hinge damping + c_motor ratio², friction [0.03 Nm], g.

**Inverse dynamics by virtual work** (`inverse_dynamics`), from x, ẋ, ẍ (gravity vector g⃗ = (0, 0, −g)):

    F_P = (ẍ − g⃗)(m_P + payload)                                      platform
    per arm i (mb = 2 m_bar, me = 2 m_end, two rods):
      Ë = E′ θ̈ + E″ θ̇²
      F_E = (Ë/3 + ẍ/6 − g⃗/2) mb + (Ë − g⃗) me                          rod forces at the elbow
      F_P += (Ë/6 + ẍ/3 − g⃗/2) mb + (ẍ − g⃗) me                         rod forces at the platform
      τ_E,i = F_E·E′ + I_arm θ̈ − g (arm_mx cos θ + arm_mz sin θ)       arm + gravity of its centre
    τ_i = τ_E,i + Σ_k J_ki F_P,k                                          (Jᵀ maps the platform force)

The 1/3–1/6 terms are the consistent mass matrix of a uniform bar between two moving ends.

**Motor torque** (`motor_torque`):

    τ_m = (τ_load + J_armature θ̈ + c θ̇ + τ_f sgn θ̇) / gear,     ω_m = ratio θ̇

**Pull-out torque of the stepper** (`DriveLimit::pullout`, same as `sim/stepper.py StepperParams.pullout` and
`analysis/stepper_budget.py`). Phase-voltage equation at full bus voltage V [24 V], with E = K_e ω, electrical
speed ω_e = p ω (pole pairs p [50]):

    V² = (I R + K_e ω)² + (I ω_e L)²
    → I = (−R E + √(R²E² − (R² + ω_e²L²)(E² − V²))) / (R² + ω_e²L²),   clipped to [0, I_peak]
    T_po(ω) = K_t I,    K_t = K_e = T_hold / (√2 I_rated) [0.59/(√2·2.0) = 0.2086 Nm/A],
    I_peak = √2 I_rms [√2 × 1.4 = 1.98 A]

**Drive use** (`drive_use`): u = max over 101 samples and 3 arms of |τ_m| / (margin × T_po(ω_m)), margin [0.5].
u ≤ 1 = the move is safe.

**Sizing** (`size_move`): plan at a_max; if u > 1, bisection on a ∈ [5, a_max], 20 iterations, keep the largest
a with u ≤ 1. Approaches with payload 0, transfers with the design payload.

**Validation** (`sim/tools/validate_dynamics.py`): the rigid model's torque vs the MuJoCo sim, 2.4–3.2 % RMS.

---

## 4. MCU loop — `core/mcu.hpp` (Tech Sheet 4.4, 14.1)

**Steps per joint radian** (`sim/virtual_mcu.py mcu_config`): k = steps_per_rev × microsteps × ratio / 2π
[200 × 16 × 6 / 2π = 3056 µsteps/rad, 19 200 per arm revolution].

**Every 1 ms tick** (`Mcu::tick`):

    θ_enc,i  = zero_i + (counts + 0.5) · 2π / 4096        (wrapped to (−π, π])   `encoder_angle`
    e_i      = θ_cmd,i − θ_enc,i ,  θ_cmd = θ0 + n/k      `from_steps`
    |e_i| > following_error_stop [0.6°]  → stop: targets frozen, queue dropped
    p = path(t + period) through the shaper; θ = ik(p)
    n_frac,i = (θ_i − θ0,i) k ,   n_i = round(n_frac,i)   (fractional target kept for the step timers)

**Path** (`path`): the move running at t evaluated at (t − t_start); before the first move or between moves the
platform holds the last end point.

**Push checks** (`push`): queue full; start < now + period (StartInPast); start + 1 µs < previous end
(Overlap, 1 µs of rounding allowed); |p(0) − previous end| > tol or |v(0) − previous end velocity| > tol
(Discontinuous; a gap of more than one tick means the previous move ended at rest); IK along 1 + n samples
(Unreachable); θ outside the hard stops (JointLimit).

**Move end time** (`MoveCommand::t_end_us`): t_end = t_start + round(T × 10⁶).

---

## 5. Step generation and motor — `sim/stepper.py`, `sim/virtual_mcu.py`, `sim/sim.py`

**Step timers** (`StepTimers.tick`), one phase accumulator per axis: over a tick of n_sub [5] physics steps,
rate = (n_frac,next − pos)/n_sub µsteps per physics step; a pulse is issued at each half-step crossing, so the
pulses are evenly spaced at a steady speed (the rounded target would come in bursts and ring the mode).

**MicroPlyer** (`MicroPlyer.__call__`, TMC2209 1/16 → 1/256): each new input step is ramped from the previous
one over the last measured step interval (max 20 ms); output rounded to 1/16 of an input step.

**Stepper torque** (`Steppers.torque`), hybrid stepper, per arm:

    δ = p (n_cmd μ − ratio (θ − θ0))           load angle, electrical rad;  μ = 2π/(200·16) motor rad per µstep
    τ_motor = T_po(ratio ω) sin δ              torque peaks at δ = 90° = one full step of lag
    slip count k = round((δ − 2π slips)/2π);   each slip = 4 full steps lost (one electrical period)

The rotor's inertia and the motor damping are in the MJCF hinge (integrated by MuJoCo); this returns only the
magnetic torque. `ideal` model: spring k_e = 5 K_t I_peak per electrical rad, damping 2ζ√(k_m J_m), ζ = 0.5,
k_m = p k_e, J_m = J_joint / ratio².

**Damping reflected to the joint** (`joint_damping`): c_joint = c_motor × ratio².

**Commanded speed for the ideal model** (`DeltaSim.tick`): ω_cmd = Δn μ / ratio / period.

---

## 6. Drivetrain and physics — `sim/model.py`, `sim/sim.py`, the MJCF

**GT2 belt as a spring per arm** (`belt_stiffness`): k = 2 EA r² / span
[2 × 52 537 N × 0.038197² m² / 0.06563 m = 2335 Nm/rad], a fixed tendon between the rotor hinge and the arm hinge.

**MuJoCo:** timestep 0.2 ms (5 kHz, 5 substeps per 1 ms MCU tick), implicitfast integrator, soft contacts
(solref time constant 2 ms on the caps), loop closure by equality constraints, sleeping bodies for parked caps.

**Platform tilt** (logged): tilt = 2 acos(|q_w|).

**Accelerometer** (`sensors.platform_linear_accel`): a_world = R a_site + g⃗ (the sensor reads proper acceleration).

**Encoders** (`sensors.Encoders.read`, AS5600 12 bit): counts = floor((θ − zero)/LSB + noise) mod 4096,
LSB = 2π/4096, noise σ [`encoder.noise_lsb_rms`].

---

## 7. Conveyor, trigger, caps — `sim/robot.py`, `core/cell_io.hpp`, `sim/caps.py`, `sim/cell.py`

**Belt travel per conveyor microstep** (`conveyor_mm_per_step`, also `perc/frames.py FrameC.s_b`):

    s_b = π d_roller / (ratio · steps · microsteps) = π · 30 mm / (3 · 200 · 16) = 0.0098175 mm/step

Counts are integers everywhere; only this ratio converts them. 40 mm = 4074 steps.

**Step counter** (`CellIo::tick`): steps per tick = v / s_b × period; whole steps added to the 64-bit count, the
fraction kept in a phase accumulator so the mean rate is exact.

**Camera trigger** (`CellIo::tick`): beam break arms; while armed a frame every trigger_steps [4074] of travel,
latching (frame_id, count, t_mcu); disarm after clear_steps [20 372 = 200 mm] without a break.

**Vacuum flags** (`CellIo::tick`): grip confirmed if p ≥ 30 kPa within 30 ms of the valve opening, else grip
failed; dropped if p < 20 kPa after a confirmed grip with the valve open; released if p ≤ 5 kPa after closing.

**Cap spawning** (`Spawner.pitch`): row pitch (belt travel between rows) = n_row × v × 60 / rate,
at least max(row_pitch, d_max + min_gap), jittered by up to ±25 %.

**Cap colour shade** (`shade`): HSV jitter, hue ± 0.03 × 10 × jitter, saturation and value × (1 ± jitter).

**Cap inertia** (`CapPool.place`, solid cylinder): I_xx = I_yy = m(3r² + h²)/12, I_zz = m r²/2.

**Cap collision** (`cell_model.cap_prism`): 16-sided prism, vertices (r cos a_k, r sin a_k, ±h/2), a_k = 2πk/16,
rescaled per cap (`CapPool._scale_mesh`).

**Riding caps** (`CellSim._carry`): a cap on the belt is placed kinematically at x = b + s(t) every physics step
(b = its belt-fixed position, s = belt travel), velocity = belt speed; it becomes physical when the cup comes
near, at the drive roller, or on a slip fault.

**Launch guard** (`CellSim._guard`): |v| > 3 m/s or |ω| > 200 rad/s → parked, counted as a sim artefact.

**Cap slip fault** (`CellSim._slip`): moved by r ∈ [0.5, 1] × cap_slip in a random direction.

---

## 8. Suction — `sim/suction.py` (Tech Sheet 11)

**First-order vacuum** (`Suction.step`, every physics step dt): p ← p + (p_target − p)(1 − e^(−dt/τ)).
Targets: sealed → reservoir [50 kPa], open but no seal → leak level, valve closed → 0.

**Time constants from the specified timings:**

    τ_on  = t_delay / ln(p_res / (p_res − p_grip))    so p crosses p_grip [30 kPa] after vacuum_delay_ms [30]
    τ_off = t_release / ln(p_res / p_release)         so p falls below p_release [5 kPa] after release_ms

**Seal test** (`_find_seal`): |cup − cap|_xy ≤ capture tolerance [4.5 mm] and −bellows_stroke ≤ z_tip − z_top ≤ seal_gap.

**Grip:** when sealed and p ≥ p_grip, a weld fixes the cap where it is (`_weld`: relative pose q1⁻¹ (p2 − p1),
q1⁻¹ q2); it is released when p < p_release.

**Sensor:** reading = p + N(0, σ) [`sensor_noise_kpa`].

---

## 9. Camera — `sim/cell_model.py`, `sim/camera.py`

**Field of view** (`camera_fovy`): along = view_across × h/w; fovy = 2 atan(along / 2 / (z_cam − z_belt)).

**Pinhole intrinsics** (`Camera.__init__`): f = (h/2) / tan(fovy/2) px, K = [[f, 0, w/2], [0, f, h/2], [0, 0, 1]].

**Projection** (`Camera.project`): p_c = (p − c) R; u = w/2 + f x_c / (−z_c), v = h/2 − f y_c / (−z_c).

**Frame:** LED diffuse × (1 + U(−jitter, jitter)); + N(0, 2 DN) pixel noise; mono = 0.299 R + 0.587 G + 0.114 B.

**Ground-truth label** (`Camera.labels`): fully visible if the projected top-face circle is inside the image.

---

## 10. Perception — `perc/frames.py`, `perc/classic.py`, `perc/truth.py`, `perc/merge.py` (AI sheet 1–3)

**Frame C** (`FrameC`): x_c = (x − X0) × 1000, y_c = (y − Y0) × 1000 mm (`from_robot`); back to the robot frame at
conveyor count n (`to_robot`): x = x_c/1000 + X0 + s_b/1000 (n − n_ref), y = y_c/1000 + Y0.

**Calibration homography** (`Calibration`): a 10 mm dot grid on the cap-top plane is projected with K and the pose,
and `cv2.findHomography` fits H: pixel → frame C (residual < 10⁻³ mm). `to_c` = `cv2.perspectiveTransform`.
Belt-plane version (plane_mm = 0) for the belt ROI. `undistort_points` = `cv2.undistortPoints` (no distortion in the sim).

**Truth mode** (`TruthPerception.process`): position + N(0, pos_noise_mm) per axis, colour flipped with probability
misclass_rate, log-likelihood log(0.97) for the class, log(0.015) for the others.

**Classic segmentation** (`ClassicPerception.detect`), at half resolution in Lab (OpenCV 8-bit scale):

    light level  g = median(L on sparse belt pixels) / ref_L                 (`_gain`)
    colour mask  Σ_ch (Lab − belt_Lab·[g,1,1])² > 25²
    dark mask    L < bg_L(u,v) · g − 7                                       (bg_L = per-pixel belt map)
    mask = (colour ∪ dark), open + close (5×5 ellipse), ∩ belt ROI;  contours → blobs

**Top face** (`_top_face`): Hough circles on the blurred lightness inside the blob, else the blob's enclosing circle.

**Diameter:** 2 × |to_c(u+r, v) − to_c(u, v)|. Scale at the centre (`_mm_per_px`): |to_c(+100 px)| / 100.

**Fully visible:** the top-face circle is inside the image by 2 px, by 10 px where the blob touches the border.

**Touching:** blob area > 1.7 π r², or enclosing radius > 1.3 × r_hi, with r_hi = 1.25 × 20 mm in pixels
(the largest cap radius plus 25 %).

**Colour feature** (`_feature`, `_flat`): mean Lab over the inner 70 % of the top face; L corrected by the flat
field: L × ref_L / (bg_L(u, v) · g).

**Colour classes** (`fit`, `_colour`): one Gaussian per class from the labelled frames, covariance regularised
Σ = cov + 4 I. Per detection:

    d²_k = (f − μ_k)ᵀ Σ_k⁻¹ (f − μ_k)                (Mahalanobis)
    ℓ_k  = −½ d²_k − ½ log|Σ_k|                      (Gaussian log-likelihood)
    unknown if min_k d²_k > 30

**Tracking** (`Merger.frame`), in belt-fixed coordinates: b = x_c − s_b n. Same cap if |Δb| < gate and
|Δy_c| < gate (gate 5 mm; 10 mm for classic).

**Decision time:** when the cap will not be fully visible in the next frame:
b + s_b n + trigger_mm + r + 3 mm > view_x_max.

**Colour fusion** (`_class`): log-likelihoods summed over the fully visible frames, then
p_k = e^(ℓ_k − max ℓ) / Σ e^(ℓ_j − max ℓ) (softmax); class = argmax, confidence = max p.

**Decision** (`_decide`): x_c = mean(b) + s_b n_ref, y_c = mean(y), n_ref = the last full frame's count.
Bin 3 if confidence < conf_threshold [0.8], unknown, diameter outside 26–40 mm, touching, or fewer than 2 full frames.

**Release time** (`task.py`, `perc/node.py`): t_rel = end of the trigger tick + latency_ms (truth) or + measured
CPU time (classic). Latency = t_decision − t_trigger, on the sim clock.

---

## 11. Planner — `core/planner.hpp` (Tech Sheet 4.2, AI sheet 2.3)

**Cap position at MCU time t** (`where`), from the latest count n0 at t0 and the measured rate:

    n(t) = n0 + rate (t − t0)
    x = x_c/1000 + X0 + s_b/1000 (n(t) − n_ref),   y = y_c/1000 + Y0,   z = pick_z

**Belt rate** (`track_rate`): rate = Δcount / Δt over windows of at least 0.2 s (starts from the configured
belt speed: rate₀ = v × 1000 / s_b).

**Belt speed:** v_belt = rate × s_b / 1000; cup speed at the pick v_track = (v_belt, 0, 0) if tracking.

**Pick order** (`plan_next`): sort by x at t_min = max(robot free, now + lead_us [3 ms]), most downstream first.

**Intercept** (`intercept`): up to 3 passes; in each, iterate 4 times: target = where(t_start + T), plan the gate
move to it, T = its duration. Too late if target.x > window_x1 − v_belt × dwell (the dwell must end in the window).
If target.x < window_x0: start later by (window_x0 − target.x)/v_belt; a robot still moving goes to the park point first.

**Pick:** dwell move of `dwell` [40 ms] following the cap at v_track, valve on at contact; grip confirmed → transfer
(sized with payload) to the bin, place dwell, valve off. No grip by the end of the dwell → one retry while the cap
stays in the window, else GripFailed. Cycle time = t_contact − previous t_contact.

---

## 12. Scoring and reports — `sim/scoring.py`, `sim/tools/`

**Decision matching:** the ground-truth cap nearest to the decision at its reference frame, within 10 mm.
Position error = that distance.

**Rates:** sorted = in its colour's bin (off-colour caps in bin 3); rates over the caps that finished (in a bin or
the tote); picks/min = placed picks / (t_end − first pick) × 60.

**Latency percentiles:** `np.percentile` of the decision latencies (p50, p99).

**Settling** (`report_m2.py settle_time`): the time after a move's end until the cup's oscillation about its final
position stays within a band (0.2 mm per Tech Sheet 10; 0.1 mm reported too).

**ROS vs no-ROS** (`report_m4.py compare`): |a − b| / caps for counts, |a − b| / b for picks/min; ≤ 1 % to pass.

**CPU per node** (`report_m4.py`): (user + system CPU seconds, from /proc via psutil) / wall seconds; peak over
any 5 s window.
