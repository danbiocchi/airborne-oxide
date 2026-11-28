# ADR-0002: State estimator, first version

**Status:** Accepted (M1b); item 12 added after benchmark gate 1 and item 5 amended (2026-11-19); amendment of 2026-11-28 (a heading guard, stage 1) proposed, measured in simulation only · **Date:** 2026-11-09 · **Design reference:** DESIGN §4.3, §4.7, §5.2, §5.4

## Context

M1b replaces the simulator's ground-truth state with an estimate made from noisy sensors. DESIGN §4.7 fixes the architecture: an error-state EKF in the style of PX4's EKF2, IMU deltas integrated at the rate loop, prediction and fusion at a fixed 100–250 Hz on a delayed time horizon, an output predictor that brings the state to the current tick, and gated innovations. It also says the equations are derived symbolically and emitted as generated Rust in f32 or f64. This ADR records how the first version meets that, and where it deliberately falls short for now.

## Decision

1. **States.** Sixteen nominal states: attitude quaternion (body→world), NED velocity and position, gyro bias and accelerometer bias in the body frame. Fifteen error states, with the attitude error a **world-frame** rotation vector, `q_true = Exp(δθ) ⊗ q` (Solà 2017, "global angular error"). Earth magnetic field, magnetometer bias and wind states are left out until the sensors that need them (S2).

2. **Equations are written by hand, not generated.** The transition matrix and the measurement Jacobians are written out in `estimator/ekf.rs` and checked against central-difference derivatives of the nominal model in f64, to 1e-6 per entry. The filter is generic over `f32`/`f64` (`Ekf<T: Real>`); the core instantiates `f32`. Code generation from one symbolic source (DESIGN §4.7) is deferred until the state grows enough for hand derivation to become a risk. The derivative tests stay as the check on whatever replaces the hand-written code.

3. **Timing.** The estimator task runs every base tick. It integrates IMU samples into deltas and propagates the output predictor. The filter step runs every `Profile::filter_period_ticks`: 250 Hz on both profiles (every 4 ticks on the F405, every 16 on the H743). The filter runs `delay_horizon_us` (200 ms) behind real time, so every measurement is fused at the time it was taken. Measurements that arrive later than that are dropped and counted.

4. **Output predictor.** A current-time state integrated with every IMU sample, pulled towards the EKF by comparing both at the same delayed time: attitude by a world-frame correction rate, velocity and position by a proportional correction applied to the stored history, all with time constant `output_tau_s` (0.25 s). EKF resets (GPS first fix, GPS timeout) shift the predictor and its history by the same amount.

5. **Measurements.**
   - **GPS:** north/east position and NED velocity, gated as groups. The first fix resets position and velocity. If GPS is rejected continuously for `gps_timeout_us` (5 s), or returns after aiding has timed out, position and velocity reset to it. Position rejections are timed on their own as well: a position jump with a consistent velocity would otherwise keep the whole-fix timer cleared for ever. M1b's GPS sample is already in the local NED frame; latitude/longitude conversion arrives with the GPS driver.
   - **Barometer:** the height reference. Height is measured from the barometer reading at alignment. GPS height is not fused yet.
   - **Magnetometer:** fused as the horizontal direction of the measured field, rotated into the world frame with the estimated attitude and compared with the configured declination (after a heading correction, the declination plus the run-time shift of the amendment of 28 November). Field strength and dip are not needed. The Jacobian is the exact first-order one, `ν = δθz − m_z(m_x·δθx + m_y·δθy)/(m_x² + m_y²)`: a tilt error leaks into the heading in proportion to the field's dip (×1.7 at 60° inclination). The usual "innovation is a yaw error" simplification drops those tilt terms. In testing that made the filter overconfident in yaw (0.4° claimed, 2.5° actual) and let the error feed back into tilt and accelerometer bias whenever a gust accelerated the vehicle. **The Jacobian is evaluated at the field the filter predicts, not at the measured one** (amended 2026-11-19): the measured world-frame field turned about Down until its horizontal part points along the declination D, with the measured dip kept, so the tilt entries are `−cos D · m_z/h` and `−sin D · m_z/h` with `h` the measured horizontal magnitude. The first version built them from the measured field itself. Its component across the field is mostly noise, so the entry about the horizontal axis across the field was about `tan I` times the innovation, and every update carried a correction of non-zero mean, `tan I · P · ν²/S`, about that axis. In hover that axis cannot be told from the accelerometer bias, so nothing pulled it back: in 300 s gust flights every run's pitch error drifted the same way (−0.034 rad at 299 s, the x accelerometer bias +0.33 m/s², the tilt's NEES 3.7 times its expected value), more so the smaller `EKF_YAW_NOISE`. Found by the consistency check of item 12, and its cause found twice, by experiment and by derivation (the bias per update, +3.46e-6 rad, agrees between a Monte Carlo of the code and the formula). With the Jacobian at the prediction the mean correction is zero, and in the same flights the pitch error stays within 0.001 rad of zero (+0.0003 at 299 s), the accelerometer bias within 0.005 m/s², and the tilt's NEES is 0.50 of 2, underconfident like the other states (item 12). Where the innovation is zero the two Jacobians are equal, so the dip coupling above is unchanged. The gust error does not change (gust-hold runs 500 to 999, paired difference −0.00002 ± 0.00008 m on the F405); no class or verdict of the other scenario files changed. Dropping the tilt terms instead would also remove the drift, but makes the filter overconfident in yaw again (NEES 1.79 of 1). These figures were measured on the simulator's IMU as it was before [ADR-0008](0008-imu-filter-and-decimation.md). On the IMU model of that record, in force since 21 November, the same flights give the same: the pitch error at 299 s goes from −0.0339 rad to +0.0003 rad, the x accelerometer bias from +0.331 m/s² to −0.003 m/s², and the tilt's NEES from 7.2 to 0.50 of 2 (F405, runs 500 to 599; the H743 alike on 20 runs). The gust error does not move there either: paired difference −0.00003 ± 0.00008 m on each profile over runs 500 to 999, and no class or verdict changed in 1,680 flights of the other scenario files. Hard/soft-iron calibration and field states arrive with S2's magnetometer errors.
   - **Gates** in standard deviations: GPS 5, baro 5, heading 3 (PX4 defaults).

6. **Alignment.** The vehicle must be still for `align_time_us` (1 s). Tilt comes from the mean specific force, heading from the mean magnetometer field, and the initial gyro bias from the mean rate over the still window. Without that last step the turn-on bias drifts the heading by several degrees before the filter learns it.
   - **Heading is required.** If no usable magnetometer reading reached the still window, the filter starts without a heading, reports itself not aligned, and publishes no estimate. The first usable reading then sets the heading directly. Starting at heading 0 with an ordinary variance would instead make the gate reject every later reading.
   - **GPS fixes from before the still window are discarded**, so a vehicle that was carried and then set down does not start from a position and velocity measured while it was moving.

7. **Numerical hygiene.** Covariance is symmetrised and its diagonal clamped after every prediction and fusion. A non-finite diagonal resets the covariance and is counted. Bias states are clamped to PX4's limits (gyro 0.15 rad/s, accel 0.4 m/s²). The covariance-reset Jacobian after injection is neglected, as in PX4.

8. **Rate loop.** The rate controller uses the gyro through a second-order Butterworth low-pass (`Gains::gyro_cutoff_hz`, 80 Hz) minus the EKF's gyro bias.

9. **Accelerometer-bias prior.** `init_accel_bias_sigma` is 0.1 m/s², not PX4's 0.2. In hover a horizontal accelerometer bias cannot be told from a tilt error, so the filter's tilt uncertainty settles at about prior/g, and the estimate is free to wander that far. The simulated IMU's switch-on bias is 0.05 m/s² (a calibrated sensor); the prior allows twice that. Over 200 gust-hold seeds the worst attitude error in flight fell from 2.9° to 2.1°. What remains is a 3σ accelerometer bias seen through the magnetic dip. Yawing the vehicle or a better accelerometer calibration reduces it further.

10. **The estimate seen by controllers** exists once the filter is aligned (tilt and heading) and GPS has been fused once. Dead reckoning continues after a GPS timeout in flight; arming needs GPS to be aiding. Position-invalid handling and attitude-only flight belong to the M1c failsafes.

11. **IMU stall.** If no IMU sample arrives for 100 ms (ADR-0001's state-staleness limit), the estimator drops its solution and has to align again, which needs the vehicle still. The estimate is reported missing from that moment. Recovering an estimate in the air after an IMU gap belongs to the M1c failsafes.

12. **Process noise per second, not per step** (added 2026-11-19, after gate 1). The four process-noise parameters (`EKF_ACC_NOISE`, `EKF_GYR_NOISE`, `EKF_GYR_BNOISE`, `EKF_ACC_BNOISE`) carry PX4 EKF2's default values. PX4 adds them per prediction step as `(σ·dt)²` at its default step of 10 ms (`EKF2_PREDICT_US` 10000; read from PX4's `covariance.cpp`, its symbolic derivation and `module.yaml`). This filter used the same per-step form at its own 4 ms step, so it added 0.4 of PX4's variance per second, and its behaviour changed with the filter rate: on gust-hold runs 500 to 999 the F405 core's 95th percentile of position error was 0.230 m at 250 Hz and 0.200 m at 100 Hz, with the same parameters. The filter now adds `σ² · dt · 0.01 s` per step: PX4's value at 10 ms, and the same variance per second at any filter rate. The parameters keep PX4's values and meaning. Nothing was chosen by its effect on a flight.
   - **Grounds.** The parameters were taken from PX4 to mean what they mean there, and DESIGN §4.7 allows filter rates from 100 to 250 Hz: a filter whose tuning silently changes with its rate is a fault. The fix was found by the diagnosis that followed gate 1, on gust-hold runs 500 to 999, never on the gate's runs 0 to 499 (ADR-0007, "The first run").
   - **Measured effect.** Gust-hold runs 500 to 999, median and 95th percentile of the position error: F405 0.1707 m and 0.2302 m before, 0.1574 m and 0.2009 m after; H743 0.1562 and 0.2129 before, 0.1478 and 0.1902 after. In 1,680 flights of the other 42 scenario files (runs 500 to 519, both profiles) no class or verdict changed, and all 1,222 flights of the scenario sweep pass. 124 of the 129 pinned trace hashes moved and were re-pinned with this change (the five that did not are the three `hover-step` flights, which fly the external estimator, and two `rc-loss-on-ground` flights whose motors stay at idle).
   - **What it does not do.** An independent check of the filter's consistency (the normalised estimation error squared, NEES, over runs 500 to 599 on both profiles; a consistent filter's NEES equals the number of axes) found the filter **underconfident** in velocity, tilt and position before and after the change, because the measurement noise it assumes is larger than the simulator's: GPS position 4 times the true variance, GPS velocity 9 times, barometer 25 times, heading about 50 times. Those values are PX4's defaults and a receiver's reported accuracy, chosen for real sensors, and they stay. With the change the filter's velocity error is still well inside what it believes (NEES 0.54 of the expected 3, against 1.05 before). Its gyro bias, which was overconfident in long flights (NEES 1.7 times its expected value after 100 s), now sits below it (0.67 times), and its modelled gyro-bias walk equals the simulated one (1e-4 rad/s/√s, against 6.3e-5 before). The smaller position error comes from the ratio of process to measurement noise moving nearer the simulator's true ratio, so the filter corrects its slow errors from GPS faster. It does not come from the filter's own uncertainty becoming more accurate. The change is therefore justified by its two grounds above, not by consistency.

## Consequences

- Prediction is a dense 15×15 `F·P·Fᵀ` at 250 Hz, about 1.7 M multiply-adds a second. That is fine for the H743 and should be measured on the F405 at bring-up. Exploiting the sparsity of F is the first optimisation if it is needed.
- The simulator's sensor models (S1: noise, bias drift, vibration, GPS latency and dropouts) exercise every path above. The M1b acceptance test flies the filter in gusts across 200 seeds on both profiles.
- PX4's EKF2 remains the benchmark reference once the PX4 SITL bridge exists (DESIGN §8).

## Deferred

- Code generation of the filter equations (DESIGN §4.7).
- GPS height fusion, antenna offset, latitude/longitude.
- 3-axis magnetometer fusion with field and bias states.
- Wind and drag-specific-force states (rotor-drag fusion as in PX4's `EKF2_MCOEF`).
- Selecting f64 on the H743 profile.
- A heading reset after sustained magnetometer rejection. It needs an independent check of heading (GPS velocity during acceleration) to be safe near magnetic disturbances. **Changed by the amendment of 28 November:** that independent check now exists and corrects the heading from the vehicle's motion. A reset started by the rejection itself is still not built: after `EKF_MAG_TMO` of refusal the filter resets its yaw to the magnetometer, as before. What the magnetometer may do after a correction is stage 2, item 1.
- A guard for a heading estimate that disagrees with the vehicle's own motion, in any mode. **Stage 1 is built, in simulation only:** see the amendment of 28 November below, with its known limits and its own deferred list. It is not for flight on a real vehicle yet.
- Keeping the covariance consistent when a bias state hits its clamp. Today the clamp is invisible to the covariance, as in PX4.

- **The barometer's slow drift is not modelled**, so after a few minutes the vertical position and the vertical accelerometer bias are overconfident (NEES 4.6 and 2.3 times its expected value over 100 to 300 s after the change, 5.6 and 3.3 before). A barometer-bias state or extra height noise.
- **The measurement noise the filter assumes against the simulator's.** The simulated GPS reports an accuracy of twice its true noise (0.6 m for 0.3 m, 0.2 m/s for 0.1 m/s). Whether real receivers do the same, and so whether the simulator or the parameters should move, is a question for the hardware (S2), not for a gate.

## Amendment: a guard for a heading that disagrees with the vehicle's own motion (stage 1)

**Date:** 2026-11-28 · **Status:** proposed; whether it is merged is the owner's decision · **Changes:** `crates/oxide-core/src/estimator/heading_check.rs` (new); in `estimator/mod.rs` `fuse_gps`, `correct_heading`, `fuse_mag`, `validity` and `set_armed`; five parameters `EKF_HDG_*`; three events; the fields of `oxide_estimator`; four simulator faults and `[sim] gps_latency_us` ([ADR-0004](0004-parameters-and-scenario-files.md)); the scenario file `wrong-heading-position`; [ADR-0003](0003-failsafes.md) §1, §3, §7 and its amendment of the same date.

**Stage 1 is a step, measured in simulation only. It is not for flight on a real vehicle until at least known limits 4 and 7 below are dealt with (Deferred items 1 and 2), the board's GPS time stamp is checked (known limit 6) and the board's GPS gives fixes at a rate the check judges (known limit 10).**

In short:

- It corrects a wrong heading that no rule saw before: 745 of the 748 wrong-declination flights at 0.8 rad and more (3 at 0.8 to 0.85 rad are missed). It did not act in any of 2,400 healthy flights.
- Four of the conditions fixed before the measurements **failed** on the fresh set ((a), (b), (c), (c2)), and two of them also on the fixed set ((b), (c2)). The first form fails them too.
- It is not silent on every healthy vehicle: under GPS velocity noise the receiver does not report it made 4 false corrections of a right heading in 2,112 noisy starts (0.189 %), up to 78.2 m out (known limit 5). With the noise reported by the receiver it made 4 as well, and a fifth condition, the one fixed for that case (zero), **failed**.
- A sixth, no containment, **failed** on the file that was to join the standard set: in the plain fault itself one run in 200 ends in a forced landing.
- The condition fixed for a magnetic disturbance of 0.5 rad **failed** in 104 of 360 flights, in both forms. The condition fixed for 1.0 and 1.5 rad held in the 720 flights it was fixed for, and **fails** when the disturbance comes during the take-off climb: 15 of 80 flights for the first form, 4 of 80 as proposed.
- Only one GPS rate was flown, 5 fixes a second. At 10 a second the check may never speak, and faster than that it never does (known limit 10).
- What the magnetometer reads at the moment of a correction is learned for the rest of the flight; one flight went 2,035 m and was still armed.
- A containment is not a safe ending: the landing that follows flies without GPS and can fly away.

Each is below with its figures, in the grounds and in the known limits.

### The fault

A heading estimate that is wrong by a large angle makes the position loop push the wrong way. Nothing in the core detected it, in any mode ([ADR-0003](0003-failsafes.md), amendment of 28 November). With `EKF_MAG_DECL` at plus or minus π against a simulated site of declination 0, `rc-loss-position` flew 1377 to 1418 m out. With the check of this amendment unable to speak, the 905 flights of the disturbance sets below go up to 1,879.4 m from where they should be, and 400 of them are bad by the definition under The grounds (287 of the 400 are bad only because they went more than 15 m from where they should be at some time, and 67 of those end disarmed within 2 m of home).

That arm is what every comparison below calls **no guard**. It is the first form's binary (70b00b5, the yaw step alone as the shift) with the check made as unwilling as its parameters allow (`EKF_HDG_THR` 1 rad, `EKF_HDG_K` 5, `EKF_HDG_T` 5 s). It is not the code before the guard, which cannot fly the disturbance files. **It still made a correction in 572 of the 2,730 flights flown in that arm**: steps of 1.6 to 3.1 rad, the first at 9.0 s or later; 51 of them in the 905 flights of the five disturbance sets; one flight contained. So a count of flights worse than no guard is against a guard that acts late, not against none.

A real vehicle gets a wrong heading from a wrong declination, a compass mounted turned, or a magnetic disturbance near it.

### The decision

**1. The check** (`heading_check.rs`).

- At every GPS fix while the vehicle is airborne (armed and not landed, as the supervisor says), the GPS velocity change since the last fix is compared with the velocity change the filter integrated from the IMU over the same interval, turned into the world frame by the filter's own attitude. If the heading is wrong by `eps`, the second is the first turned by `eps` about Down.
- One angle is fitted in closed form over a fading window (`EKF_HDG_TAU`), with its one-sigma `sigma`. It reads any angle, ±π included.
- An interval is used only if it lasts 0.1 to 0.3 s, the receiver's speed accuracy is at most 0.5 m/s, and the two velocity changes have about the same size. A rotation does not change the size; a GPS jump does, and restarts the fit. A gap of more than 1 s restarts it too.
- The gates: enough acceleration (`Sa` at least 0.3 m²/s²), a scale `kappa` from 0.5 to 2, a residual `rho` of at most 0.85 m/s.
- The rule: with the gates open, `(|eps| - EKF_HDG_THR) / sigma` at least `EKF_HDG_K`, held for `EKF_HDG_T`.

| Parameter | Default | Range | Reason |
|---|---|---|---|
| `EKF_HDG_NMAX` | 2 | 0 to 5 | One correction for the fault, one for what is left; a third means the error is not constant. 0 contains on the first verdict. |
| `EKF_HDG_THR` | 0.3 rad | 0.1 to 1.0 | About half the smallest error at which the position loop turns unstable (0.65 rad in Position mode). PX4 uses 0.44 rad. |
| `EKF_HDG_K` | 2 | 1 to 5 | The lower bound at 2 sigma, 97.7 % one sided. |
| `EKF_HDG_T` | 1.0 s | 0.4 to 5 s | PX4's yaw-estimator reset delay is 1 s. |
| `EKF_HDG_TAU` | 3.0 s | 1 to 10 s | A few seconds of manoeuvre; PX4's yaw estimator converges after about 3 s of acceleration. |

All five change only while disarmed. A receiver that reports no speed accuracy is judged on the filter's noise floor, so the guard stays on; the board bring-up must confirm that the receiver reports it.

**2. The correction** (`Estimator::correct_heading`), while fewer than `EKF_HDG_NMAX` corrections have been made in the flight, in this order:

1. the yaw is reset by `-eps` with sigma `max(sigma, 0.1)`, and the output predictor is turned by the same angle;
2. position and velocity snap to this fix (an estimator reset, so guidance re-bases its held point and yaw set-point);
3. the tilt variances go back to their initial value;
4. the magnetometer is re-referenced to the corrected heading: the declination is shifted by the yaw step minus the heading innovation of the newest magnetometer reading, accepted or refused, so that this reading agrees with the corrected heading. If that reading is older than 0.5 s (five periods of a 10 Hz magnetometer), the shift is the yaw step alone. The shift is held in the estimator, so a new filter keeps it; `EKF_MAG_DECL` itself is never written;
5. the fit restarts, the correction is counted and the event `HeadingCorrected` is queued.

Why step 4 subtracts the innovation (ruling R7, fixed before it was built): the first form shifted the declination by the yaw step alone. Where a magnetic disturbance had dragged the heading and had already ended when the check spoke, the correction was right and the shift was wrong by the whole angle, so the magnetometer pulled the heading out again. In one such flight (`rc-loss-position`, 0.6 rad for 15 s, F405 run 521), farthest from home: the first form 182 m, and still leaving at 80 s; no guard 52.9 m; as proposed 15.66 m, where the flight's own leg is 15.6 m, and it lands at home. (As proposed it is at most 4.2 m from the path of the same flight without the fault.) R7's three conditions were fixed before the build, and the wording of the third was changed once, after a sample of 109 flights and before the full run (see Not chosen). All three hold.

**3. Containment.** A verdict with the budget used up sets a latch until disarm. The heading is then invalid, so velocity and position are too: `ESTIMATOR_UNHEALTHY`, action `LandNow` ([ADR-0003](0003-failsafes.md) §3), and GPS fusion stops. The pilot can take over only into `Stabilized` or `Altitude` (ADR-0003 §5). The check goes on judging, for the log.

**4. Disarm** (`set_armed`) clears the count, the latch, the shift and the kept reading, the queued heading events and the watch for a repeated snap. If the count, the latch or the shift was set, the filter is dropped and aligns again from the magnetometer and the parameter, and the vehicle cannot be armed until it has. A kept reading alone does not drop the filter.

**5. Events** (codes fixed in `codes.rs`): `HeadingCorrected` (16; the yaw step in mrad and the count so far), `HeadingContained` (17), `GpsSnapRepeated` (18: the filter snapped to GPS after continuous rejection and rejected it again within 3 s, in the air; log only, nothing acts on it). `oxide_estimator` carries the fit after each judged fix and the guard's state.

**6. In the standard set.** `scenarios/wrong-heading-position.toml` is `rc-loss-position` with `EKF_MAG_DECL = 1.57`. All 20 flights of its 10 runs on both profiles are corrected exactly once (6.80 to 8.40 s), none is contained, all land within 0.32 m of home; the farthest from home is 21.03 m and the largest tilt 40.3°. Its limits are measured ones with stated margins. The scenario language cannot say that a correction happened, so the test `a_wrong_compass_in_the_standard_scenario_is_corrected_once` does. The ArduCopter gate leaves the file out (`NOT_FOR_THE_GATE`), because ArduCopter has no such parameter. The second planned file, `wrong-heading-offboard`, is **not** in the set (see the grounds, condition (d)). The four `EKF_MAG_DECL` entries of the bounds sweep's list of known failures no longer fail with the guard acting and have left the list.

### The grounds

All measurements are simulator flights on runs 500 and up; `gust-hold`'s runs 0 to 499 were never used to choose or judge anything. "First form" is the guard with the shift equal to the yaw step; "no guard" is the check made unable to speak by its parameters, as said under The fault (it still corrects late, in 572 of its 2,730 flights). "Where it should be" is the set-point in `gust-hold`, and elsewhere the same run without the fault. A flight is **bad** if it ends armed with a true heading error of 0.5 rad or more, makes more than two corrections, is contained, or goes more than 15 m from where it should be.

**Wrong declination.** Conditions fixed before the runs: (a) every flight at 0.8 rad and more is corrected; (b) after the first correction never beyond `d + v²/(2 × 6.87) + 0.3 v + 2` m (d, v: distance and speed at the correction) and never beyond 15 m; (c) true heading error 0.1 s after the last correction at most 0.44 rad in every flight and at most 0.3 rad in 80 %; (c2) the same two figures for the largest error from 0.1 s to 5 s after; (d) at most two corrections, no containment; (e) `gust-hold` within 1.5 m and 0.5 m rms from 15 s after; (f) `rc-loss-position` lands within 2 m of home. The fixed set is 288 flights (both files, 0.5 to 3.14 rad, 208 of them at 0.8 rad and more); the fresh set 540 flights (both files, 0.8 to 3.14 rad and their negatives, new runs).

| Condition | Fixed set, as proposed | Fresh set, as proposed |
|---|---|---|
| (a) | holds: 208 of 208 | **FAILS**: 3 not corrected (`gust-hold` F405 520 and 530 at 0.8 rad, 530 at 0.85) |
| (b) | **FAILS**: 19 flights beyond the bound, 2 beyond 15 m, largest 17.50 m | **FAILS**: 46 of 537 beyond the bound, 16 beyond 15 m, largest 25.27 m |
| (c) | holds: largest 0.437 rad, 84.5 % at most 0.3 | **FAILS**: 1 over 0.44 (0.467 rad); 89.0 % |
| (c2) | **FAILS**: 5 over 0.44, largest 0.641 rad, 73.0 % | **FAILS**: 3 over 0.44, largest 0.467 rad, 78.4 % |
| (d) | holds | holds (536 with one correction, 1 with two) |
| (e), (f) | hold (0.77 m, 0.44 m rms; 1.37 m) | hold (0.73 m, 0.44 m rms; 0.59 m) |

The first form fails the same conditions, within one or two flights of these counts. The failures were recorded, not mended: no constant was tuned to pass (rulings R4 and R6). The three uncorrected flights hold position (at most 3.15 m from the set-point) with the heading 0.7 rad wrong. Over 120 s hovers (first form), 7 of 270 at 0.8 to 0.9 rad are never corrected and hold with 0.69 to 0.73 rad wrong for the whole flight. The fit reads the heading error too large, by 0.17 to 0.19 rad on average, at every angle from 0.8 to 2.0 rad; the cause is not established.

**Condition (d) fails on the file that was to join the standard set.** `wrong-heading-offboard` is `gust-hold` with `EKF_MAG_DECL = 1.57`, flown on its own 200 runs on both profiles: 400 flights. All 400 are corrected.

- But run 69 is contained on both profiles. The first correction (-1.956 rad on the F405, -1.961 on the H743, at 6.80 s) over-reads an error of 1.57 rad by 0.39 rad; the second (+0.750 / +0.782 at 10.80 s) does not finish the job; the third verdict (16.0 s / 16.2 s) contains: `ESTIMATOR_UNHEALTHY`, `LandNow`. The vehicle lands 29.9 m (F405) and 74.6 m (H743) from home.
- The first form holds that run (its second correction is +0.685 / +0.720 at 11.0 s).

So condition (d), which held on the 828 flights of the two sets in both forms, fails for the proposed form on 2 of these 400 flights, one run of 200. By the stop rule fixed for that file, it was not added. The largest tilt in the 400 flights is 49.7°.

**Healthy flights: the guard never acts.** 1,430 flights of the scenario set, 600 with sustained turns, 60 hard manoeuvres (figures of eight, a climbing spiral, an orbit in gusty wind, dashes with hard stops) and 310 flown with the proposed binary: zero heading events, and every trace hash equal to that of the simulator without the guard. The largest value of the statistic with the gates open was 0.283 (dashes), against 2 held for 1 s.

**Magnetic disturbances: the conditions fixed for them.** The first experiment rotated the field from 10 s, for 5 or 15 s, as a step or a 2 s ramp, in `gust-hold`, `geofence` and `rc-loss-position` (1,080 flights, first form). Conditions were fixed before the runs.

- At 1.0 and 1.5 rad: at most two corrections, no containment, never beyond 15 m. **Holds** in the 720 flights it was fixed for. A step is refused by the filter's own magnetometer gate; a ramp drags the heading and it comes back by itself.
- At 0.5 rad: no correction in `gust-hold` or `rc-loss-position`, a correction in `geofence` makes the true heading error smaller, and the same bounds. **FAILS in 104 of 360 flights, in both forms.** 52 `rc-loss-position` flights (all with the 15 s disturbance) were corrected where the condition said none; each of those corrections made the true heading error smaller. 51 `geofence` flights went beyond 15 m: the disturbance and not the guard (47 of them were flown with no guard as well, and all 47 are beyond 15 m there too; the other 4 were never corrected). 1 uncorrected `rc-loss-position` flight went beyond 15 m.
- The condition for 1.0 and 1.5 rad, applied where it was not fixed, **fails** when the disturbance comes during the take-off climb: 15 of 80 flights for the first form (12 of them contained), 4 of 80 as proposed (none contained), 26 of 80 with no guard.
- A rotation of 1.0 rad or more that never ends is refused by the filter for about 30 s; then the filter resets its yaw to the rotated field, which is the filter's own behaviour from before the guard. The guard then corrects it, in motion and in a 120 s hover (40 of 40 flights; the 120 s hovers were flown with the first form only, not as proposed). The never-ending set below has 40 s hovers: there a 1.0 rad ramp leaves 5 of 5 hovers uncorrected and armed with the heading 1.02 to 1.06 rad wrong at the end.

**Magnetic disturbances that come and go**, five sets flown in three arms (905 flights):

| Set | Flights | Bad: first form / as proposed / no guard | Containments: first / proposed |
|---|---|---|---|
| `rc-loss-position`, 0.5 to 0.9 rad for 15 or 30 s | 360 | 41 / 1 / 139 | 0 / 0 |
| during the take-off climb | 160 | 63 / 30 / 72 | 16 / 0 |
| from before arming | 150 | 9 / 7 / 120 | 0 / 0 |
| never ends | 150 | 41 / 41 / 60 | 0 / 0 |
| Position mode, turning | 85 | 8 / 3 / 9 | 0 / 0 |
| all five | 905 | 162 / 82 / 400 | 16 / 0 |

In these five sets no flight is worse as proposed than with the first form by more than 5 m, and none is worse than with no guard by more than 20 m. **Both statements hold for these five sets only.** Over every set the checker flew (4,461 flights in both forms, 2,730 also with no guard), 93 flights are worse than the first form by more than 5 m, in 11 sets, and 6 are worse than no guard by more than 20 m. Of the 82 bad flights above, 65 are flights that neither form corrects (a hover with a dragged heading, geofence flights at 0.5 rad), 7 are rotations of 1.57 or 3.14 rad from before arming that end at 8 s, and 10 are corrected flights that go 15.6 to 40.9 m out and land at home. The seven rotations from before arming stay bad: all seven end armed, hovering within 8.4 m, with the heading 1.58 to 3.11 rad wrong. Each was corrected once. The time of the reset and its mechanism were observed in the first form's flights (no per-flight table of the form as proposed holds that timeline); the end state of the seven is from the table of the form as proposed. When the filter resets its yaw to the magnetometer at 39 to 40 s, it reads the returned field through the shift that was learned while the field was rotated, and the heading is wrong again. The reset is not a recovery.

**GPS faults.** The check is the same in both forms, so the counts of corrections are the same; what follows a correction differs.

| GPS fault | What the check does | Largest distance: first form → as proposed |
|---|---|---|
| velocity jumps (5,760 starts) | zero corrections: holds | — |
| wrong time stamp, healthy flights (1,056) | zero corrections: holds | — |
| GPS velocity noise, no `s_acc` reported (2,112 starts) | 4 false corrections, 0.189 % (fixed limit 0.3 %: holds) | 35.3 → **78.2 m** |
| the same noise with `s_acc` reported (2,112 starts) | 4 false corrections (fixed limit zero: **FAILS**) | |
| time stamp 0.10 / 0.15 s late, wrong heading (20 flights each) | | 77.1 → 62.2 m / 101.0 → **237.7 m** (containments 1 → 2) |
| noise with a wrong declination (250) | the right correction delayed | 421.7 → 395.1 m (129 beyond 15 m in both) |
| an outage just before the correction (120) | the correction delayed | 148.9 → 145.3 m (31 beyond 15 m in both) |
| a velocity jump 0.5 s before / 0.2 s before / at the correction (240) | | 136.5 → 136.6 / 63.4 → 63.1 / 57.6 m in both (55 beyond 15 m in both) |

At each false correction the heading had been right (angles 1.4 to 3.0 rad), and a second correction undid it, using up the budget. In these sets single flights move both ways by tens of metres between the two forms (15 worse by more than 5 m, 13 better).

### Known limits of stage 1

1. **Not corrected:** a heading wrong by less than about 0.8 rad in a hover, and 3 of 540 at 0.8 to 0.85 rad. The vehicle holds position with the heading wrong. A heading dragged by a disturbance in a hover is not seen either: no acceleration, no verdict.
2. **After a correction** the vehicle can be up to 25 m from where it should be (46 of 537 beyond the bound, 16 beyond 15 m). The heading is left wrong by up to 0.47 rad 0.1 s after the last correction, and by up to 0.64 rad in the 5 s after it (fixed set); 10 s after, the median is 0.150 rad and the largest 0.380 (fresh set). The fit reads the error too large by 0.17 to 0.19 rad on average, and the re-referenced magnetometer holds that error in place.
3. **In the plain fault itself a flight can end in a forced landing.** `gust-hold` with a compass a quarter turn off, 400 flights: one run, on both profiles, is corrected twice and then contained, and lands 30 m and 75 m from home. The first form holds that run.
4. **What the magnetometer reads at the moment of a correction is learned for the rest of the flight.** The shift trusts one reading. If the field is disturbed just then, the heading goes wrong again when the field returns. A spike on the last reading (180 flights): bad 38 against 19 for the first form, and one flight 152.2 m out against 22.6 m. A step of the field on at the correction (240 flights): at 2.0 rad, bad 23 against 13 and 12 containments against 1; the worst flight (`rc-loss-position` F405 524 at 3.14 rad) is contained, then climbs to 711 m and is 2,035.9 m from home and still armed when the file ends (its largest distance from where it should be is 2,035.5 m; first form 22.0 m, lands; no guard 378.0 m, of the same kind). A correction made while a disturbance is still on learns the disturbance: in a long hover at 0.8 rad, 14 of 15 flights end 0.65 to 0.80 rad wrong with the check silent. The first form does not read the magnetometer at the correction and is immune to the spike and the 2.0 rad step; at a 1.0 rad step it is far worse (bad 87 against 33, containments 39 against 1, largest 4,005.3 m).
5. **False corrections** of a right heading after GPS velocity noise: about 2 per 1,000 noisy starts, up to 78.2 m out, undone by a second correction, which uses up the budget.
6. **GPS trouble at the wrong moment:** an outage just before the correction (145.3 m), noise before it (395.1 m), a jump just before it (136.6 m), a time stamp 0.15 s late (237.7 m, with a containment). The board's GPS time stamp has not been checked.
7. **A containment is not a safe ending.** `LandNow` after a containment flies without GPS, on an estimate that can run away. Of 48 containments in the checker's sets, 18 went beyond 100 m and 5 beyond 500 m, and 12 were still armed when the file ended; the median of their largest distance is 71.6 m (the checker's report and the planner's sheet say 73.6, the upper of the two middle flights; the per-flight table gives 69.6 and 73.6, and the median of 48 is their mean). A vehicle can climb, fly kilometres, or lose control and be terminated (first form: 135 containments, 30 beyond 100 m, 8 beyond 500 m, 23 still armed; one flight tilted to 132° and was terminated 1,632.7 m from home).
8. **"Never worse than the first form by more than 5 m" and "never worse than no guard by more than 20 m" are true of the five sets of ruling R7 only.** Over all 4,461 flights they are 93 flights and 6 (of 2,730): the spike and the step of limit 4 (17 and 32), corrections made while a disturbance is on (28), the GPS-fault sets (15), a long hover (1); the 6 are 5 contained flights after a second disturbance and the 2,035.5 m flight.
9. The cost on the F405 was measured on the host only (19.6 ns per step); the board measurement belongs to bring-up.

The next four limits are shown by no flight: the simulator has one GPS rate and reports a fixed speed accuracy.

10. **The GPS rate.** The check uses only intervals between fixes of 0.1 s to 0.3 s. The simulated receiver gives a fix every 0.2 s, and nothing else was flown. A receiver at 10 fixes a second sits on the lower edge: an interval a few microseconds short is not used and breaks the run of intervals a verdict needs, so the guard may never speak. A faster receiver is never judged at all: the guard is silent, and nothing says so except `fit_used` 0 in the log. This is a condition of the bring-up on a board, beside the check of the GPS time stamp, and work for stage 2.
11. **The fit's memory.** The sums fade only over intervals that are used. While intervals are refused (the receiver reports a speed accuracy above 0.5 m/s, fixes are 0.3 s to 1 s apart, or fixes are less than 0.1 s apart, as in known limit 10) the sums neither fade nor restart, so what was learned before still counts in full afterwards. Not measured in flight.
12. **The noise floor.** The check takes its noise floor from `EKF_GPS_VEL_N`. At the far ends of that parameter's range the guard is silent: at 100 m/s the statistic cannot reach the rule; near zero, with a receiver that reports no speed accuracy, every interval is gated out.
13. **The shift after a silent magnetometer.** With no magnetometer reading in the last 0.5 s the shift is the whole yaw step. That is right when the field was the cause. If the yaw drifted while the magnetometer was silent, the shift is wrong by the whole step, and when the magnetometer returns the heading is wrong by it again. Not measured in flight: the silence that was flown had a wrong declination, where the whole step is right.

**Stage 1 is a step, measured in simulation only. It is not for flight on a real vehicle until at least known limits 4 and 7 are dealt with (Deferred items 1 and 2), the board's GPS time stamp is checked (known limit 6) and the board's GPS gives fixes at a rate the check judges (known limit 10).**

### Not chosen

- **The shift equal to the yaw step (the first form).** Decided by ruling R7's conditions, fixed before the build. The wording of S3 was changed once, after a sample of 109 flights and before the full run, because its first measure (the learned shift read from the timeline) could not be read for the new rule. S1, flights the first form neither corrects nor contains are bit for bit unchanged (716 of 716 over every set); S2, the wrong-declination sets not worse (the largest distance after the first correction grows by at most 0.83 m in any flight; the failure counts go up by 0 to 2 per set); S3, the five disturbance sets better. All three hold.

  | | First form | As proposed |
  |---|---|---|
  | five disturbance sets: bad / containments / worse than no guard by more than 20 m | 162 / 16 / 55 | 82 / 0 / 0 |
  | every set (4,461; no guard on 2,730): bad / containments / worse than no guard | 872 / 135 / 128 | 631 / 48 / 6 |
  | the field returned within 1 s before the verdict (180): bad | 77 | 0 |
  | a spike at the kept reading (180): bad / containments / largest | 19 / 0 / 22.6 m | 38 / 2 / 152.2 m |
  | a 1.0 rad step on at the correction (120): bad / containments / largest | 87 / 39 / 4,005.3 m | 33 / 1 / 119.4 m |
  | a 2.0 rad step on at the correction (120): bad / containments / largest | 13 / 1 / 28.9 m | 23 / 12 / 2,035.5 m |
  | `wrong-heading-offboard` (400): contained | 0 | 2 |

  The first form does not read the magnetometer at the correction, so it is immune to a spike on the kept reading and to a 2.0 rad step on at the correction. At a 1.0 rad step it is far worse: bad 87 against 33, containments 39 against 1, largest 4,005.3 m against 119.4 m. It also holds run 69 of the plain fault. It is worse wherever a disturbance has dragged the heading before the correction. The cost on wrong-declination flights is small: in the 5 s after the correction the error is larger by 0.009 rad on average (31 of 537 flights worse by more than 0.05 rad, 4 better).
- **A robust (median) innovation for the shift**, over the readings of the freshness window. The checker recommended it before merging (finding HT2-1). Not followed, and not measured: it would not mend the step class (the whole window is stepped) nor run 69, and stage 2's first item replaces the shift altogether.
- **Not using the magnetometer after a correction**, as PX4 does at its own emergency yaw reset. Measured as a prototype only, never in the repository: after a correction the magnetometer is not fused until disarm, and the heading's validity no longer needs it. Conditions T1 to T5 for it to replace the proposed form were fixed before its sweep was read. The same flights in three forms (A first form, B as proposed, C the prototype):

  | Set (flights) | Bad A / B / C | Containments A / B / C | Largest A / B / C |
  |---|---|---|---|
  | wrong declination, fresh (540) | 18 / 19 / 17 | 0 / 0 / 0 | 24.4 / 25.3 / 24.0 m |
  | five disturbance sets (905) | 162 / 82 / 100 | 16 / 0 / 4 | 310.2 / 83.3 / 83.3 m |
  | a spike at the kept reading (180) | 19 / 38 / 18 | 0 / 2 / 0 | 22.6 / 152.2 / 21.4 m |
  | a step on at the correction (240) | 100 / 56 / 24 | 40 / 13 / 0 | 4,005.3 / 2,035.5 / 22.7 m |
  | a second disturbance after a correction (90) | 31 / 27 / 0 | 14 / 11 / 0 | 1,632.7 / 546.2 / 6.4 m |
  | long hovers (80) | 6 / 1 / 15 | 5 / 0 / 5 | 41.1 / 30.5 / 12.9 m |
  | ended later, then a long hover (60) | 13 / 24 / 30 | 0 / 0 / 0 | 63.9 / 37.9 / 8.2 m |
  | nine sets together (2,390) | 384 / 275 / 232 | 75 / 26 / 9 | 4,005.3 / 2,035.5 / 83.3 m |

  Two of the nine sets are not shown: the fixed wrong-declination set (28 bad in all three forms) and seven long flights (7 / 0 / 0 bad).

  It is far better where the magnetometer misbehaves after a correction. It corrects all 400 flights of `wrong-heading-offboard` exactly once, none contained, within 8.2 m. With no magnetometer holding the fit's over-read in place, GPS velocity brings the heading to the truth: 10 s after the correction the median error is 0.028 rad against 0.150. T1, T2 and T5 hold. **It fails T4**: in a hover after a correction the heading drifts. In the long hovers 15 flights are bad with it and not as proposed (a rotation that never ends: 10 of 10 end armed 0.53 to 0.94 rad wrong; the 1.0 rad ramp in the climb: 5 of 5 contained); in the climb set it has 55 bad against 30. The reason: the disturbance had already dragged the filter's z gyro bias (to -0.058 rad/s in a flight read), and with the magnetometer retired nothing teaches it back, so the heading drifts about 0.06 rad/s. Two treatments of the bias were tried the same evening and each broke another class. Its count covers nine of the checker's sets only; the other 2,071 flights were still flying when the ruling (R8) was made. It is stage 2's first item, as a design task with these tables. This is what was measured, not a promise of what stage 2 will reach.
- **A separate tilt reference for the fit.** It corrected 48 of 54 healthy orbits: a healthy vehicle in a sustained turn was "corrected" and then contained. Built behind a switch and taken out (ruling R6). This is why the healthy set holds sustained turns, and why the test `a_healthy_sustained_turn_is_left_alone` exists.
- **A second, smaller step after the correction.** It read its angle in the second after the correction while the filter was still settling, and overshot. Guidance re-bases the yaw set-point at every estimator reset, so the vehicle kept the nose where the overshoot left it. In `rc-loss-position` F405 run 510 at 1.0 rad it went 7.84 m against 3.13 m, and 6 of 45 Position-mode flights with the step went more than 1 m further out, up to 4.7 m. Taken out (R6).
- **`EKF_HDG_K` 1.5 or `EKF_HDG_T` 0.6 as defaults.** Both do better in the knife-edge band (Open decisions), and both raise the false corrections under GPS velocity noise: 12 and 8 starts of 2,112 against 4. With K 1.5 one start is contained in each form, in different flights: 98.1 m away with the first form, 66.9 m away as proposed. With either, healthy flights are untouched (280 flights with K 1.5, 600 with T 0.6).

### Open decisions (the owner's)

- **Whether to merge stage 1** with the limits above, in simulation only.
- **`EKF_HDG_K` 2 or 1.5.** `rc-loss-position` at 0.65, 0.7 and 0.75 rad, 120 flights for each value: corrected 93 against 119, beyond 15 m 21 against 0; healthy flights untouched by 1.5; but false corrections under GPS velocity noise 4 against 12 of 2,112.
- **`EKF_HDG_T` 1.0, 0.8 or 0.6 s.** 112 flights: (b) failing 14 / 7 / 7, beyond 15 m 2 / 0 / 0; two flights worse at 0.6; false corrections under noise 4 against 8 at 0.6.
- The planner's recommendation: keep K 2 and T 1.0 until the false corrections under GPS noise are dealt with. The defaults are not changed.

### Deferred (stage 2, in this order)

1. **The magnetometer after a correction** (replaces the declination shift and the planned "disturbance watch"): stop using it; treat the z gyro bias, which the same fault corrupts; keep the yaw variance bounded in a hover with no magnetometer; use the magnetometer again only when it agrees with the heading the motion gives; a pre-arm notice after a corrected flight. A design task first, with the three measured forms as its input. PX4's parts, read at release v1.18.0: `mag_fault`, set at its emergency yaw reset (the magnetometer no longer corrects the attitude, its field states keep learning, and arming is refused while the fault stands, also after landing); `resetGyroBiasZCov()` (the variance of the z gyro bias is raised, its value is kept); `mag_heading_consistent` (the magnetometer returns no earlier than 7 s after the reset, on a reading within 0.3 rad of the heading while the vehicle accelerates with GPS). For the yaw variance in a hover with GPS PX4 has no bound: its clamp of the heading variance (`heading_observable`) acts only when there is no north-east aiding at all. (An earlier text of this item named a heading update of zero innovation as PX4's bound; that function is not in v1.18.0.) It must hold the classes of `wrong-heading-offboard`, of a disturbance that ended before the correction, of a correction made while the field is disturbed, of a disturbed reading at the correction, and the prototype's hover classes, together.
2. **The landing after a containment:** a brake and a descent that does not follow a runaway estimate (limit 7; more urgent than first thought).
3. **The fit's over-read** (0.17 rad): a tilt that survives a wrong heading, tested against orbits in wind and dashes.
4. **False corrections after GPS noise:** a warm-up of the fit after a restart; the filter's GPS velocity test ratio as a second witness (a level between 0.0159 and 0.0313 puts all 54 wrong-heading corrections above it and 7 of 8 false corrections below it; the ratio is not computed at the fix the verdict acts on today).
5. **The snap at a correction trusts one fix;** a refusal in the core of GPS stamps later than their arrival.
6. **A yaw set-point that turns with a heading step** (as PX4 does) in place of re-basing on the estimate.
7. **The owner's levers K and T** once item 4 is done.
8. **`scenarios/wrong-heading-offboard.toml` joins the standard set** when every one of its 400 flights is corrected and none contained.
9. **The check at other GPS rates** (known limit 10): fixes faster than 10 a second joined into intervals of at least 0.1 s, and the lower edge.
10. **Fading the sums over every judged fix** (known limit 11). It may change measured flights, so it is to be flown.
11. **The clock of the estimator log topic beside the fixes**: a record by the topic's clock can stand beside a fix's own record ([ADR-0005](0005-logging-and-replay.md) §3).

### Measurements

Binaries by commit: the first form (70b00b5) and as proposed (95c8054; b444146 flies the same, three flights compared by trace hash). "No guard" is the first form's binary (70b00b5) with the check made as unwilling as its parameters allow (`EKF_HDG_THR` 1, `EKF_HDG_K` 5, `EKF_HDG_T` 5), not the code before the guard, and it still corrects late (The fault); healthy flights are compared with the simulator before any guard code. Wrong-declination flights set `EKF_MAG_DECL` against a site of declination 0. The disturbance sets use the simulator fault `mag-rotate`; the GPS sets `gps-vel-offset`, `gps-vel-noise`, `gps-time-offset`, `gps-loss` and `[sim] gps_latency_us`. The wrong-declination sets, the disturbance sets and every GPS-fault flight with a correction were flown again by an independent checker in both forms, flight by flight, with its own reader; where both exist, the checker's per-flight table is the one given here. The counts of GPS-fault starts without a correction and the healthy sweeps are the builder's, except 310 healthy flights the checker flew with the proposed binary. `wrong-heading-offboard` was flown by the builder (as proposed) and by the planner (all three forms). The prototype of "Not chosen" was flown by the planner only.
