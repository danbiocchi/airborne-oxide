// SPDX-License-Identifier: AGPL-3.0-or-later
//! The heading check (stage 1, piece P1 of the heading guard) in a whole
//! flight: the supervisor's airborne state reaches it, a wrong declination
//! gets a verdict, a right heading never does, and the verdict acts only
//! when it is given (the heading guard's second part): until its first
//! correction a flight is the flight with the check silenced by its
//! parameters, bit for bit.

use std::path::Path;

use oxide_core::schedule::{F405_LEAN, H743_FULL, Profile};
use oxide_sim::flight_log::{Level, LogBuild, SharedBuffer};
use oxide_sim::replay::{ReplayOptions, Stop, replay};
use oxide_sim::scenario_file;

/// What a flight leaves of the check.
struct Outcome {
    /// Fixes judged before the vehicle was first armed (none expected).
    judged_before_arming: u32,
    /// Fixes judged by the end.
    judged: u32,
    /// Fixes at which the verdict was `Correct`.
    verdicts: u32,
    /// `t_sample` of the first fix with the verdict, s.
    first_verdict_s: Option<f64>,
    /// Index in `trace` of the first tick with a correction made.
    first_correction_tick: Option<usize>,
    /// Corrections made and the latch, at the end.
    corrections: u8,
    contained: bool,
    /// Truth and estimate of every tick, as bits.
    trace: Vec<[u64; 8]>,
}

fn fly(scenario: &str, profile: Profile, index: u64, params: &[(&str, f64)]) -> Outcome {
    let path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("../../scenarios/{scenario}.toml"));
    let file = scenario_file::load_path(&path).expect("the file loads");
    let list: Vec<(String, f64)> = params.iter().map(|(n, v)| ((*n).to_string(), *v)).collect();
    let mut sim = file
        .build_with_params(profile, index, &list)
        .expect("builds");
    let end = file.end();
    let mut out = Outcome {
        judged_before_arming: 0,
        judged: 0,
        verdicts: 0,
        first_verdict_s: None,
        first_correction_tick: None,
        corrections: 0,
        contained: false,
        trace: Vec::new(),
    };
    let mut armed_once = false;
    loop {
        let r = sim.step();
        if r.t >= end {
            break;
        }
        armed_once |= r.armed;
        let fit = sim.core().telemetry().heading_fit;
        if !armed_once {
            out.judged_before_arming = fit.seq;
        }
        if fit.verdict > 0 && out.first_verdict_s.is_none() {
            out.first_verdict_s = Some(fit.t_us as f64 * 1e-6);
        }
        let est = r.core.and_then(|c| c.estimate);
        out.trace.push([
            r.position.x.to_bits(),
            r.position.y.to_bits(),
            r.position.z.to_bits(),
            r.velocity.x.to_bits(),
            r.velocity.y.to_bits(),
            r.attitude.z.to_bits(),
            est.map_or(0, |e| u64::from(e.position.x.to_bits())),
            est.map_or(0, |e| u64::from(e.attitude.z.to_bits())),
        ]);
        out.judged = fit.seq;
        if out.first_correction_tick.is_none() && sim.core().estimator().heading_corrections() > 0 {
            out.first_correction_tick = Some(out.trace.len() - 1);
        }
    }
    out.verdicts = sim.core().estimator().heading_verdicts();
    out.corrections = sim.core().estimator().heading_corrections();
    out.contained = sim.core().estimator().heading_contained();
    out
}

/// The check's own parameters set as unwilling as they allow: a threshold of
/// 1 rad at 5 sigma held for 5 s (the tops of their ranges). It can still
/// speak for an error well above 1 rad held for 5 s, so use it only at about
/// 1 rad of error or on healthy flights.
const SILENT: [(&str, f64); 3] = [("EKF_HDG_THR", 1.0), ("EKF_HDG_K", 5.0), ("EKF_HDG_T", 5.0)];

#[test]
fn the_airborne_state_reaches_the_check_and_a_right_heading_gets_no_verdict() {
    for profile in [F405_LEAN, H743_FULL] {
        let o = fly("gust-hold", profile, 500, &[]);
        assert_eq!(o.judged_before_arming, 0, "{}", profile.name);
        // Take-off at about 3 s of a 40 s flight at 5 fixes a second.
        assert!(
            o.judged > 100,
            "{}: {} fixes judged",
            profile.name,
            o.judged
        );
        assert_eq!(o.verdicts, 0, "{}", profile.name);
    }
}

#[test]
fn a_wrong_declination_is_corrected_and_until_then_the_flight_is_the_silenced_one() {
    for (profile, index) in [(F405_LEAN, 500), (H743_FULL, 501)] {
        let mut wrong = vec![("EKF_MAG_DECL", 1.0)];
        let loud = fly("gust-hold", profile, index, &wrong);
        assert_eq!(loud.judged_before_arming, 0);
        assert!(loud.verdicts > 0, "{}: no verdict", profile.name);
        let t = loud.first_verdict_s.expect("a first verdict");
        // D2 measured 4 to 6 s after take-off for 1 rad.
        assert!(
            (4.0..14.0).contains(&t),
            "{}: verdict at {t} s",
            profile.name
        );
        // One verdict, one correction, no containment.
        assert_eq!(loud.corrections, 1, "{}", profile.name);
        assert!(!loud.contained, "{}", profile.name);
        // The same flight with the check silenced never corrects, and is the
        // same flight bit for bit until the correction (both flights run the
        // check; that it adds nothing before a correction is held by
        // `an_uncorrected_flight_with_a_declination_is_the_flight_before_the_guard`
        // and the pinned hashes).
        wrong.extend(SILENT);
        let quiet = fly("gust-hold", profile, index, &wrong);
        assert_eq!(quiet.verdicts, 0, "{}", profile.name);
        assert_eq!(quiet.corrections, 0, "{}", profile.name);
        assert_eq!(loud.trace.len(), quiet.trace.len());
        let first = loud.first_correction_tick.expect("a correction tick");
        assert!(
            loud.trace[..first] == quiet.trace[..first],
            "{}: the flights differ before the correction (tick {first})",
            profile.name
        );
        assert!(
            loud.trace[first..] != quiet.trace[first..],
            "{}: the correction changed nothing",
            profile.name
        );
    }
}

#[test]
fn the_check_parameters_change_nothing_in_a_healthy_flight() {
    let a = fly("rc-loss-position", F405_LEAN, 500, &[]);
    let b = fly("rc-loss-position", F405_LEAN, 500, &SILENT);
    assert_eq!(a.verdicts, 0);
    assert!(a.judged > 100);
    assert!(a.trace == b.trace);
}

/// A vehicle armed and idling on the ground with a wrong declination: the
/// supervisor's flag is `armed && !landed`, and the landing detector says
/// "not landed" while armed with thrust up, so the check is live between
/// arming and lift-off. Whether anything acts there: nothing does. The
/// vehicle does not move, so no interval has any acceleration in it
/// (`Sa` stays below its minimum) and the check never says anything; the
/// correction and the latch are never set.
#[test]
fn a_vehicle_idling_armed_on_the_ground_with_a_wrong_declination_is_not_corrected() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/armed-idle.toml");
    let file = scenario_file::load_path(&path).expect("the file loads");
    for profile in [F405_LEAN, H743_FULL] {
        let params = vec![("EKF_MAG_DECL".to_string(), 1.0)];
        let mut sim = file.build_with_params(profile, 1, &params).expect("builds");
        let end = file.end();
        let (mut armed_s, mut judged_armed, mut max_sa) = (0.0_f64, 0_u32, 0.0_f32);
        let mut armed_at = None;
        let mut flew = false;
        loop {
            let r = sim.step();
            if r.t >= end {
                break;
            }
            if r.armed {
                armed_at.get_or_insert(r.t.as_secs_f64());
                armed_s = r.t.as_secs_f64() - armed_at.unwrap_or(0.0);
                let fit = sim.core().telemetry().heading_fit;
                judged_armed = fit.seq;
                max_sa = max_sa.max(fit.sa);
            }
            flew |= r.position.z < -0.3;
            let est = sim.core().estimator();
            assert_eq!(est.heading_corrections(), 0, "{}", profile.name);
            assert!(!est.heading_contained(), "{}", profile.name);
            assert_eq!(est.declination_shift(), 0.0, "{}", profile.name);
        }
        assert!(!flew, "{}: the vehicle left the ground", profile.name);
        assert!(armed_s > 10.0, "{}: armed for {armed_s} s", profile.name);
        // The check was live for a moment (fixes were judged while armed on
        // the ground, until the landing detector said landed: the idle
        // thrust of this airframe is below its touchdown fraction) and never
        // said anything.
        assert!(judged_armed >= 1, "{}: {judged_armed} fixes", profile.name);
        assert_eq!(sim.core().estimator().heading_verdicts(), 0);
        assert!(max_sa < 0.3, "{}: Sa reached {max_sa}", profile.name);
    }
}

/// The replay log carries what the core was given, not what the check
/// computed: a flight whose heading was corrected (and one that was
/// contained) replays bit for bit, because the correction is in the outputs
/// the replay compares (the attitude, the set-points, the motors, the status).
#[test]
fn corrected_and_contained_flights_replay_bit_for_bit() {
    let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios/gust-hold.toml");
    let file = scenario_file::load_path(&path).expect("the file loads");
    for (profile, index, nmax) in [
        (F405_LEAN, 500, 2.0),
        (H743_FULL, 501, 2.0),
        (F405_LEAN, 502, 0.0),
    ] {
        let params = vec![
            ("EKF_MAG_DECL".to_string(), 1.0),
            ("EKF_HDG_NMAX".to_string(), nmax),
        ];
        let mut sim = file
            .build_with_params(profile, index, &params)
            .expect("builds");
        let buf = SharedBuffer::new();
        sim.start_log(
            Level::Replay,
            &LogBuild::sim("heading-guard"),
            Box::new(buf.clone()),
        )
        .expect("the replay level starts");
        let mut flown = 0_u64;
        let (mut corrected, mut contained) = (false, false);
        loop {
            let r = sim.step();
            flown += 1;
            if r.t >= file.end() {
                break;
            }
            corrected |= sim.core().estimator().heading_corrections() > 0;
            contained |= sim.core().estimator().heading_contained();
        }
        sim.finish_log().expect("finishes");
        // The count, the latch and the shift are cleared at the disarm after
        // the landing (the core tells the estimator the supervisor's
        // `armed`). Only the contained flight (nmax 0) is checked here; the
        // corrected flights' count and shift at the end are not.
        if nmax <= 0.0 {
            let est = sim.core().estimator();
            assert!(!est.heading_contained() && est.heading_corrections() == 0);
            assert_eq!(est.declination_shift(), 0.0);
        }
        if nmax > 0.0 {
            assert!(corrected && !contained, "{}: corrected", profile.name);
        } else {
            assert!(contained && !corrected, "{}: contained", profile.name);
        }
        let r = replay(&buf.bytes(), &ReplayOptions::default()).expect("replays");
        eprintln!(
            "{}: {} of {flown}: {:?} {:?}",
            profile.name, r.ticks, r.stop, r.first_difference
        );
        assert_eq!(r.ticks, flown, "{}", profile.name);
        assert!(
            r.identical() && r.stop == Stop::End,
            "{}: {}",
            profile.name,
            r.lines().join("; ")
        );
    }
}

/// A flight with a non-zero `EKF_MAG_DECL` that the guard never corrects is
/// the flight the reference simulator (built before any of the guard's code)
/// flies, bit for bit: the alignment takes the declination parameter as it
/// is when there is no shift (no wrap, no recomputed cosine and sine). The
/// pinned hashes are the reference simulator's own for these flights.
#[test]
fn an_uncorrected_flight_with_a_declination_is_the_flight_before_the_guard() {
    for (decl, index, reference) in [
        (0.3_f64, 500_u64, 0x47cd_7094_5b13_926e_u64),
        (0.7, 500, 0xe07b_80e8_7562_2c05),
    ] {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios/gust-hold.toml");
        let file = scenario_file::load_path(&path).expect("the file loads");
        let params = vec![("EKF_MAG_DECL".to_string(), decl)];
        let mut sim = file
            .build_with_params(F405_LEAN, index, &params)
            .expect("builds");
        sim.run_until(oxide_core::time::Micros(file.end().0), |_| {});
        assert_eq!(
            sim.core().estimator().heading_corrections(),
            0,
            "decl {decl}: the flight must not be corrected"
        );
        assert_eq!(
            sim.trace_hash(),
            reference,
            "decl {decl}: not the reference simulator's flight"
        );
    }
}

/// A healthy vehicle in a sustained turn is left alone. The tilt reference
/// that an earlier build tried made a healthy orbit "wrong" (a correction of
/// -1.1 rad on a right heading), and no whole-flight test flew a turn. Three
/// files in `tests/data/`: an orbit of 20 m radius at 6 m/s, a circle of
/// 12 m radius at 8 m/s, and the orbit again in a gusty wind of 5 to 8 m/s,
/// the nose along the path in all three, flown on run 600 on both profiles.
/// Expected: no `HeadingCorrected`, no `HeadingContained`, no correction
/// counted at the end, and the check's statistic
/// `(|eps| - EKF_HDG_THR) / sigma` at the fixes where its gates are open
/// (the interval used, `Sa` at its minimum, `kappa` and `rho` in their
/// ranges) stays below 0.5 (the rule speaks at 2, held for one second).
/// Measured on these flights, the largest such statistic (F405, H743; fixes
/// open of 384): orbit -0.350, -0.348 (368 open); circle -0.360, -0.391
/// (367); orbit in wind -0.536, -0.554 (367). So the head reads -0.35 on the
/// calm files and -0.54 in the wind, and the limit of 0.5 is about 1 above
/// the largest.
/// The fit's input is the filter's own attitude: turn it by the yaw alone
/// (roll and pitch taken as zero) and a banked turn is read as a rotation
/// of the heading (this test sees it); give the fit half of the roll and
/// pitch and the orbit reads 0.99 (F405) against the old limit of 1, and
/// the checker flew such a fit in gusty orbits and found 7 of 10 corrected
/// on a right heading: the limit of 0.5 and the wind file are for that.
#[test]
fn a_healthy_sustained_turn_is_left_alone() {
    use oxide_core::estimator::heading_check::{KAPPA_MAX, KAPPA_MIN, RES_MAX, SA_MIN};
    use oxide_core::io::EventKind;
    for name in [
        "heading-turn-orbit",
        "heading-turn-circle",
        "heading-turn-orbit-wind",
    ] {
        let path = Path::new(env!("CARGO_MANIFEST_DIR")).join(format!("tests/data/{name}.toml"));
        let file = scenario_file::load_path(&path).expect("the file loads");
        for profile in [F405_LEAN, H743_FULL] {
            let mut sim = file.build_with_params(profile, 600, &[]).expect("builds");
            let end = file.end();
            let (mut seen, mut open, mut worst) = (0_u32, 0_u32, f32::MIN);
            let mut heading_events = 0_u32;
            loop {
                let r = sim.step();
                if r.t >= end {
                    break;
                }
                for e in r.core.as_ref().expect("core part").events.iter() {
                    heading_events += u32::from(matches!(
                        e.kind,
                        EventKind::HeadingCorrected { .. } | EventKind::HeadingContained
                    ));
                }
                let fit = sim.core().telemetry().heading_fit;
                if fit.seq != seen {
                    seen = fit.seq;
                    let gates_open = fit.used
                        && fit.sa >= SA_MIN
                        && (KAPPA_MIN..=KAPPA_MAX).contains(&fit.kappa)
                        && fit.rho <= RES_MAX;
                    if gates_open {
                        open += 1;
                        worst = worst.max(fit.stat);
                    }
                }
            }
            let est = sim.core().estimator();
            eprintln!(
                "{name} {}: {seen} fixes, {open} with the gates open, largest statistic {worst}",
                profile.name
            );
            assert_eq!(heading_events, 0, "{name} {}: heading events", profile.name);
            assert_eq!(est.heading_corrections(), 0, "{name} {}", profile.name);
            assert!(!est.heading_contained(), "{name} {}", profile.name);
            assert_eq!(est.heading_verdicts(), 0, "{name} {}", profile.name);
            assert!(
                open > 200,
                "{name} {}: only {open} fixes open",
                profile.name
            );
            assert!(worst < 0.5, "{name} {}: statistic {worst}", profile.name);
        }
    }
}

/// The length of a horizontal vector (through the core's own math, as the
/// lint wants).
fn horizontal(x: f64, y: f64) -> f64 {
    oxide_core::math::Real::sqrt(x * x + y * y)
}

/// A magnetic disturbance that drags the filter's yaw and then ends (the
/// class of ruling R7). `tests/data/heading-disturbance-ends.toml` is
/// `rc-loss-position` with the fault `mag-rotate` of 0.6 rad from 10 s to
/// 25 s (ramped over 2 s): the filter's yaw follows the field part of the
/// way, the field returns, the yaw does not follow it back, the check speaks
/// (rightly) and the correction turns the yaw to the truth. The
/// magnetometer is right again by then, so a declination shifted by the
/// yaw step alone (as the guard was first built) makes it wrong by the whole
/// angle and it pulls the heading back out: the vehicle left by 160 to
/// 270 m and was still leaving at the end of the file. The rule of R7
/// re-references the magnetometer to the corrected heading (shift =
/// yaw step minus the innovation of the newest reading).
///
/// Flown on runs 601 and 608 on both profiles (every run 600 to 609 is
/// corrected once at 31.6 to 32.0 s and, with the shift equal to the yaw
/// step, ended 165 to 274 m from the plain flight and still armed). Their
/// plain flight is the same file without the `mag-rotate` fault (same name,
/// so the same wind and noise). Measured with the rule: exactly one
/// correction (at about 32 s), no containment, down and disarmed 1.1 to
/// 1.5 m from home (1.47, 1.13, 1.46, 1.14 m), the largest horizontal
/// distance from the plain flight 3.76, 4.15, 3.75 and 4.07 m (limit 9, a
/// little over twice the largest), the declination shift just before
/// landing -0.025, -0.098, -0.030 and -0.097 rad (limit 0.3; the shift is
/// about the disagreement of the filter's yaw and the field, not the yaw
/// step of 0.8 rad). With the shift equal to the yaw step the same flights
/// end 165 to 274 m away, armed.
#[test]
fn a_disturbance_that_ends_is_corrected_once_and_the_heading_stays() {
    use oxide_core::io::EventKind;
    use oxide_sim::faults::FaultKind;
    use oxide_sim::scenario_file::Checker;
    let path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("tests/data/heading-disturbance-ends.toml");
    let file = scenario_file::load_path(&path).expect("the file loads");
    assert!(
        file.faults
            .iter()
            .any(|f| matches!(f.kind, FaultKind::MagRotate { .. }))
    );
    let mut plain = file.clone();
    plain
        .faults
        .retain(|f| !matches!(f.kind, FaultKind::MagRotate { .. }));
    assert_eq!(plain.faults.len() + 1, file.faults.len());
    for profile in [F405_LEAN, H743_FULL] {
        for run in [601, 608] {
            let what = format!("{} run {run}", profile.name);
            // The plain flight's horizontal track.
            let mut sim = plain.build_with_params(profile, run, &[]).expect("builds");
            let mut track = Vec::new();
            loop {
                let r = sim.step();
                if r.t >= plain.end() {
                    break;
                }
                track.push((r.position.x, r.position.y));
            }
            // The flight with the disturbance.
            let mut sim = file.build_with_params(profile, run, &[]).expect("builds");
            let mut checker = Checker::new(&file);
            let (mut worst, mut i) = (0.0_f64, 0);
            let (mut corrected, mut contained) = (0_u32, 0_u32);
            let (mut shift_before_landing, mut last) = (0.0_f32, None);
            loop {
                let r = sim.step();
                if r.t >= file.end() {
                    break;
                }
                checker.add(&r);
                for e in r.core.as_ref().expect("core part").events.iter() {
                    match e.kind {
                        EventKind::HeadingCorrected { .. } => corrected += 1,
                        EventKind::HeadingContained => contained += 1,
                        _ => {}
                    }
                }
                if let Some(&(x, y)) = track.get(i) {
                    worst = worst.max(horizontal(r.position.x - x, r.position.y - y));
                }
                i += 1;
                if r.armed {
                    shift_before_landing = sim.core().telemetry().heading_guard.shift_rad;
                }
                last = Some(r);
            }
            let last = last.expect("a flight");
            let verdict = checker.finish();
            let home = horizontal(last.position.x, last.position.y);
            eprintln!(
                "{what}: corrections {corrected}, largest distance from the plain flight {worst:.2} m, home {home:.2} m, shift before landing {shift_before_landing:.3} rad"
            );
            assert_eq!(corrected, 1, "{what}: corrections");
            assert_eq!(contained, 0, "{what}: containment");
            assert!(!sim.core().estimator().heading_contained(), "{what}");
            assert!(verdict.passed(), "{what}: {:?}", verdict.first_problem());
            assert!(!last.armed, "{what}: still armed at the end");
            assert!(home < 2.0, "{what}: {home} m from home");
            assert!(worst < 9.0, "{what}: {worst} m from the plain flight");
            assert!(
                shift_before_landing.abs() < 0.3,
                "{what}: shift {shift_before_landing}"
            );
        }
    }
}

/// The standard file `wrong-heading-position` (rc-loss-position's flight with
/// `EKF_MAG_DECL` 1.57) on run 0, both profiles: its `[expect]` cannot say
/// that the guard acted, so this does. Exactly one `HeadingCorrected`, no
/// `HeadingContained`, the file's own limits met and no latch at the end.
/// (Its sister file `wrong-heading-offboard`, gust-hold's flight with the
/// same parameter, is not in the standard set: on run 69 of both profiles
/// its first correction was followed by a second and a containment, see
/// report-PB.)
#[test]
fn a_wrong_compass_in_the_standard_scenario_is_corrected_once() {
    use oxide_core::io::EventKind;
    use oxide_sim::scenario_file::Checker;
    let path =
        Path::new(env!("CARGO_MANIFEST_DIR")).join("../../scenarios/wrong-heading-position.toml");
    let file = scenario_file::load_path(&path).expect("the file loads");
    for profile in [F405_LEAN, H743_FULL] {
        let what = format!("{} run 0", profile.name);
        let mut sim = file.build_with_params(profile, 0, &[]).expect("builds");
        let mut checker = Checker::new(&file);
        let (mut corrected, mut contained) = (0_u32, 0_u32);
        loop {
            let r = sim.step();
            if r.t >= file.end() {
                break;
            }
            checker.add(&r);
            for e in r.core.as_ref().expect("core part").events.iter() {
                match e.kind {
                    EventKind::HeadingCorrected { .. } => corrected += 1,
                    EventKind::HeadingContained => contained += 1,
                    _ => {}
                }
            }
        }
        let verdict = checker.finish();
        assert_eq!(corrected, 1, "{what}: corrections");
        assert_eq!(contained, 0, "{what}: containment");
        assert!(!sim.core().estimator().heading_contained(), "{what}");
        assert!(verdict.passed(), "{what}: {:?}", verdict.first_problem());
    }
}
