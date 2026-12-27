//! Run with `cargo test --locked --test physics` using the default native backend.
//! Reference streams are generated with the 0.6.3 JavaScript worker. Keep only
//! digests in the repository so no game binaries are distributed with the tests.

use polysim::{
    physics::PolyTrackPhysics,
    simulation::{PlayerController, PreparedTrack, SimulationWorker},
};
use traces::Trace;

#[path = "support/traces.rs"]
mod traces;

const MULTI_DIGEST: &str = "f7a2d9d9cbfd101ddb9acd705526a3208b87dd865a7749984e1e71eabc10dd2c";

fn worker() -> anyhow::Result<SimulationWorker> {
    on_track(include_str!("../examples/summer1.txt"))
}

fn on_track(code: &str) -> anyhow::Result<SimulationWorker> {
    #[cfg(feature = "native")]
    let physics = PolyTrackPhysics::native()?;
    #[cfg(not(feature = "native"))]
    let (physics, _) = PolyTrackPhysics::from_file(
        &polysim::physics::create_engine(),
        env!("POLYSIM_BUILD_WASM"),
    )?;
    let track = PreparedTrack::from_export_string(code.trim())?;
    let mut w = SimulationWorker::new(physics, track)?;
    assert!(w.create_car(0).is_err());
    assert!(w.snapshot().is_err());
    w.init()?;
    assert!(w.init().is_err());
    w.create_car(0)?;
    Ok(w)
}

fn controls(i: u32) -> PlayerController {
    PlayerController {
        up: !(3900..4500).contains(&i),
        right: (1200..1600).contains(&i),
        down: (3900..4500).contains(&i),
        left: (2500..3300).contains(&i),
        reset: i == 5100,
    }
}

#[test]
#[cfg_attr(not(feature = "native"), ignore = "requires the original physics.wasm")]
fn summer1_worker_traces() -> anyhow::Result<()> {
    let mut w = worker()?;
    let start = w.snapshot()?;
    check_long(&mut w)?;
    w.restore(&start)?;
    check_mixed(&mut w)
}

fn check_long(w: &mut SimulationWorker) -> anyhow::Result<()> {
    let mut trace = Trace::new("long")?;
    w.set_car_controls(0, controls(0))?;
    for i in 0..14500 {
        trace.push(w.update_car_raw(0)?);
        if i == 999 {
            assert_eq!(
                trace.digest(),
                "46c63ab88dbe4112ff586d96fe4634b418429f55433601cd327682bb5c18e593"
            );
        }
    }
    assert_eq!(
        trace.finish(),
        "d03399ea88b4c8f5ad1d5a4d4e1cdba0df2b977189b137a1666b206a336660dd"
    );

    Ok(())
}

fn check_mixed(w: &mut SimulationWorker) -> anyhow::Result<()> {
    let mut trace = Trace::new("mixed")?;
    for i in 0..10000 {
        if i == 6500 {
            w.reset_car(0)?;
        }
        w.set_car_controls(0, controls(i))?;
        trace.push(w.update_car_raw(0)?);
    }
    assert_eq!(
        trace.finish(),
        "52a671b3223f84d5da8de2c23425230a5e6b09a05e329ff15c6f438b95760440"
    );
    Ok(())
}

#[test]
#[cfg_attr(not(feature = "native"), ignore = "requires the original physics.wasm")]
fn replay_after_collisions_restores_all_cars_and_controls() -> anyhow::Result<()> {
    let mut w = worker()?;
    assert!(w.delete_car(3).is_err());
    assert!(w.advance_car(0, 0).is_err());
    w.create_car(7)?;
    w.set_car_controls(0, controls(0))?;
    w.set_car_controls(7, controls(1300))?;
    let mut trace = Trace::new("multi")?;
    for _ in 0..2500 {
        trace.push(w.update_car_raw(0)?);
        trace.push(w.update_car_raw(7)?);
    }
    let point = w.snapshot()?;
    let mut sibling = point.spawn()?;
    let mut expected = Vec::new();
    for _ in 0..500 {
        let pair = (w.update_car_raw(0)?, w.update_car_raw(7)?);
        trace.push(pair.0);
        trace.push(pair.1);
        expected.push(pair);
    }
    assert_eq!(trace.finish(), MULTI_DIGEST);
    w.delete_car(7)?;
    w.create_car(2)?;
    w.set_car_controls(0, controls(4000))?;
    w.restore(&point)?;
    assert!(w.update_car_raw(2).is_err());
    for (a, b) in expected {
        for sim in [&mut w, &mut sibling] {
            assert_eq!(a, sim.update_car_raw(0)?);
            assert_eq!(b, sim.update_car_raw(7)?);
        }
    }
    let second = sibling.snapshot()?;
    sibling.advance_car(0, 400)?;
    w.restore(&second)?;
    for _ in 0..400 {
        w.update_car(0)?;
    }
    assert_eq!(sibling.update_car_raw(0)?, w.update_car_raw(0)?);
    Ok(())
}

#[cfg(feature = "wasmtime-backend")]
#[test]
#[ignore = "requires the original physics.wasm"]
fn snapshots_require_verified_module() -> anyhow::Result<()> {
    let mut w = worker()?;
    let point = w.snapshot()?;
    let mut bytes = std::fs::read(env!("POLYSIM_BUILD_WASM"))?;
    // An otherwise valid module with an extra empty custom section.
    bytes.extend_from_slice(&[0, 1, 0]);
    let (other, _) = PolyTrackPhysics::from_bytes(&polysim::physics::create_engine(), &bytes)?;
    let track = PreparedTrack::from_export_string(include_str!("../examples/summer1.txt").trim())?;
    let mut other = SimulationWorker::new(other, track)?;
    other.init()?;
    assert!(other.snapshot().is_err());
    assert!(other.restore(&point).is_err());
    Ok(())
}

#[test]
#[cfg_attr(not(feature = "native"), ignore = "requires the original physics.wasm")]
fn batch_preserves_order_and_isolates_candidates() -> anyhow::Result<()> {
    let mut w = worker()?;
    w.set_car_controls(0, controls(0))?;
    w.advance_car(0, 1700)?;
    let point = w.snapshot()?;
    let candidates = [0, 1400, 4000, 0, 3000, 5100, 1400];
    let run = |sim: &mut SimulationWorker, i: &u32| {
        sim.set_car_controls(0, controls(*i))?;
        sim.advance_car(0, 300)?;
        sim.update_car_raw(0)
    };
    let serial = point.evaluate(&candidates, 1, run)?;
    let parallel = point.evaluate(&candidates, 3, run)?;
    assert_eq!(serial, parallel);
    assert_eq!(serial[0], serial[3]);
    assert_ne!(serial[0], serial[1]);
    assert!(point.evaluate(&[], 3, run)?.is_empty());
    assert!(point.evaluate(&candidates, 0, run).is_err());
    Ok(())
}

#[test]
#[cfg_attr(not(feature = "native"), ignore = "requires the original physics.wasm")]
fn restoring_a_smaller_heap_replaces_all_export_handles() -> anyhow::Result<()> {
    let mut w = worker()?;
    let smaller = w.snapshot()?;
    let expected = w.update_car_raw(0)?;
    w.create_car(1)?;
    let larger = w.snapshot()?;
    assert!(larger.heap_bytes() > smaller.heap_bytes());
    let expected_other = w.update_car_raw(1)?;
    w.restore(&smaller)?;
    assert_eq!(w.snapshot()?.heap_bytes(), smaller.heap_bytes());
    assert!(w.update_car_raw(1).is_err());
    assert_eq!(w.update_car_raw(0)?, expected);
    w.restore(&larger)?;
    assert_eq!(w.update_car_raw(1)?, expected_other);
    Ok(())
}

#[test]
#[cfg_attr(not(feature = "native"), ignore = "requires the original physics.wasm")]
fn seeded_inputs_and_respawns() -> anyhow::Result<()> {
    traces::check_summer(&mut worker()?)
}

#[test]
#[cfg_attr(not(feature = "native"), ignore = "requires the original physics.wasm")]
fn checkpoints_and_finish() -> anyhow::Result<()> {
    traces::check_sprint(&mut on_track(traces::SPRINT)?)
}

#[test]
#[cfg_attr(not(feature = "native"), ignore = "requires the original physics.wasm")]
fn desert_checkpoint_and_mountain_contacts() -> anyhow::Result<()> {
    traces::check_desert(&mut on_track(traces::DESERT)?)
}

#[test]
#[cfg_attr(not(feature = "native"), ignore = "requires the original physics.wasm")]
fn internal_determinism() -> anyhow::Result<()> {
    let mut sim = worker()?;
    assert!(sim.determinism_test()?);
    Ok(())
}

#[test]
#[cfg_attr(not(feature = "native"), ignore = "requires the original physics.wasm")]
fn winter_sprint_start_to_finish() -> anyhow::Result<()> {
    check_race(&mut on_track(traces::SPRINT)?)
}

fn check_race(w: &mut SimulationWorker) -> anyhow::Result<()> {
    let mut trace = Trace::new("race")?;
    w.set_car_controls(
        0,
        PlayerController {
            up: true,
            ..Default::default()
        },
    )?;
    for _ in 0..3623 {
        trace.push(w.update_car_raw(0)?);
    }
    assert_eq!(
        trace.finish(),
        "ff3a5c6fc5b6069ce2f66cb60a3776362768b1b3dc2b871036b2d2a5f27354cb"
    );
    w.reset_car(0)?;
    w.set_car_controls(
        0,
        PlayerController {
            up: true,
            ..Default::default()
        },
    )?;
    assert_eq!(w.advance_car(0, 3622)?.finish_frames, None);
    assert_eq!(w.update_car(0)?.finish_frames, Some(3623));
    Ok(())
}

#[test]
#[cfg_attr(not(feature = "native"), ignore = "requires the original physics.wasm")]
fn oblique_impact_on_banked_turn() -> anyhow::Result<()> {
    check_bank(&mut on_track(include_str!("../examples/high-bank.txt"))?)
}

fn check_bank(w: &mut SimulationWorker) -> anyhow::Result<()> {
    traces::check_forward(
        w,
        "bank",
        4_000,
        "d6ab0cd8d0119340cf0cb35d2c582137ef39f241035217818e9f21279c43251d",
    )?;
    let hit = w.advance_car(0, 3255)?;
    assert!(hit.collision_impulses.as_slice()[0] > 11_000.0);
    let rebound = w.advance_car(0, 3617 - 3255)?;
    let [None, None, None, Some(wheel)] = rebound.wheel_contacts else {
        panic!("expected only the last wheel to regain contact");
    };
    assert!(wheel.normal[0] > 0.29 && wheel.normal[2] > 0.33);
    Ok(())
}

#[test]
#[cfg_attr(not(feature = "native"), ignore = "requires the original physics.wasm")]
fn ramp_gap_and_downhill_landing() -> anyhow::Result<()> {
    check_ramp(&mut on_track(include_str!("../examples/ramp-gap.txt"))?)
}

fn check_ramp(w: &mut SimulationWorker) -> anyhow::Result<()> {
    traces::check_forward(
        w,
        "ramp",
        6_000,
        "5ec8bdfda4efb0dd58ec18a50616aa8a7fd9bc5f31278138a451a48770e1f348",
    )?;
    let airborne = w.advance_car(0, 4848)?;
    assert!(airborne.wheel_contacts.iter().all(Option::is_none));
    let landing = w.update_car(0)?;
    let [Some(left), Some(right), None, None] = landing.wheel_contacts else {
        panic!("expected a front-axle landing");
    };
    assert!(left.normal[2] < -0.25 && right.normal[2] < -0.25);
    assert_eq!(w.advance_car(0, 5989 - 4849)?.finish_frames, Some(5989));
    Ok(())
}

/// Four fresh attempts per course using distinct, reproducible input streams.
/// Each stream is also checked byte-for-byte if POLYSIM_REFERENCE_DIR is set.
#[test]
#[ignore = "one million car updates, generate optional raw files with --stress"]
fn collision_stress() -> anyhow::Result<()> {
    stress(on_track)
}

fn stress(factory: fn(&str) -> anyhow::Result<SimulationWorker>) -> anyhow::Result<()> {
    use sha2::{Digest, Sha256};
    let tracks = [
        include_str!("../examples/summer1.txt"),
        traces::SPRINT,
        traces::DESERT,
        include_str!("../examples/high-bank.txt"),
        include_str!("../examples/ramp-gap.txt"),
    ];
    let mut hash = Sha256::new();
    for i in 0..20 {
        let mut worker = factory(tracks[i % tracks.len()])?;
        let seed = 0x9e37_79b9_u32.wrapping_mul(i as u32 + 1);
        let digest = traces::drive_seeded(&mut worker, &format!("stress-{i}"), seed, 50_000)?;
        hash.update(digest.as_bytes());
    }
    // SHA-256 of the twenty lowercase hex digests in generation order.
    assert_eq!(
        format!("{:x}", hash.finalize()),
        "da000f636bec488d898b5896e8c141a3556594d429fbe1ae6581ab248590265b"
    );
    Ok(())
}

#[cfg(polysim_decomp)]
mod decomp {
    use super::*;
    use polysim::physics::DecompPhysics;

    fn make(code: &str) -> anyhow::Result<SimulationWorker> {
        let track = PreparedTrack::from_export_string(code.trim())?;
        let mut sim = SimulationWorker::new(DecompPhysics::new()?, track)?;
        assert!(sim.create_car(0).is_err());
        sim.init()?;
        assert!(sim.init().is_err());
        assert!(sim.snapshot().is_err());
        sim.create_car(0)?;
        assert!(sim.create_car(0).is_err());
        assert!(sim.delete_car(7).is_err());
        assert!(sim.advance_car(0, 0).is_err());
        Ok(sim)
    }

    #[test]
    fn original_traces() -> anyhow::Result<()> {
        let summer = include_str!("../examples/summer1.txt");
        check_long(&mut make(summer)?)?;
        check_mixed(&mut make(summer)?)?;
        let mut sim = make(summer)?;
        sim.create_car(7)?;
        sim.set_car_controls(0, controls(0))?;
        sim.set_car_controls(7, controls(1300))?;
        let mut trace = Trace::new("multi")?;
        for _ in 0..3000 {
            trace.push(sim.update_car_raw(0)?);
            trace.push(sim.update_car_raw(7)?);
        }
        assert_eq!(trace.finish(), MULTI_DIGEST);
        assert!(sim.determinism_test()?);
        traces::check_summer(&mut make(summer)?)?;
        traces::check_sprint(&mut make(traces::SPRINT)?)?;
        traces::check_desert(&mut make(traces::DESERT)?)?;
        check_race(&mut make(traces::SPRINT)?)?;
        check_bank(&mut make(include_str!("../examples/high-bank.txt"))?)?;
        check_ramp(&mut make(include_str!("../examples/ramp-gap.txt"))?)?;
        Ok(())
    }

    #[test]
    fn independent_callers_match_the_same_race() -> anyhow::Result<()> {
        let other = std::thread::spawn(|| check_race(&mut make(traces::SPRINT)?));
        let main = check_race(&mut make(traces::SPRINT)?);
        other.join().expect("second replay panicked")?;
        main
    }

    #[test]
    fn batched_steps_preserve_the_shared_tail() -> anyhow::Result<()> {
        let mut a = make(traces::SPRINT)?;
        let mut b = on_track(traces::SPRINT)?;
        for w in [&mut a, &mut b] {
            w.create_car(65535)?;
            w.set_car_controls(0, controls(0))?;
            w.set_car_controls(65535, controls(1300))?;
        }
        for (id, n) in [(0, 2200), (65535, 3400), (0, 1500), (65535, 321)] {
            a.advance_car(id, n)?;
            for _ in 0..n {
                b.update_car_raw(id)?;
            }
            assert_eq!(a.update_car_raw(id)?, b.update_car_raw(id)?);
        }
        Ok(())
    }

    #[test]
    #[ignore = "one million additional updates"]
    fn collision_stress() -> anyhow::Result<()> {
        stress(make)
    }
}
