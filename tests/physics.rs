//! Run with `cargo test --test physics -- --ignored` after supplying physics.wasm.
//! Reference streams are generated with the 0.6.3 JavaScript worker. Keep only
//! digests in the repository so no game binaries are distributed with the tests.

use polysim::{
    physics::{PolyTrackPhysics, create_engine},
    simulation::{PlayerController, PreparedTrack, SimulationWorker},
};
use sha2::{Digest, Sha256};

fn worker() -> anyhow::Result<SimulationWorker> {
    let engine = create_engine();
    let (physics, _) = PolyTrackPhysics::from_file(&engine, "physics.wasm")?;
    let track = PreparedTrack::from_export_string(include_str!("../examples/summer1.txt").trim())?;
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
#[ignore = "requires the original physics.wasm"]
fn summer1_worker_traces() -> anyhow::Result<()> {
    let mut w = worker()?;
    let start = w.snapshot()?;
    let mut hash = Sha256::new();
    w.set_car_controls(0, controls(0))?;
    for i in 0..14500 {
        hash.update(w.update_car_raw(0)?);
        if i == 999 {
            assert_eq!(
                format!("{:x}", hash.clone().finalize()),
                "46c63ab88dbe4112ff586d96fe4634b418429f55433601cd327682bb5c18e593"
            );
        }
    }
    assert_eq!(
        format!("{:x}", hash.finalize_reset()),
        "d03399ea88b4c8f5ad1d5a4d4e1cdba0df2b977189b137a1666b206a336660dd"
    );

    w.restore(&start)?;
    for i in 0..10000 {
        if i == 6500 {
            w.reset_car(0)?;
        }
        w.set_car_controls(0, controls(i))?;
        hash.update(w.update_car_raw(0)?);
    }
    assert_eq!(
        format!("{:x}", hash.finalize()),
        "52a671b3223f84d5da8de2c23425230a5e6b09a05e329ff15c6f438b95760440"
    );
    Ok(())
}

#[test]
#[ignore = "requires the original physics.wasm"]
fn replay_after_collisions_restores_all_cars_and_controls() -> anyhow::Result<()> {
    let mut w = worker()?;
    assert!(w.delete_car(3).is_err());
    assert!(w.advance_car(0, 0).is_err());
    w.create_car(7)?;
    w.set_car_controls(0, controls(0))?;
    w.set_car_controls(7, controls(1300))?;
    let mut hash = Sha256::new();
    for _ in 0..2500 {
        hash.update(w.update_car_raw(0)?);
        hash.update(w.update_car_raw(7)?);
    }
    let point = w.snapshot()?;
    let mut sibling = point.spawn()?;
    let mut expected = Vec::new();
    for _ in 0..500 {
        let pair = (w.update_car_raw(0)?, w.update_car_raw(7)?);
        hash.update(pair.0);
        hash.update(pair.1);
        expected.push(pair);
    }
    assert_eq!(
        format!("{:x}", hash.finalize()),
        "f7a2d9d9cbfd101ddb9acd705526a3208b87dd865a7749984e1e71eabc10dd2c"
    );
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

#[test]
#[ignore = "requires the original physics.wasm"]
fn snapshots_require_verified_module() -> anyhow::Result<()> {
    let mut w = worker()?;
    let point = w.snapshot()?;
    let mut bytes = std::fs::read("physics.wasm")?;
    // An otherwise valid module with an extra empty custom section.
    bytes.extend_from_slice(&[0, 1, 0]);
    let (other, _) = PolyTrackPhysics::from_bytes(&create_engine(), &bytes)?;
    let track = PreparedTrack::from_export_string(include_str!("../examples/summer1.txt").trim())?;
    let mut other = SimulationWorker::new(other, track)?;
    other.init()?;
    assert!(other.snapshot().is_err());
    assert!(other.restore(&point).is_err());
    Ok(())
}

#[test]
#[ignore = "requires the original physics.wasm"]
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
#[ignore = "requires the original physics.wasm"]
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
