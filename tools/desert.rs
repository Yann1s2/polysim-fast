// Diagnostic only, compare upstream and corrected mountain vertices.
// Use the unmodified upstream worker modules in this example so the
// parent can replace only the mountain data before spawning the car.
#![allow(dead_code)]
#[path = "../src/simulation/car_state.rs"]
mod car_state;
#[path = "fork_track.rs"]
mod fork_track;
#[path = "../src/simulation/prepared.rs"]
mod prepared;
#[path = "../src/simulation/track.rs"]
mod track;
#[path = "../src/simulation/types.rs"]
mod types;
#[path = "../src/simulation/worker.rs"]
mod worker;

use polysim::{
    data_reader,
    physics::{self, PolyTrackPhysics, create_engine},
};
use sha2::{Digest, Sha256};
fn main() -> anyhow::Result<()> {
    let engine = create_engine();
    let path = std::env::var_os("POLYSIM_WASM").unwrap();
    let module = wasmtime::Module::from_file(&engine, path)?;
    let code = include_str!("desert-ridge.txt").trim();
    let old = prepared::PreparedTrack::from_export_string(code)?;
    let mut corrected = old.clone();
    let mesh = fork_track::build_mountain_mesh(&track::decode_track(code)?);
    assert_eq!(old.mountain.offset, mesh.offset);
    assert_eq!(old.mountain.vertices.len(), mesh.vertices.len());
    let changed = old
        .mountain
        .vertices
        .iter()
        .zip(&mesh.vertices)
        .filter(|(a, b)| a.to_bits() != b.to_bits())
        .count();
    println!("Different coordinates = {changed}/{}", mesh.vertices.len());
    corrected.mountain.vertices = mesh.vertices;
    let worker = |prepared| -> anyhow::Result<_> {
        let mut sim = worker::SimulationWorker::new(
            PolyTrackPhysics::from_module(&engine, &module)?,
            prepared,
        )?;
        sim.init()?;
        sim.create_car(0)?;
        Ok(sim)
    };
    let mut old = worker(old)?;
    let mut corrected = worker(corrected)?;
    let mut a = Sha256::new();
    let mut b = Sha256::new();
    let mut first = true;
    for tick in 1..=14000 {
        let input = types::PlayerController {
            up: true,
            ..Default::default()
        };
        old.set_car_controls(0, input)?;
        corrected.set_car_controls(0, input)?;
        let aa = old.update_car_raw(0)?;
        let bb = corrected.update_car_raw(0)?;
        a.update(aa);
        b.update(bb);
        if first && aa != bb {
            let i = aa.iter().zip(&bb).position(|(x, y)| x != y).unwrap();
            println!(
                "First divergent tick (one-based) = {tick}, byte offset {i} (0x{:02x} vs 0x{:02x})",
                aa[i], bb[i]
            );
            first = false;
        }
    }
    println!(
        "upstream: {:x}\nchanged only vertices: {:x}",
        a.finalize(),
        b.finalize()
    );
    Ok(())
}
