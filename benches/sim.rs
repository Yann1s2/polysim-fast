use criterion::{BenchmarkId, Criterion, Throughput, criterion_group, criterion_main};
use polysim::{
    physics::{PolyTrackPhysics, create_engine, create_linker},
    simulation::{PlayerController, PreparedTrack, SimulationWorker},
};

// Summer 1
const TRACK: &str = include_str!("../examples/summer1.txt");
const WASM: &str = env!("POLYSIM_BUILD_WASM");

fn make_worker() -> SimulationWorker {
    let engine = create_engine();
    let (phys, _) = PolyTrackPhysics::from_file(&engine, WASM).unwrap();
    let prepared = PreparedTrack::from_export_string(TRACK.trim()).unwrap();
    let mut worker = SimulationWorker::new(phys, prepared).unwrap();
    worker.init().unwrap();
    worker
}

// How fast is one car for N frames
fn bench_single_car(c: &mut Criterion) {
    let mut group = c.benchmark_group("single_car");

    for frames in [100u32, 500, 1000, 5000] {
        group.throughput(Throughput::Elements(frames as u64));
        group.bench_with_input(
            BenchmarkId::from_parameter(frames),
            &frames,
            |b, &frames| {
                let mut worker = make_worker();
                worker.create_car(0).unwrap();
                b.iter(|| {
                    for frame in 0..frames {
                        worker
                            .set_car_controls(
                                0,
                                PlayerController {
                                    up: frame > 10,
                                    ..Default::default()
                                },
                            )
                            .unwrap();
                        worker.update_car(0).unwrap();
                    }
                    // Historical benchmark includes the cost of respawning.
                    worker.reset_car(0).unwrap();
                });
            },
        );
    }
    group.finish();
}

// How does throughput scale with number of simultaneous cars
fn bench_multi_car(c: &mut Criterion) {
    let mut group = c.benchmark_group("multi_car");
    const FRAMES: u32 = 500;

    for n_cars in [1usize, 2, 4, 8, 16] {
        // Throughput in total frames across all cars
        group.throughput(Throughput::Elements(n_cars as u64 * FRAMES as u64));
        group.bench_with_input(
            BenchmarkId::from_parameter(n_cars),
            &n_cars,
            |b, &n_cars| {
                let mut worker = make_worker();
                for id in 0..n_cars as u32 {
                    worker.create_car(id).unwrap();
                }

                b.iter(|| {
                    for frame in 0..FRAMES {
                        for id in 0..n_cars as u32 {
                            worker
                                .set_car_controls(
                                    id,
                                    PlayerController {
                                        up: frame > 10,
                                        ..Default::default()
                                    },
                                )
                                .unwrap();
                            worker.update_car(id).unwrap();
                        }
                    }
                    // Include the cost of respawning all cars.
                    for id in 0..n_cars as u32 {
                        worker.reset_car(id).unwrap();
                    }
                });
            },
        );
    }
    group.finish();
}

// Cost of create_car + delete_car vs. reset_car - matters if you're
// resetting frequently (brute-force search, TAS tooling).
fn bench_car_lifecycle(c: &mut Criterion) {
    let mut group = c.benchmark_group("car_lifecycle");

    group.bench_function("create_delete", |b| {
        let mut worker = make_worker();
        b.iter(|| {
            worker.create_car(0).unwrap();
            worker.delete_car(0).unwrap();
        });
    });

    group.bench_function("reset", |b| {
        let mut worker = make_worker();
        worker.create_car(0).unwrap();
        b.iter(|| {
            worker.reset_car(0).unwrap();
        });
    });

    group.finish();
}

// Cost of PreparedTrack::from_export_string - should be done once
fn bench_track_decode(c: &mut Criterion) {
    c.bench_function("track_decode", |b| {
        b.iter(|| PreparedTrack::from_export_string(TRACK.trim()).unwrap());
    });
}

// Cost of spawning a worker: a fresh Linker per instance (from_module) vs.
// one Linker shared across every instantiation (from_module_with_linker).
// Matters if you spawn many short-lived workers, e.g. one per branch of a
// parallel search.
fn bench_worker_spawn(c: &mut Criterion) {
    let mut group = c.benchmark_group("worker_spawn");
    let engine = create_engine();
    let (_phys, module) = PolyTrackPhysics::from_file(&engine, WASM).unwrap();

    group.bench_function("fresh_linker_per_instance", |b| {
        b.iter(|| {
            PolyTrackPhysics::from_module(&engine, &module).unwrap();
        });
    });

    group.bench_function("shared_linker", |b| {
        let linker = create_linker(&engine).unwrap();
        b.iter(|| {
            PolyTrackPhysics::from_module_with_linker(&engine, &module, &linker).unwrap();
        });
    });

    group.finish();
}

fn bench_search(c: &mut Criterion) {
    use std::hint::black_box;
    let mut sim = make_worker();
    sim.create_car(0).unwrap();
    let forward = PlayerController {
        up: true,
        ..Default::default()
    };
    let turn = PlayerController {
        right: true,
        ..forward
    };
    sim.set_car_controls(0, forward).unwrap();
    sim.advance_car(0, 2000).unwrap();
    let saved = sim.snapshot().unwrap();

    let mut group = c.benchmark_group("search");
    group.sample_size(10);
    // Compare the cost of one more candidate after a common 2,000-tick
    // prefix. The shared prefix and snapshot are paid once outside timing.
    group.bench_function("replay", |b| {
        b.iter(|| {
            sim.reset_car(0).unwrap();
            sim.set_car_controls(0, forward).unwrap();
            sim.advance_car(0, 2000).unwrap();
            sim.set_car_controls(0, turn).unwrap();
            black_box(sim.advance_car(0, 250).unwrap());
        })
    });
    group.bench_function("restore", |b| {
        b.iter(|| {
            sim.restore(&saved).unwrap();
            sim.set_car_controls(0, turn).unwrap();
            black_box(sim.advance_car(0, 250).unwrap());
        })
    });
    for workers in [1usize, 4] {
        group.bench_with_input(BenchmarkId::new("batch16", workers), &workers, |b, &n| {
            b.iter(|| {
                saved
                    .evaluate(&[turn; 16], n, |worker, &input| {
                        worker.set_car_controls(0, input)?;
                        worker.advance_car(0, 250)
                    })
                    .unwrap()
            });
        });
    }
    group.finish();
}

fn bench_costs(c: &mut Criterion) {
    use std::{
        hint::black_box,
        time::{Duration, Instant},
    };
    let prep = PreparedTrack::from_export_string(TRACK.trim()).unwrap();
    c.bench_function("track_clone", |b| b.iter(|| black_box(prep.clone())));
    c.bench_function("asset_decode", |b| {
        b.iter(|| polysim::data_reader::load_assets(polysim::data_reader::SIM_DATA))
    });
    let mut worker = make_worker();
    worker.create_car(0).unwrap();
    let forward = PlayerController {
        up: true,
        ..Default::default()
    };
    // Keep reset out of the stopwatch. Both modes execute exactly 1,000
    // physics ticks, varying only how often Rust reads the result.
    for batched in [false, true] {
        let label = if batched { "batch_1000" } else { "steps_1000" };
        c.bench_function(label, |b| {
            b.iter_custom(|iterations| {
                let mut elapsed = Duration::ZERO;
                for _ in 0..iterations {
                    worker.reset_car(0).unwrap();
                    worker.set_car_controls(0, forward).unwrap();
                    let start = Instant::now();
                    if batched {
                        black_box(worker.advance_car(0, 1000).unwrap());
                    } else {
                        for _ in 0..1000 {
                            black_box(worker.update_car(0).unwrap());
                        }
                    }
                    elapsed += start.elapsed();
                }
                elapsed
            })
        });
    }
}

criterion_group!(
    benches,
    bench_single_car,
    bench_multi_car,
    bench_car_lifecycle,
    bench_track_decode,
    bench_worker_spawn,
    bench_costs,
    bench_search,
);
criterion_main!(benches);
