//! The [`SimulationWorker`] drives one physics instance.

use anyhow::{Context, anyhow, bail};
use bytemuck::cast_slice;
use rayon::prelude::*;

use super::{car_state::CarState, prepared::PreparedTrack, types::PlayerController};
use crate::{
    data_reader::{Detector, assets},
    physics::{BackendSnapshot, PhysicsBackend},
};

/// Upper bound on `car_id`, since ids are used to directly index a dense
/// `Vec`. Far beyond any realistic simultaneous-car count; exists only to
/// stop a stray huge id from forcing a huge allocation.
const MAX_CAR_ID: u32 = 1 << 16;

/// Per-car state tracked on the Rust side.
#[derive(Clone)]
struct Car {
    controls: PlayerController,
}

/// An immutable save point for a complete worker, including all cars and inputs.
///
/// Reuse it to try different inputs after a common prefix. A snapshot owns
/// one copy of the physics heap (at least 16 MiB). Share it by reference across
/// threads and call [`Self::spawn`] once per thread.
pub struct SimulationSnapshot {
    physics: BackendSnapshot,
    cars: Vec<Option<Car>>,
    state_buffer_ptr: i32,
    prepared: PreparedTrack,
}

impl SimulationSnapshot {
    /// Start an independent worker at exactly this tick. It shares the
    /// prepared track and owns a private physics heap. No init is needed.
    pub fn spawn(&self) -> anyhow::Result<SimulationWorker> {
        let physics = self.physics.spawn()?;
        Ok(SimulationWorker {
            physics,
            cars: self.cars.clone(),
            state_buffer_ptr: self.state_buffer_ptr,
            prepared: self.prepared.clone(),
            initialized: true,
        })
    }

    /// Evaluate input candidates independently from this exact save point.
    /// Results follow input order. At most `max_workers` private physics heaps
    /// are used. Each worker handles a chunk and rewinds between candidates.
    ///
    /// Use 1 for sequential evaluation. For repeated tiny batches, reuse
    /// a worker directly with [`SimulationWorker::restore`] to avoid spawning.
    pub fn evaluate<T: Sync, R: Send>(
        &self,
        inputs: &[T],
        max_workers: usize,
        run: impl Fn(&mut SimulationWorker, &T) -> anyhow::Result<R> + Sync,
    ) -> anyhow::Result<Vec<R>> {
        if max_workers == 0 {
            bail!("max_workers must be positive");
        }
        if inputs.is_empty() {
            return Ok(Vec::new());
        }
        let workers = max_workers.min(rayon::current_num_threads());
        let chunks = inputs.par_chunks(inputs.len().div_ceil(workers));
        let results: Vec<Vec<R>> = chunks
            .map(|chunk| -> anyhow::Result<_> {
                let mut worker = self.spawn()?;
                let mut results = Vec::with_capacity(chunk.len());
                for (i, input) in chunk.iter().enumerate() {
                    if i != 0 {
                        worker.restore(self)?;
                    }
                    results.push(run(&mut worker, input)?);
                }
                Ok(results)
            })
            .collect::<anyhow::Result<_>>()?;
        Ok(results.into_iter().flatten().collect())
    }

    /// Size in bytes of the saved physics heap, excluding Rust metadata.
    pub fn heap_bytes(&self) -> usize {
        self.physics.byte_len()
    }
}

/// Drives one physics instance for one or more cars on a single track.
///
/// # Lifecycle
///
/// ```text
/// PreparedTrack::from_export_string(export_str)?
///     │
///     ▼
/// SimulationWorker::new(physics, prepared)?   // allocates the state buffer
///     │
///     ▼
/// worker.init()?                               // uploads part configs
///     │
///     ▼
/// worker.create_car(id)?                       // repeat per car
///     │
///     ▼
/// loop {
///     worker.set_car_controls(id, controls)?
///     let state = worker.update_car(id)?
/// }
/// ```
///
/// # Multiple workers
///
/// With Wasmtime, reuse the compiled module via `PolyTrackPhysics::from_module`
/// to avoid repeated JIT compilation. To start multiple workers at the same
/// tick on either backend, use [`SimulationSnapshot::spawn`].
pub struct SimulationWorker {
    physics: PhysicsBackend,
    /// Dense, id-indexed car storage: `cars[id]` is `Some` iff a car with
    /// that id currently exists. Car ids are small caller-chosen integers
    /// (see `MAX_CAR_ID`), so direct indexing gives O(1) lookups in
    /// `set_car_controls`/`update_car` instead of the linear scan a
    /// `Vec<Car>` + `.find()` would need on every tick.
    cars: Vec<Option<Car>>,
    /// The official worker allocates one shared 227-byte output buffer as soon
    /// as the WASM runtime is ready, before processing its Init message.
    state_buffer_ptr: i32,
    /// Prepared track data shared across all cars on this worker.
    prepared: PreparedTrack,
    initialized: bool,
}

impl SimulationWorker {
    /// Allocate the official worker's shared state buffer and return a new worker.
    ///
    /// Does **not** call [`init`] - that must be called separately before
    /// creating any cars, so that callers can choose when to pay the
    /// initialisation cost.
    ///
    /// # Errors
    /// Propagates allocation errors from the physics backend.
    ///
    /// [`init`]: Self::init
    pub fn new(
        physics: impl Into<PhysicsBackend>,
        prepared: PreparedTrack,
    ) -> anyhow::Result<Self> {
        let mut physics = physics.into();
        let state_buffer_ptr = physics.allocate_state()?;

        Ok(Self {
            physics,
            cars: Vec::new(),
            state_buffer_ptr,
            prepared,
            initialized: false,
        })
    }

    /// Upload collision geometry and detector settings to the physics engine.
    ///
    /// Iterates **every known asset part type** exactly once, matching the
    /// original game's initialisation order and coverage.  Part types not
    /// present on the current track are also registered because the physics
    /// engine expects the full catalogue.
    ///
    /// Must be called exactly once after [`new`], before any cars are created.
    ///
    /// [`new`]: Self::new
    pub fn init(&mut self) -> anyhow::Result<()> {
        if self.initialized {
            bail!("worker already initialized");
        }
        #[cfg(polysim_decomp)]
        if let Some(sim) = self.physics.decomp() {
            sim.init()?;
            self.initialized = true;
            return Ok(());
        }
        let asset_data = assets();

        let verts_ptr = self
            .physics
            .alloc_bytes(cast_slice(&asset_data.car_collision_vertices))
            .context("allocate car collision vertices")?;

        self.physics.init_car_collision_shape((
            asset_data.car_mass_offset,
            verts_ptr,
            asset_data.car_collision_vertices.len() as i32,
        ))?;
        self.physics.free_wasm(verts_ptr)?;

        for part_data in &asset_data.track_parts {
            let part_verts_ptr = self
                .physics
                .alloc_bytes(cast_slice(&part_data.vertices))
                .context("allocate part vertices")?;

            let det_default = Detector::default();
            let det = part_data.detector.as_ref().unwrap_or(&det_default);
            let start_offset = part_data.start_offset.unwrap_or([0.0; 3]);

            self.physics.add_track_part_config((
                part_data.id as i32,
                part_verts_ptr,
                part_data.vertices.len() as i32,
                det.detector_type,
                det.center[0],
                det.center[1],
                det.center[2],
                det.size[0],
                det.size[1],
                det.size[2],
                part_data.start_offset.is_some() as i32,
                start_offset[0],
                start_offset[1],
                start_offset[2],
            ))?;

            self.physics.free_wasm(part_verts_ptr)?;
        }

        self.initialized = true;
        Ok(())
    }

    /// Save the full simulation at a tick boundary. With Wasmtime, use
    /// the original 0.6.2/0.6.3 module loaded via `PolyTrackPhysics::from_file`
    /// or `PolyTrackPhysics::from_bytes`. Native workers and workers spawned
    /// from snapshots support this directly.
    pub fn snapshot(&mut self) -> anyhow::Result<SimulationSnapshot> {
        if !self.initialized {
            bail!("call init before snapshot");
        }
        Ok(SimulationSnapshot {
            physics: self.physics.snapshot()?,
            cars: self.cars.clone(),
            state_buffer_ptr: self.state_buffer_ptr,
            prepared: self.prepared.clone(),
        })
    }

    /// Restore all cars, controls and the track from a snapshot taken on
    /// the same backend. Wasmtime workers must share the compiled module.
    /// This also rolls back any car creation or deletion since the save.
    pub fn restore(&mut self, saved: &SimulationSnapshot) -> anyhow::Result<()> {
        self.physics.restore(&saved.physics)?;
        self.cars.clone_from(&saved.cars);
        self.state_buffer_ptr = saved.state_buffer_ptr;
        self.prepared = saved.prepared.clone();
        self.initialized = true;
        Ok(())
    }

    /// Spawn a new car in the simulation at the track's start position.
    ///
    /// `car_id` must be unique among all cars currently in this worker and
    /// below `MAX_CAR_ID` (car ids directly index internal storage).
    /// Output is read from the same shared buffer as the official worker and
    /// deserialised before the next update can overwrite it.
    pub fn create_car(&mut self, car_id: u32) -> anyhow::Result<()> {
        if !self.initialized {
            bail!("call init before create_car");
        }
        let idx = self.car_index(car_id)?;
        if matches!(self.cars.get(idx), Some(Some(_))) {
            bail!("car {car_id} already exists");
        }

        self.spawn_car_model(car_id)
            .with_context(|| format!("spawn car model for car {car_id}"))?;

        if idx >= self.cars.len() {
            self.cars.resize_with(idx + 1, || None);
        }
        self.cars[idx] = Some(Car {
            controls: PlayerController::default(),
        });
        Ok(())
    }

    /// Remove a car from the simulation and release its physics resources.
    pub fn delete_car(&mut self, car_id: u32) -> anyhow::Result<()> {
        self.car_mut(car_id)?;
        self.physics.delete_car_model(car_id as i32)?;
        self.cars[car_id as usize] = None;
        Ok(())
    }

    /// Delete and recreate one car, resetting its controls. This uses
    /// the browser's normal allocation order. To replay a whole worker
    /// from an identical starting state, use [`Self::restore`].
    pub fn reset_car(&mut self, car_id: u32) -> anyhow::Result<()> {
        self.delete_car(car_id)?;
        self.create_car(car_id)
    }

    /// Create the physics model at the track's start position.
    fn spawn_car_model(&mut self, car_id: u32) -> anyhow::Result<()> {
        #[cfg(polysim_decomp)]
        if let Some(sim) = self.physics.decomp() {
            let track = &self.prepared.data;
            return sim.spawn(
                car_id,
                &track.mountain.vertices,
                &track.mountain.offset,
                &track.track_bytes,
                &track.start.position,
                &track.start.quaternion,
            );
        }
        // Match simulation_worker.bundle.js exactly: mountain and track are
        // allocated immediately before createCarModel and freed immediately
        // afterwards. Allocation order can affect Bullet's internal pointer-
        // keyed containers, so persistent buffers are not equivalent here.
        let mountain_ptr = self
            .physics
            .alloc_bytes(cast_slice(&self.prepared.data.mountain.vertices))
            .context("allocate mountain vertex buffer")?;
        let track_ptr = match self.physics.alloc_bytes(&self.prepared.data.track_bytes) {
            Ok(ptr) => ptr,
            Err(err) => {
                let _ = self.physics.free_wasm(mountain_ptr);
                return Err(err).context("allocate track data");
            }
        };

        let s = &self.prepared.data.start;
        let result = self.physics.create_car_model((
            car_id as i32,
            mountain_ptr,
            self.prepared.data.mountain.vertices.len() as i32,
            self.prepared.data.mountain.offset[0],
            self.prepared.data.mountain.offset[1],
            self.prepared.data.mountain.offset[2],
            track_ptr,
            (self.prepared.data.track_bytes.len() / 19) as i32,
            s.position[0],
            s.position[1],
            s.position[2],
            s.quaternion[0],
            s.quaternion[1],
            s.quaternion[2],
            s.quaternion[3],
        ));

        // Preserve the browser worker's successful-path free order. Also try
        // to release both temporary buffers if model creation reports an error.
        let free_mountain = self.physics.free_wasm(mountain_ptr);
        let free_track = self.physics.free_wasm(track_ptr);
        result?;
        free_mountain?;
        free_track?;
        Ok(())
    }

    /// Validate `car_id` and return its index into `cars`.
    fn car_index(&self, car_id: u32) -> anyhow::Result<usize> {
        if car_id >= MAX_CAR_ID {
            bail!("car id {car_id} exceeds maximum of {MAX_CAR_ID}");
        }
        Ok(car_id as usize)
    }

    /// Replace the input state for `car_id`.
    ///
    /// The new controls take effect on the next call to [`update_car`].
    ///
    /// [`update_car`]: Self::update_car
    pub fn set_car_controls(
        &mut self,
        car_id: u32,
        controls: PlayerController,
    ) -> anyhow::Result<()> {
        self.car_mut(car_id)?.controls = controls;
        Ok(())
    }

    /// Advance the physics simulation by one tick for `car_id` and return the
    /// resulting [`CarState`].
    ///
    /// The result is deserialised from the official worker's shared buffer
    /// before a later car update can overwrite it.
    pub fn update_car(&mut self, car_id: u32) -> anyhow::Result<CarState> {
        self.advance_car(car_id, 1)
    }

    /// Hold the current inputs for exactly `ticks` physics steps and
    /// decode only the final state. Every physics step still executes, even
    /// past the finish. Use [`Self::update_car`] for intermediate events.
    /// Returns an error without stepping if `ticks` is zero.
    pub fn advance_car(&mut self, car_id: u32, ticks: u32) -> anyhow::Result<CarState> {
        if ticks == 0 {
            bail!("ticks must be positive");
        }
        self.step(car_id, ticks)?;
        let raw = self
            .physics
            .wasm_slice(self.state_buffer_ptr, 227)
            .context("read car state buffer")?;

        CarState::deserialize(
            &raw[4..],
            self.prepared.data.max_checkpoint,
            &self.prepared.data.checkpoint_positions,
            &self.prepared.data.finish_positions,
        )
        .context("deserialize car state")
    }

    /// Advance one tick and return the exact 227 bytes emitted by the
    /// original physics module (including its four-byte car-id header).
    ///
    /// This is primarily useful for differential testing against the browser
    /// worker and for byte-exact replay validation. Prefer [`Self::update_car`] when
    /// the parsed [`CarState`] is sufficient.
    pub fn update_car_raw(&mut self, car_id: u32) -> anyhow::Result<[u8; 227]> {
        self.step(car_id, 1)?;
        let raw = self
            .physics
            .wasm_slice(self.state_buffer_ptr, 227)
            .context("read car state buffer")?;
        Ok(raw.try_into().expect("slice length is fixed at 227 bytes"))
    }

    fn step(&mut self, car_id: u32, ticks: u32) -> anyhow::Result<()> {
        let c = self.car_mut(car_id)?.controls;
        let args = (
            car_id as i32,
            c.up as i32,
            c.right as i32,
            c.down as i32,
            c.left as i32,
            c.reset as i32,
            self.state_buffer_ptr,
        );
        self.physics.update_car_model(args, ticks)
    }

    /// Run the physics engine's built-in determinism self-test.
    ///
    /// Returns `true` if the test passes.  Should be called once after
    /// [`init`] to verify that the physics module is operating deterministically
    /// on this platform.
    ///
    /// [`init`]: Self::init
    pub fn determinism_test(&mut self) -> anyhow::Result<bool> {
        Ok(self.physics.test_determinism()? != 0)
    }

    /// Return a mutable reference to the car with `car_id`, or an error.
    ///
    /// O(1): car ids directly index `cars`, so this is a bounds check plus an
    /// array access rather than the linear scan a `Vec<Car>` + `.find()`
    /// would require.
    fn car_mut(&mut self, car_id: u32) -> anyhow::Result<&mut Car> {
        self.cars
            .get_mut(car_id as usize)
            .and_then(Option::as_mut)
            .ok_or_else(|| anyhow!("car {car_id} not found"))
    }
}

/// Include hidden solver state, BVH counters and scratch memory in the comparison.
/// Rewind to a warm start before the second pass to exercise cache invalidation.
#[cfg(all(test, feature = "native", feature = "wasmtime-backend"))]
#[test]
#[ignore = "requires the original physics.wasm"]
fn collision_heaps_match_original() -> anyhow::Result<()> {
    use crate::physics::{NativePhysics, PolyTrackPhysics, create_engine};
    let engine = create_engine();
    let (_, module) = PolyTrackPhysics::from_file(&engine, env!("POLYSIM_BUILD_WASM"))?;
    for (name, code, ticks) in [
        (
            "summer",
            include_str!("../../examples/summer1.txt"),
            [1784, 3000, 14500],
        ),
        (
            "winter",
            include_str!("../../examples/winter-sprint.txt"),
            [1978, 3622, 3623],
        ),
        (
            "desert",
            include_str!("../../examples/desert-ridge.txt"),
            [1315, 10000, 14000],
        ),
        (
            "bank",
            include_str!("../../examples/high-bank.txt"),
            [3255, 3617, 4000],
        ),
        (
            "ramp",
            include_str!("../../examples/ramp-gap.txt"),
            [4848, 4849, 5989],
        ),
    ] {
        let track = PreparedTrack::from_export_string(code.trim())?;
        let original = PolyTrackPhysics::from_module(&engine, &module)?;
        let mut expected = SimulationWorker::new(original, track.clone())?;
        let mut actual = SimulationWorker::new(NativePhysics::new()?, track)?;
        for w in [&mut expected, &mut actual] {
            w.init()?;
            w.create_car(0)?;
            w.set_car_controls(
                0,
                PlayerController {
                    up: true,
                    ..Default::default()
                },
            )?;
            w.advance_car(0, 100)?;
        }
        let save = actual.snapshot()?;
        let mut previous = 100;
        for tick in ticks {
            expected.advance_car(0, tick - previous)?;
            actual.advance_car(0, tick - previous)?;
            let len = actual.snapshot()?.heap_bytes();
            assert!(
                expected.physics.wasm_slice(0, len + 1).is_err(),
                "heap size differs"
            );
            let reference = expected.physics.wasm_slice(0, len)?;
            let result = actual.physics.wasm_slice(0, len)?;
            if reference != result {
                let i = reference
                    .iter()
                    .zip(result)
                    .position(|(a, b)| a != b)
                    .unwrap();
                bail!(
                    "{name} tick {tick}, heap offset {i}, WASM {:#04x}, Rust {:#04x}",
                    reference[i],
                    result[i]
                );
            }
            previous = tick;
        }
        actual.restore(&save)?;
        actual.advance_car(0, previous - 100)?;
        let len = actual.snapshot()?.heap_bytes();
        assert!(
            expected.physics.wasm_slice(0, len)? == actual.physics.wasm_slice(0, len)?,
            "{name} after rewind"
        );
    }
    Ok(())
}
