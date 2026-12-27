//! Track data shared by both physics backends.
//!
//! Build a [`PreparedTrack`] once from a track export string, then hand it to
//! as many [`SimulationWorker`]s as needed - e.g. one per AI agent, or one for
//! replay alongside one for live simulation.  All expensive one-time work
//! (track decoding, mountain mesh generation, checkpoint map construction) is
//! done here, not in the worker.
//!
//! [`SimulationWorker`]: super::worker::SimulationWorker

use std::sync::{Arc, LazyLock};

use anyhow::anyhow;
use polytrack_codes::v6::{Block, TrackInfo};

use super::{
    track::{MountainMesh, build_mountain_mesh, decode_track, pack_track_data},
    types::{FINISH_LINE_IDS, PART_SIZE, StartTransform, face_rotation},
};
use crate::data_reader::assets;

// The asset catalogue is immutable and track codes store one-byte part IDs.
// Build this small lookup once, independent of the number of tracks or workers.
static START_OFFSETS: LazyLock<[Option<[f32; 3]>; 256]> = LazyLock::new(|| {
    let mut offsets = [None; 256];
    for part in &assets().track_parts {
        if let Ok(id) = u8::try_from(part.id) {
            offsets[id as usize] = part.start_offset;
        }
    }
    offsets
});

/// Track data prepared once before creating any physics instances.
///
/// Construct with [`PreparedTrack::from_export_string`] and pass to
/// [`SimulationWorker::new`]. Cloning this handle shares the immutable buffers
/// with other workers in constant time, including across threads.
///
/// [`SimulationWorker::new`]: super::worker::SimulationWorker::new
#[derive(Debug, Clone)]
pub struct PreparedTrack {
    pub(super) data: Arc<TrackData>,
}

#[derive(Debug)]
pub(super) struct TrackData {
    /// Packed track data in the 19-byte block format used by both backends.
    pub(super) track_bytes: Vec<u8>,
    /// Procedurally generated mountain collision mesh.
    pub(super) mountain: MountainMesh,
    /// Car spawn pose at the start of the race.
    pub(super) start: StartTransform,
    /// Highest checkpoint index present on the track.
    /// Zero may indicate either no checkpoints or a single checkpoint at index 0.
    pub(super) max_checkpoint: u16,
    /// O(1) direct-index lookup: checkpoint index → world-space block centre.
    /// Built once; used every physics tick to resolve `next_checkpoint_position`.
    ///
    /// Checkpoint indices are dense small integers (`0..=max_checkpoint`), so
    /// a `Vec` indexed directly by checkpoint number avoids hashing on the
    /// hottest per-frame lookup in the crate. `None` means no block declared
    /// that checkpoint index (shouldn't happen for a valid track, but kept
    /// optional to mirror the old map's fallibility).
    pub(super) checkpoint_positions: Vec<Option<[f32; 3]>>,
    /// World-space positions of every finish-line block.
    /// Used to find the nearest finish-line block when `is_finishline_cp` is true.
    pub(super) finish_positions: Vec<[f32; 3]>,
}

impl PreparedTrack {
    /// Decode and prepare all static track data from a PolyTrack v5 or v6 export
    /// string.
    ///
    /// # Errors
    /// Returns an error if the export string is invalid or the track has no
    /// start position.
    pub fn from_export_string(export_string: &str) -> anyhow::Result<Self> {
        let track_info = decode_track(export_string)?;

        let max_checkpoint = track_info
            .parts
            .iter()
            .flat_map(|p| p.blocks.iter())
            .filter_map(|b| b.cp_order)
            .max()
            .unwrap_or(0);

        let start_block = find_start_block(&track_info)?;
        let start = calculate_start_transform(&start_block, &track_info);
        let track_bytes = pack_track_data(&track_info);
        let mountain = build_mountain_mesh(&track_info);

        // Build the checkpoint position table (computed once, used every
        // frame). The first block encountered for each checkpoint index wins,
        // matching the original game's `next()` iterator behaviour.
        let mut checkpoint_positions = vec![None; max_checkpoint as usize + 1];
        for part in &track_info.parts {
            for block in &part.blocks {
                if let Some(cp) = block.cp_order {
                    let slot = &mut checkpoint_positions[cp as usize];
                    if slot.is_none() {
                        *slot = Some(block_world_pos(block, &track_info));
                    }
                }
            }
        }

        // Collect world-space positions of every finish-line block.
        let finish_positions: Vec<[f32; 3]> = track_info
            .parts
            .iter()
            .filter(|p| FINISH_LINE_IDS.contains(&p.id))
            .flat_map(|p| p.blocks.iter())
            .map(|b| block_world_pos(b, &track_info))
            .collect();

        Ok(Self {
            data: Arc::new(TrackData {
                track_bytes,
                mountain,
                start,
                max_checkpoint,
                checkpoint_positions,
                finish_positions,
            }),
        })
    }

    /// Returns the highest checkpoint index. Zero also covers tracks with no checkpoints.
    #[must_use]
    pub fn max_checkpoint(&self) -> u16 {
        self.data.max_checkpoint
    }

    /// Returns the number of finish-line blocks on the track.
    #[must_use]
    pub fn finish_block_count(&self) -> usize {
        self.data.finish_positions.len()
    }

    /// Returns the car's world-space spawn position.
    #[must_use]
    pub fn start_position(&self) -> [f32; 3] {
        self.data.start.position
    }
}

/// A block that carries a spawn offset, used to position a car at the start.
struct StartBlock<'a> {
    block: &'a Block,
    /// Local-space offset from the block origin to the spawn point.
    start_offset: [f32; 3],
}

/// Find the authoritative start block by selecting the block with the highest
/// `start_order` among all parts that have a `start_offset` in the asset
/// database.
///
/// Parts whose ID is not present in the catalogue are silently skipped -
/// they cannot be start parts, and this matches the original game's behaviour
/// where an unknown part just fails the `.find()` lookup and `continue`s.
///
/// # Errors
/// Returns an error if a start-part block is missing its `start_order` field,
/// or if the track has no start position at all.
fn find_start_block(track_info: &TrackInfo) -> anyhow::Result<StartBlock<'_>> {
    let mut best: Option<(u32, StartBlock)> = None;
    let offsets = &*START_OFFSETS;

    for part in &track_info.parts {
        let Some(start_offset) = offsets[part.id as usize] else {
            continue;
        };

        for block in &part.blocks {
            let start_order = block
                .start_order
                .ok_or_else(|| anyhow!("start part block is missing start_order"))?;

            // `>=` keeps the last-seen highest order, matching the original.
            if best
                .as_ref()
                .is_none_or(|(best_order, _)| start_order >= *best_order)
            {
                best = Some((
                    start_order,
                    StartBlock {
                        block,
                        start_offset,
                    },
                ));
            }
        }
    }

    best.map(|(_, sb)| sb)
        .ok_or_else(|| anyhow!("track has no start position"))
}

/// Compute the world-space spawn pose from a start block.
///
/// Replicates the original game's transform exactly:
/// 1. Look up the block's face rotation quaternion.
/// 2. Apply a 180° Y-axis flip (cars face away from the starting direction).
/// 3. Rotate the local spawn offset into world space.
/// 4. Add the block's world-space origin.
fn calculate_start_transform(start: &StartBlock, track_info: &TrackInfo) -> StartTransform {
    let block_quat = face_rotation(start.block.dir, start.block.rotation);

    // The simulation worker replaces Math.sin/cos with its 1-degree lookup
    // table before TrackData::getStartTransform runs.  For Euler(0, PI, 0),
    // Three.js therefore produces [0, 1, 0, table[180]], not glam's f32
    // approximation. Keep every intermediate as a JS Number (f64) and only
    // narrow at the WASM call boundary.
    const SIN_PI: f64 = 1.224_646_799_147_353_2e-16;
    let y_flip = [0.0, 1.0, 0.0, SIN_PI];
    let quaternion = multiply_quaternions(block_quat, y_flip);
    let offset = apply_quaternion(
        [
            start.start_offset[0] as f64,
            start.start_offset[1] as f64,
            start.start_offset[2] as f64,
        ],
        quaternion,
    );

    let origin = block_origin(start.block, track_info);
    let position = std::array::from_fn(|i| (origin[i] + offset[i]) as f32);

    StartTransform {
        position,
        quaternion: quaternion.map(|v| v as f32),
    }
}

/// Three.js' `Quaternion.multiplyQuaternions`, preserving its operation order.
#[inline]
fn multiply_quaternions(a: [f64; 4], b: [f64; 4]) -> [f64; 4] {
    let [x, y, z, w] = a;
    let [bx, by, bz, bw] = b;
    [
        x * bw + w * bx + y * bz - z * by,
        y * bw + w * by + z * bx - x * bz,
        z * bw + w * bz + x * by - y * bx,
        w * bw - x * bx - y * by - z * bz,
    ]
}

/// Three.js' `Vector3.applyQuaternion`, preserving its operation order.
#[inline]
fn apply_quaternion(v: [f64; 3], q: [f64; 4]) -> [f64; 3] {
    let [x, y, z] = v;
    let [qx, qy, qz, qw] = q;
    let tx = 2.0 * (qy * z - qz * y);
    let ty = 2.0 * (qz * x - qx * z);
    let tz = 2.0 * (qx * y - qy * x);
    [
        x + qw * tx + qy * tz - qz * ty,
        y + qw * ty + qz * tx - qx * tz,
        z + qw * tz + qx * ty - qy * tx,
    ]
}

/// Returns the world-space XYZ centre of `block` on `track_info`.
///
/// World position = `(local + min) * PART_SIZE`.
#[inline]
pub(crate) fn block_world_pos(block: &Block, track_info: &TrackInfo) -> [f32; 3] {
    block_origin(block, track_info).map(|v| v as f32)
}

// Use JS Number precision for the sum, even at the limits of i32.
fn block_origin(block: &Block, track_info: &TrackInfo) -> [f64; 3] {
    [
        (block.x as f64 + track_info.min_x as f64) * PART_SIZE as f64,
        (block.y as f64 + track_info.min_y as f64) * PART_SIZE as f64,
        (block.z as f64 + track_info.min_z as f64) * PART_SIZE as f64,
    ]
}

/// Returns the position from `candidates` closest to `origin`, using squared
/// distance (no `sqrt` required).
///
/// Returns `None` if `candidates` is empty.
pub(crate) fn nearest_position(origin: &[f32; 3], candidates: &[[f32; 3]]) -> Option<[f32; 3]> {
    let (&first, rest) = candidates.split_first()?;
    if rest.is_empty() {
        return Some(first);
    }

    let distance = |p: [f32; 3]| {
        let dx = p[0] - origin[0];
        let dy = p[1] - origin[1];
        let dz = p[2] - origin[2];
        dx * dx + dy * dy + dz * dz
    };
    let mut best = first;
    let mut best_distance = distance(first);
    for &point in rest {
        let d = distance(point);
        // Keep the first target on ties or unordered distances (NaN).
        if d < best_distance {
            best = point;
            best_distance = d;
        }
    }
    Some(best)
}

#[cfg(test)]
mod tests {
    use polytrack_codes::v6::{Block, Direction, Environment, TrackInfo};
    use sha2::{Digest, Sha256};

    use super::*;

    const SUMMER_1: &str = include_str!("../../examples/summer1.txt");

    #[test]
    fn clones_share_prepared_buffers() {
        let track = PreparedTrack::from_export_string(SUMMER_1.trim()).unwrap();
        let other = track.clone();
        assert!(Arc::ptr_eq(&track.data, &other.data));
        drop(track);
        assert_eq!(other.start_position(), [318.65, 55.35, 20.0]);
    }

    #[test]
    fn summer_1_matches_browser_geometry() {
        let track = PreparedTrack::from_export_string(SUMMER_1.trim()).unwrap();
        assert_eq!(track.data.track_bytes.len(), 679 * 19);
        let mesh = &track.data.mountain;
        assert_eq!(mesh.offset, [0.0, 0.0, 70.0]);
        assert_eq!(mesh.vertices.len(), 7686);
        // PolyTrack 0.6.3 Float32Array for Summer 1. Its 61 angular steps
        // exercise fractional-degree interpolation and the closing seam.
        let mut digest = Sha256::new();
        for value in &mesh.vertices {
            digest.update(value.to_le_bytes());
        }
        assert_eq!(
            format!("{:x}", digest.finalize()),
            "49557da88e49b698ddcafb24bdbc9b510b253a45711081e20e8ba9e2681e86cc"
        );
    }

    fn blk(x: u32, y: u32, z: u32) -> Block {
        Block {
            x,
            y,
            z,
            dir: Direction::YPos,
            rotation: 0,
            cp_order: None,
            start_order: None,
            color: 0,
        }
    }

    fn ti(min_x: i32, min_y: i32, min_z: i32) -> TrackInfo {
        TrackInfo {
            min_x,
            min_y,
            min_z,
            parts: vec![],
            env: Environment::Summer,
            sun_dir: 0,
            data_bytes: 0,
        }
    }

    #[test]
    fn world_pos_zero_min() {
        assert_eq!(
            block_world_pos(&blk(2, 3, 4), &ti(0, 0, 0)),
            [2.0 * PART_SIZE, 3.0 * PART_SIZE, 4.0 * PART_SIZE]
        );
    }

    #[test]
    fn world_pos_positive_min() {
        assert_eq!(
            block_world_pos(&blk(1, 1, 1), &ti(10, 20, 30)),
            [11.0 * PART_SIZE, 21.0 * PART_SIZE, 31.0 * PART_SIZE]
        );
    }

    #[test]
    fn world_pos_negative_min() {
        assert_eq!(
            block_world_pos(&blk(0, 0, 0), &ti(-5, -10, -3)),
            [-5.0 * PART_SIZE, -10.0 * PART_SIZE, -3.0 * PART_SIZE]
        );
    }

    #[test]
    fn world_pos_preserves_large_positive_totals() {
        let origin = block_origin(&blk(1, 0, 0), &ti(i32::MAX, 0, 0));
        assert_eq!(origin[0], 2_147_483_648.0 * PART_SIZE as f64);
    }

    #[test]
    fn world_pos_cancels_to_zero() {
        assert_eq!(
            block_world_pos(&blk(5, 10, 3), &ti(-5, -10, -3)),
            [0.0, 0.0, 0.0]
        );
    }

    #[test]
    fn worker_y_flip_matches_javascript_float_bits() {
        // Direction XPositive, rotation 0. The tiny Z/W components are the
        // clearest regression guard: a native f32 Euler conversion produces
        // values around 1e-8 instead of the worker table's values around 1e-16.
        let q = multiply_quaternions(
            face_rotation(Direction::XPos, 0),
            [0.0, 1.0, 0.0, 1.224_646_799_147_353_2e-16],
        );
        let bits = q.map(|v| (v as f32).to_bits());
        assert_eq!(bits, [0x3f35_04f3, 0x3f35_04f3, 0xa4c7_ad06, 0x24c7_ad06]);
    }

    #[test]
    fn nearest_empty_is_none() {
        assert!(nearest_position(&[0.0; 3], &[]).is_none());
    }

    #[test]
    fn nearest_single_candidate() {
        assert_eq!(
            nearest_position(&[0.0; 3], &[[3.0, 4.0, 0.0]]),
            Some([3.0, 4.0, 0.0])
        );
    }

    #[test]
    fn nearest_preserves_order_for_ties_and_invalid_distances() {
        let candidates = [[-1.0, 0.0, 0.0], [1.0, 0.0, 0.0]];
        assert_eq!(
            nearest_position(&[0.0; 3], &candidates),
            Some(candidates[0])
        );
        assert_eq!(
            nearest_position(&[f32::NAN; 3], &candidates),
            Some(candidates[0])
        );
    }

    #[test]
    fn nearest_picks_closest_of_three() {
        let candidates = [[100.0, 0.0, 0.0], [1.0, 0.0, 0.0], [50.0, 0.0, 0.0]];
        assert_eq!(
            nearest_position(&[0.0; 3], &candidates),
            Some([1.0, 0.0, 0.0])
        );
    }

    #[test]
    fn nearest_exact_match_wins() {
        let candidates = [[5.0, 5.0, 5.0], [1.0, 1.0, 1.0]];
        assert_eq!(
            nearest_position(&[1.0, 1.0, 1.0], &candidates),
            Some([1.0, 1.0, 1.0])
        );
    }

    #[test]
    fn nearest_3d_distance() {
        // (3,4,0) → dist=5;  (1,1,1) → dist≈1.73
        let candidates = [[3.0, 4.0, 0.0], [1.0, 1.0, 1.0]];
        assert_eq!(
            nearest_position(&[0.0; 3], &candidates),
            Some([1.0, 1.0, 1.0])
        );
    }

    #[test]
    fn nearest_negative_coords() {
        let candidates = [[-1.0, 0.0, 0.0], [10.0, 0.0, 0.0]];
        assert_eq!(
            nearest_position(&[0.0; 3], &candidates),
            Some([-1.0, 0.0, 0.0])
        );
    }
}
