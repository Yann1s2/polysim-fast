//! Sample track exports available to any Cargo project, including offline at runtime.
//!
//! Pass a constant straight to [`PreparedTrack::from_export_string`](crate::simulation::PreparedTrack::from_export_string).
//! The built-in tracks use the same text files as the replay checks.
//!
//! ```
//! use polysim::{simulation::PreparedTrack, tracks};
//!
//! let track = PreparedTrack::from_export_string(tracks::WINTER_SPRINT)?;
//! # Ok::<(), anyhow::Error>(())
//! ```

/// Straight course with two checkpoints. Holding the throttle finishes at tick 3,623.
pub const WINTER_SPRINT: &str = include_str!("../examples/winter-sprint.txt").trim_ascii();
/// The course used to compare steering times in the turns and search examples.
pub const SUMMER_1: &str = include_str!("../examples/summer1.txt").trim_ascii();
/// One checkpoint and a drop to the desert floor.
pub const DESERT_RIDGE: &str = include_str!("../examples/desert-ridge.txt").trim_ascii();
/// A banked turn used for oblique impacts.
pub const HIGH_BANK: &str = include_str!("../examples/high-bank.txt").trim_ascii();
/// A jump followed by a downhill landing.
pub const RAMP_GAP: &str = include_str!("../examples/ramp-gap.txt").trim_ascii();

#[cfg(test)]
mod tests {
    use super::*;
    use crate::simulation::PreparedTrack;

    #[test]
    fn every_sample_is_a_complete_track_export() -> anyhow::Result<()> {
        for code in [WINTER_SPRINT, SUMMER_1, DESERT_RIDGE, HIGH_BANK, RAMP_GAP] {
            assert_eq!(code, code.trim());
            PreparedTrack::from_export_string(code)?;
        }
        Ok(())
    }
}
