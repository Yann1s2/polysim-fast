//! Optional local C++ engine. Each instance owns its cars and a single
//! variable-length output buffer, including bytes left by the previous tick.
use super::UpdateCarModelArgs;
use crate::data_reader::{Detector, assets};
use anyhow::{Context, Result, ensure};
use std::{
    ffi::{CStr, c_char, c_void},
    ptr::NonNull,
};

unsafe extern "C" {
    fn ps_pd_new(out: *mut *mut c_void, e: *mut c_char) -> i32;
    fn ps_pd_drop(s: *mut c_void);
    fn ps_pd_hull(s: *mut c_void, m: f32, p: *const f32, n: usize, e: *mut c_char) -> i32;
    fn ps_pd_part(
        s: *mut c_void,
        id: i32,
        p: *const f32,
        n: usize,
        k: i32,
        center: *const f32,
        size: *const f32,
        e: *mut c_char,
    ) -> i32;
    fn ps_pd_car(
        s: *mut c_void,
        id: i32,
        m: *const f32,
        n: usize,
        offset: *const f32,
        track: *const u8,
        count: i32,
        start: *const f32,
        q: *const f32,
        e: *mut c_char,
    ) -> i32;
    fn ps_pd_delete(s: *mut c_void, id: i32, e: *mut c_char) -> i32;
    fn ps_pd_step(
        s: *mut c_void,
        id: i32,
        keys: u32,
        ticks: u32,
        out: *mut u8,
        e: *mut c_char,
    ) -> i32;
    fn ps_pd_test(ok: *mut i32, e: *mut c_char) -> i32;
}

/// Per-worker PolyDecomp instance. Requires the local adapter at build time.
/// Supports driving and raw state capture. Use native Rust for snapshots.
pub struct DecompPhysics {
    handle: NonNull<c_void>,
    error: [c_char; 256],
    pub(crate) output: [u8; 227],
}

// SAFETY: There is exactly one owner. Access requires &mut self and the
// adapter serializes Bullet's global counters and shared fixed body.
unsafe impl Send for DecompPhysics {}

impl Drop for DecompPhysics {
    fn drop(&mut self) {
        // SAFETY: the handle came from ps_pd_new and has not been freed.
        unsafe { ps_pd_drop(self.handle.as_ptr()) }
    }
}

#[inline]
fn check(result: i32, error: &[c_char; 256]) -> Result<()> {
    if result != 0 {
        // SAFETY: the adapter writes a NUL-terminated string on every error.
        let msg = unsafe { CStr::from_ptr(error.as_ptr()) };
        anyhow::bail!("PolyDecomp: {}", msg.to_string_lossy());
    }
    Ok(())
}

impl DecompPhysics {
    /// Create a private, empty simulation.
    pub fn new() -> Result<Self> {
        let mut error = [0; 256];
        let mut handle = std::ptr::null_mut();
        // SAFETY: writable pointer slot and 256-byte error buffer.
        check(
            unsafe { ps_pd_new(&mut handle, error.as_mut_ptr()) },
            &error,
        )?;
        Ok(Self {
            handle: NonNull::new(handle).context("empty PolyDecomp instance")?,
            error,
            output: [0; 227],
        })
    }

    pub(crate) fn init(&mut self) -> Result<()> {
        let data = assets();
        let s = self.handle.as_ptr();
        let e = self.error.as_mut_ptr();
        let v = &data.car_collision_vertices;
        // SAFETY: xyz data is aligned and lives through registration. The
        // adapter reads exactly the supplied lengths, copying all geometry.
        check(
            unsafe { ps_pd_hull(s, data.car_mass_offset, v.as_ptr(), v.len(), e) },
            &self.error,
        )?;
        for part in &data.track_parts {
            let none = Detector::default();
            let det = part.detector.as_ref().unwrap_or(&none);
            let v = &part.vertices;
            check(
                unsafe {
                    ps_pd_part(
                        s,
                        part.id as i32,
                        v.as_ptr(),
                        v.len(),
                        det.detector_type,
                        det.center.as_ptr(),
                        det.size.as_ptr(),
                        e,
                    )
                },
                &self.error,
            )?;
        }
        Ok(())
    }

    pub(crate) fn spawn(
        &mut self,
        id: u32,
        m: &[f32],
        offset: &[f32; 3],
        track: &[u8],
        start: &[f32; 3],
        q: &[f32; 4],
    ) -> Result<()> {
        ensure!(
            track.len().is_multiple_of(19) && m.len().is_multiple_of(9),
            "invalid collision data"
        );
        for block in track.chunks_exact(19) {
            ensure!(block[13] < 4 && block[14] < 6, "invalid part rotation");
            for xyz in block[1..13].chunks_exact(4) {
                let v = i32::from_le_bytes(xyz.try_into().unwrap());
                ensure!(
                    v.checked_mul(5).is_some(),
                    "part outside the C++ coordinate range"
                );
            }
        }
        let count = i32::try_from(track.len() / 19)?;
        // SAFETY: checked record lengths, fixed array sizes and live input
        // slices. The engine copies placements and mountains on creation.
        check(
            unsafe {
                ps_pd_car(
                    self.handle.as_ptr(),
                    id as i32,
                    m.as_ptr(),
                    m.len(),
                    offset.as_ptr(),
                    track.as_ptr(),
                    count,
                    start.as_ptr(),
                    q.as_ptr(),
                    self.error.as_mut_ptr(),
                )
            },
            &self.error,
        )
    }

    pub(crate) fn delete_car_model(&mut self, id: i32) -> Result<()> {
        // SAFETY: owned instance, valid error buffer and checked C++ API.
        check(
            unsafe { ps_pd_delete(self.handle.as_ptr(), id, self.error.as_mut_ptr()) },
            &self.error,
        )
    }

    pub(crate) fn update_car_model(
        &mut self,
        (id, u, r, d, l, reset, _): UpdateCarModelArgs,
        ticks: u32,
    ) -> Result<()> {
        let keys = (u | r << 1 | d << 2 | l << 3 | reset << 4) as u32;
        // SAFETY: writable buffers of the exact statically checked sizes.
        // All ticks write the same buffer, including across car switches.
        check(
            unsafe {
                ps_pd_step(
                    self.handle.as_ptr(),
                    id,
                    keys,
                    ticks,
                    self.output.as_mut_ptr(),
                    self.error.as_mut_ptr(),
                )
            },
            &self.error,
        )
    }

    pub(crate) fn test_determinism(&mut self) -> Result<i32> {
        let mut ok = 0;
        // SAFETY: both outputs are writable for this synchronous call.
        check(
            unsafe { ps_pd_test(&mut ok, self.error.as_mut_ptr()) },
            &self.error,
        )?;
        Ok(ok)
    }
}
