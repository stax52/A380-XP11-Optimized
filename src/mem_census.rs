//! Where X-Plane's memory goes, cheaply, for the long-flight growth.
//!
//! On 13 December (v1.12, nine C++ screens including the NDs) X-Plane's
//! private memory went from 12.8 GB at take-off to 17.7 GB (18.2 at peak)
//! on a 16 GB PC: about 400 MB a minute in the climb, 140 in cruise, none in
//! the descent, while its working set stayed at 1.6-3.4 GB. Without C++
//! screens (6 December) it stayed flat; with seven (9 and 11 December) it
//! grew 2-3 GB a flight. v1.9 found most of the growth outside the process
//! heap, but `HeapSummary` walked the heap under its lock and froze X-Plane,
//! so v1.10 dropped it. Two cheaper measures replace it:
//!
//! - [`Counting`], the plugin's global allocator: live bytes the plugin's own
//!   Rust code holds (two relaxed atomic adds per allocation).
//! - [`start`]: once a minute, a short-lived thread walks X-Plane's address
//!   space with `VirtualQuery` (no heap lock, nothing on X-Plane's thread)
//!   and sums committed memory by kind (private, mapped, image) and private
//!   allocations by size, with the sizes that grew most since the last walk:
//!   a leak of one picture size shows up as hundreds more of one exact size.

use std::alloc::{GlobalAlloc, Layout, System};
use std::sync::atomic::{AtomicBool, AtomicI64, Ordering};
use std::sync::Mutex;

static LIVE: AtomicI64 = AtomicI64::new(0);

/// The system allocator, counting the bytes it hands out.
pub struct Counting;

unsafe impl GlobalAlloc for Counting {
    unsafe fn alloc(&self, layout: Layout) -> *mut u8 {
        let p = System.alloc(layout);
        if !p.is_null() {
            LIVE.fetch_add(layout.size() as i64, Ordering::Relaxed);
        }
        p
    }

    unsafe fn alloc_zeroed(&self, layout: Layout) -> *mut u8 {
        let p = System.alloc_zeroed(layout);
        if !p.is_null() {
            LIVE.fetch_add(layout.size() as i64, Ordering::Relaxed);
        }
        p
    }

    unsafe fn dealloc(&self, ptr: *mut u8, layout: Layout) {
        System.dealloc(ptr, layout);
        LIVE.fetch_sub(layout.size() as i64, Ordering::Relaxed);
    }

    unsafe fn realloc(&self, ptr: *mut u8, layout: Layout, new_size: usize) -> *mut u8 {
        let p = System.realloc(ptr, layout, new_size);
        if !p.is_null() {
            LIVE.fetch_add(new_size as i64 - layout.size() as i64, Ordering::Relaxed);
        }
        p
    }
}

/// Bytes the plugin's Rust code holds right now.
pub fn rust_live_mb() -> f64 {
    LIVE.load(Ordering::Relaxed) as f64 / (1024. * 1024.)
}

/// One walk's totals, MB, and private allocations by exact size.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct Census {
    pub private_mb: f64,
    pub mapped_mb: f64,
    pub image_mb: f64,
    /// Committed private memory per allocation-size class, `(count, MB)`:
    /// under 1 MB, 1-4 MB, 4-16 MB, 16-64 MB, 64 MB and up.
    pub classes: [(u64, f64); 5],
    /// Committed bytes of each private allocation -> how many there are.
    pub sizes: std::collections::HashMap<u64, u64>,
}

const CLASS_NAMES: [&str; 5] = ["<1M", "1-4M", "4-16M", "16-64M", ">=64M"];

fn class_of(bytes: u64) -> usize {
    const MB: u64 = 1024 * 1024;
    match bytes {
        b if b < MB => 0,
        b if b < 4 * MB => 1,
        b if b < 16 * MB => 2,
        b if b < 64 * MB => 3,
        _ => 4,
    }
}

impl Census {
    /// Folds one committed region in. `allocation` is its allocation base:
    /// regions of one allocation are summed into one size.
    fn add_private(&mut self, allocation_sizes: &mut std::collections::HashMap<usize, u64>, allocation: usize, bytes: u64) {
        *allocation_sizes.entry(allocation).or_default() += bytes;
        self.private_mb += bytes as f64 / (1024. * 1024.);
    }

    fn finish(&mut self, allocation_sizes: std::collections::HashMap<usize, u64>) {
        for (_, bytes) in allocation_sizes {
            let c = class_of(bytes);
            self.classes[c].0 += 1;
            self.classes[c].1 += bytes as f64 / (1024. * 1024.);
            *self.sizes.entry(bytes).or_default() += 1;
        }
    }

    /// The log text: totals, classes, and the exact sizes that gained most
    /// allocations since `before`.
    pub fn line(&self, before: Option<&Census>) -> String {
        let classes = CLASS_NAMES
            .iter()
            .zip(self.classes.iter())
            .map(|(n, (count, mb))| format!("{n} {count}x {mb:.0} MB"))
            .collect::<Vec<_>>()
            .join(", ");
        let mut text = format!(
            "committed: private {:.0} MB (by allocation: {classes}), mapped {:.0} MB, image {:.0} MB",
            self.private_mb, self.mapped_mb, self.image_mb
        );
        if let Some(before) = before {
            let mut grew: Vec<(u64, i64)> = self
                .sizes
                .iter()
                .map(|(size, n)| (*size, *n as i64 - *before.sizes.get(size).unwrap_or(&0) as i64))
                .filter(|(size, d)| *d > 0 && *size >= 64 * 1024)
                .collect();
            grew.sort_by_key(|(size, d)| std::cmp::Reverse(*d as u64 * *size));
            if !grew.is_empty() {
                let top = grew.iter().take(4).map(|(size, d)| format!("+{d}x {size} B")).collect::<Vec<_>>().join(", ");
                text.push_str(&format!("; grew most since last: {top}"));
            }
        }
        text
    }
}

#[cfg(windows)]
#[repr(C)]
struct MemoryBasicInformation {
    base: *mut std::ffi::c_void,
    allocation_base: *mut std::ffi::c_void,
    allocation_protect: u32,
    partition_id: u16,
    region_size: usize,
    state: u32,
    protect: u32,
    kind: u32,
}

#[cfg(windows)]
#[link(name = "kernel32")]
extern "system" {
    fn VirtualQuery(address: *const std::ffi::c_void, info: *mut MemoryBasicInformation, length: usize) -> usize;
}

/// Walks this process's address space once.
#[cfg(windows)]
pub fn take() -> Census {
    const MEM_COMMIT: u32 = 0x1000;
    const MEM_PRIVATE: u32 = 0x20000;
    const MEM_MAPPED: u32 = 0x40000;
    const MEM_IMAGE: u32 = 0x100_0000;
    let mut census = Census::default();
    let mut allocations = std::collections::HashMap::new();
    let mut address = 0usize;
    loop {
        let mut info = std::mem::MaybeUninit::<MemoryBasicInformation>::zeroed();
        let n = unsafe { VirtualQuery(address as *const _, info.as_mut_ptr(), std::mem::size_of::<MemoryBasicInformation>()) };
        if n == 0 {
            break;
        }
        let info = unsafe { info.assume_init() };
        if info.state == MEM_COMMIT {
            let bytes = info.region_size as u64;
            match info.kind {
                MEM_PRIVATE => census.add_private(&mut allocations, info.allocation_base as usize, bytes),
                MEM_MAPPED => census.mapped_mb += bytes as f64 / (1024. * 1024.),
                MEM_IMAGE => census.image_mb += bytes as f64 / (1024. * 1024.),
                _ => {}
            }
        }
        let next = (info.base as usize).saturating_add(info.region_size);
        if next <= address {
            break;
        }
        address = next;
    }
    census.finish(allocations);
    census
}

#[cfg(not(windows))]
pub fn take() -> Census {
    Census::default()
}

static RUNNING: AtomicBool = AtomicBool::new(false);
static LATEST: Mutex<(Option<Census>, Option<String>)> = Mutex::new((None, None));
static HANDLE: Mutex<Option<std::thread::JoinHandle<()>>> = Mutex::new(None);

/// Starts one walk on its own thread unless one is still running. Called
/// once a minute from the memory line; the walk's text is logged with the
/// next one.
pub fn start() {
    if RUNNING.swap(true, Ordering::AcqRel) {
        return;
    }
    let spawned = std::thread::Builder::new().name("fbw-mem-census".into()).spawn(|| {
        let started = std::time::Instant::now();
        let census = take();
        let ms = started.elapsed().as_secs_f64() * 1000.;
        if let Ok(mut latest) = LATEST.lock() {
            let line = format!("{} (walked in {ms:.0} ms off X-Plane's thread)", census.line(latest.0.as_ref()));
            *latest = (Some(census), Some(line));
        }
        RUNNING.store(false, Ordering::Release);
    });
    match spawned {
        Ok(handle) => {
            if let Ok(mut h) = HANDLE.lock() {
                if let Some(old) = h.replace(handle) {
                    let _ = old.join();
                }
            }
        }
        Err(_) => RUNNING.store(false, Ordering::Release),
    }
}

/// The last walk's text, once.
pub fn take_line() -> Option<String> {
    LATEST.lock().ok().and_then(|mut l| l.1.take())
}

/// Waits for a walk still running, so the plugin is not unloaded under it.
pub fn stop() {
    if let Some(handle) = HANDLE.lock().ok().and_then(|mut h| h.take()) {
        let _ = handle.join();
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn allocations_are_summed_per_base_and_classed_and_growth_names_the_size() {
        const MB: u64 = 1024 * 1024;
        let mut before = Census::default();
        let mut a = std::collections::HashMap::new();
        before.add_private(&mut a, 0x1000, MB / 2);
        before.add_private(&mut a, 0x1000, MB / 2);
        before.add_private(&mut a, 0x9000, 3 * MB);
        before.finish(a);
        assert_eq!(before.classes[1], (2, 4.0), "two 1 MB-and-up allocations: the 1 MB one summed from two regions");
        assert!((before.private_mb - 4.0).abs() < 1e-9);
        let mut after = Census::default();
        let mut a = std::collections::HashMap::new();
        after.add_private(&mut a, 0x1000, MB);
        for k in 0..10 {
            after.add_private(&mut a, 0x10_0000 + k * 0x100_0000, 3 * MB);
        }
        after.finish(a);
        let line = after.line(Some(&before));
        assert!(line.contains("+9x 3145728 B"), "{line}");
        assert!(line.contains("1-4M 11x 31 MB"), "{line}");
    }

    #[cfg(windows)]
    #[test]
    fn a_walk_of_this_process_finds_its_code_and_heap() {
        let c = take();
        assert!(c.image_mb > 0.0 && c.private_mb > 0.0, "{c:?}");
    }
}
