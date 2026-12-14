//! Calling-thread CPU timing for planning measurements.

/**
 * Read the calling thread's CPU clock on supported 64-bit Unix platforms.
 */
#[cfg(any(
    target_os = "macos",
    all(target_os = "linux", target_pointer_width = "64")
))]
pub(super) fn thread_cpu_ns() -> Option<u64> {
    use std::ffi::{c_int, c_long};

    #[repr(C)]
    struct Timespec {
        seconds: c_long,
        nanoseconds: c_long,
    }

    unsafe extern "C" {
        fn clock_gettime(clock: c_int, time: *mut Timespec) -> c_int;
    }

    #[cfg(target_os = "macos")]
    const THREAD_CLOCK: c_int = 16;
    #[cfg(target_os = "linux")]
    const THREAD_CLOCK: c_int = 3;
    let mut time = Timespec {
        seconds: 0,
        nanoseconds: 0,
    };
    // SAFETY: The platform clock ID and timespec layout match the native C ABI.
    let status = unsafe { clock_gettime(THREAD_CLOCK, &mut time) };
    (status == 0).then(|| time.seconds as u64 * 1_000_000_000 + time.nanoseconds as u64)
}

/**
 * Mark thread CPU timing unavailable on other targets.
 */
#[cfg(not(any(
    target_os = "macos",
    all(target_os = "linux", target_pointer_width = "64")
)))]
pub(super) fn thread_cpu_ns() -> Option<u64> {
    None
}
