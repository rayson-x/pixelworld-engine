//! Optional process instruction counter for the stress harness. Never
//! consulted by world rules, and never read until a benchmark asks for it.
#[cfg(target_os = "macos")]
pub(super) fn instructions() -> i64 {
    // Darwin sys/resource.h, rusage_info_v4. The ABI starts with the
    // process UUID and 29 u64 fields before ri_instructions, then five
    // additional u64 fields. Ask for that version, not the latest.
    #[repr(C)]
    #[derive(Default)]
    struct Usage {
        uuid: [u8; 16],
        before: [u64; 29],
        instructions: u64,
        after: [u64; 5],
    }
    extern "C" {
        fn proc_pid_rusage(pid: i32, flavor: i32, out: *mut Usage) -> i32;
    }
    let mut usage = Usage::default();
    // SAFETY: a writable, aligned v4 buffer lives throughout the call.
    let error = unsafe { proc_pid_rusage(std::process::id() as i32, 4, &mut usage) };
    if error == 0 { usage.instructions as i64 } else { 0 }
}

#[cfg(not(target_os = "macos"))]
pub(super) fn instructions() -> i64 { 0 }
