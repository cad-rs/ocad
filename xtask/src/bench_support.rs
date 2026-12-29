//! Shared argument parsing and process metrics for benchmark commands.

pub(crate) fn parse_usize(value: Option<&String>, name: &str) -> Result<usize, String> {
    value
        .ok_or_else(|| format!("{name} needs a value"))?
        .parse()
        .map_err(|_| format!("{name} must be a non-negative integer"))
}

pub(crate) fn parse_f64(value: Option<&String>, name: &str) -> Result<f64, String> {
    value
        .ok_or_else(|| format!("{name} needs a value"))?
        .parse()
        .map_err(|_| format!("{name} must be a number"))
}

/// The most memory this process has held resident, in MiB, or 0 when the
/// system does not say.
#[cfg(windows)]
pub(crate) fn peak_rss_mb() -> f64 {
    use windows_sys::Win32::System::ProcessStatus::{
        K32GetProcessMemoryInfo, PROCESS_MEMORY_COUNTERS,
    };
    use windows_sys::Win32::System::Threading::GetCurrentProcess;

    let size = std::mem::size_of::<PROCESS_MEMORY_COUNTERS>() as u32;
    let mut counters: PROCESS_MEMORY_COUNTERS = unsafe { std::mem::zeroed() };
    counters.cb = size;
    if unsafe { K32GetProcessMemoryInfo(GetCurrentProcess(), &mut counters, size) } == 0 {
        return 0.0;
    }
    counters.PeakWorkingSetSize as f64 / (1024.0 * 1024.0)
}

/// The most memory this process has held resident, in MiB, or 0 when the
/// system does not say.
#[cfg(unix)]
pub(crate) fn peak_rss_mb() -> f64 {
    let mut usage: libc::rusage = unsafe { std::mem::zeroed() };
    if unsafe { libc::getrusage(libc::RUSAGE_SELF, &mut usage) } != 0 {
        return 0.0;
    }
    #[cfg(target_os = "macos")]
    {
        usage.ru_maxrss as f64 / (1024.0 * 1024.0)
    }
    #[cfg(not(target_os = "macos"))]
    {
        usage.ru_maxrss as f64 * 1024.0 / (1024.0 * 1024.0)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn peak_memory_counts_a_block_already_freed() {
        const BLOCK_MB: usize = 64;
        let block = std::hint::black_box(vec![1_u8; BLOCK_MB << 20]);
        drop(block);
        let peak = peak_rss_mb();
        assert!(peak >= BLOCK_MB as f64, "{peak} MiB");
        assert!(peak < 1.0e6, "{peak} MiB");
    }
}
