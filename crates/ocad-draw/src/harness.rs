//! DRAW test-harness commands: `cpulimit` (the corpus `<group>/begin`
//! scripts arm `cpulimit 300`; Draw_BasicCommands.cxx L617-683).
//!
//! OCCT arms a wall-clock watchdog that kills the process when the limit is
//! exceeded (the Windows arm's `_beginthreadex` thread polling the timer,
//! L560-598). The native minimal form is one thread per arming with a
//! generation counter, so a later `cpulimit` (or a bare `cpulimit`) stops
//! the previous watcher before it fires.

use crate::session::{Session, draw_real};

static DEADLINE_MS: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);
static GENERATION: std::sync::atomic::AtomicU64 = std::sync::atomic::AtomicU64::new(0);

/// Disarms the elapsed-limit watcher. OCCT arms `cpulimit` inside one
/// DRAWEXE process and the process dies with it; a cargo-borne corpus sweep
/// hosts one DRAW session per case in a single process, so a case's armed
/// watcher must not outlive its session.
pub fn disarm_elapsed_limit() {
    GENERATION.fetch_add(1, std::sync::atomic::Ordering::SeqCst);
    DEADLINE_MS.store(0, std::sync::atomic::Ordering::SeqCst);
}

fn now_ms() -> u64 {
    std::time::SystemTime::now()
        .duration_since(std::time::UNIX_EPOCH)
        .map(|d| d.as_millis() as u64)
        .unwrap_or(0)
}

pub fn cpulimit(session: &mut Session, args: &[String]) -> Result<String, String> {
    let seconds: f64 = if args.is_empty() {
        // OCCT L625-628 / L648-650: RLIM_INFINITY (= 0x7fffffff here).
        2147483647.0
    } else {
        draw_real(session, &args[0])
            .ok_or_else(|| format!("syntax error: {:?} is not a number", args[0]))?
    };
    // CSF_CPULIMIT_FACTOR scales the requested value (L604-615).
    let factor: f64 = std::env::var("CSF_CPULIMIT_FACTOR")
        .ok()
        .and_then(|v| v.parse().ok())
        .unwrap_or(1.0);
    let limit = seconds * factor;

    // Disarm first, then arm: a bare `cpulimit` or an armed-with-infinity
    // call cancels any running watcher (OCCT resets the same static
    // CPU_LIMIT).
    let generation = GENERATION.fetch_add(1, std::sync::atomic::Ordering::SeqCst) + 1;
    if limit >= 2147483647.0 {
        DEADLINE_MS.store(0, std::sync::atomic::Ordering::SeqCst);
    } else {
        DEADLINE_MS.store(
            now_ms() + (limit * 1000.0) as u64,
            std::sync::atomic::Ordering::SeqCst,
        );
        std::thread::spawn(move || {
            loop {
                // A newer cpulimit retired this watcher.
                if GENERATION.load(std::sync::atomic::Ordering::SeqCst) != generation {
                    return;
                }
                let deadline = DEADLINE_MS.load(std::sync::atomic::Ordering::SeqCst);
                if deadline == 0 {
                    return;
                }
                if now_ms() >= deadline {
                    // OCCT L570-572 / L593-594.
                    println!("Process killed by elapsed limit  ({limit} sec)");
                    std::process::exit(2);
                }
                std::thread::sleep(std::time::Duration::from_secs(5)); // OCCT sleep(5)
            }
        });
    }
    Ok(format!("CPU and elapsed time limit set to {limit} seconds"))
}
