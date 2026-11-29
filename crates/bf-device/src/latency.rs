//! CPU wake-up latency request during a capture (Linux PM QoS, `/dev/cpu_dma_latency`).
//!
//! On an idle host the CPU package enters deep idle states, and an Intel xHCI has been seen to stop
//! serving a bulk IN endpoint for 0.45 to 1 ms meanwhile (ThinkPad P50, 100 Series PCH): longer than
//! the LiteX gateware buffer lasts at 40 MB/s. Holding a latency request of a few microseconds while
//! the capture runs keeps the CPU out of those states (measured: 40 MB/s 0 of 12 runs exact without
//! it, 6 of 6 with it). The kernel drops the request when the file is closed: the guard only keeps
//! it open.
//!
//! The file is root-only by default; the udev rule shipped with Blinkfeuer gives the logged-in user
//! access to it.

use std::fs::File;
use std::io::{self, Write};

/// Path of the Linux CPU latency PM QoS interface.
pub const CPU_DMA_LATENCY: &str = "/dev/cpu_dma_latency";

/// Requested CPU wake-up latency (microseconds): C1E or shallower on Intel CPUs.
pub const CAPTURE_LATENCY_US: i32 = 20;

/// Holds a CPU latency request until dropped.
#[derive(Debug)]
pub struct CpuLatency {
    _file: File,
}

impl CpuLatency {
    /// Request a CPU wake-up latency of at most `us` microseconds.
    pub fn hold(us: i32) -> io::Result<Self> {
        let mut file = File::options().write(true).open(CPU_DMA_LATENCY)?;
        file.write_all(&us.to_ne_bytes())?;
        Ok(Self { _file: file })
    }

    /// The request for a capture, or a remark why it could not be made (to report, not fatal).
    /// `BLINKFEUER_NO_CPU_LATENCY=1` skips it.
    pub fn for_capture() -> Result<Self, String> {
        if std::env::var("BLINKFEUER_NO_CPU_LATENCY").is_ok_and(|v| v.trim() == "1") {
            return Err("no CPU latency request (BLINKFEUER_NO_CPU_LATENCY=1)".into());
        }
        Self::hold(CAPTURE_LATENCY_US).map_err(|e| {
            format!(
                "no CPU latency request ({CPU_DMA_LATENCY}: {e}): captures below 50 MB/s may \
                 overflow on an idle host, see docs/install.md"
            )
        })
    }
}
