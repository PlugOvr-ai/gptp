//! PTP timescale (TAI) time source.
//!
//! If the kernel's TAI offset is configured (e.g. by chrony/ptp4l via
//! adjtimex), it is used directly. Otherwise we fall back to a configured
//! static UTC offset (37 s since 2017). With `--system-clock tai` the system
//! clock already holds TAI and is used as it is. All conversions are
//! anchored to CLOCK_REALTIME so kernel software timestamps (which are
//! realtime-based) can be translated exactly.

use crate::net::{RawSock, RawStamp};
use crate::ptp::Timestamp;

#[derive(Clone, Copy)]
pub struct TaiClock {
    /// Added to CLOCK_REALTIME to get TAI.
    offset_secs: i64,
    /// currentUtcOffset announced (TAI − UTC).
    utc_offset: i16,
    kernel_tai: bool,
    system_on_tai: bool,
    /// Deliberate error added to the served time (--time-error), ns.
    error_ns: i128,
    /// The grandmaster's time is this NIC hardware clock (which carries
    /// TAI): hardware stamps are used as they are.
    phc: Option<libc::clockid_t>,
}

impl TaiClock {
    /// `system_on_tai`: CLOCK_REALTIME already holds TAI (`--system-clock
    /// tai`); `utc_offset` is then only announced.
    pub fn new(utc_offset: i16, system_on_tai: bool) -> Self {
        // The kernel TAI offset is set iff CLOCK_TAI differs from CLOCK_REALTIME.
        let diff_ns = raw(libc::CLOCK_TAI).to_ns() - raw(libc::CLOCK_REALTIME).to_ns();
        let kernel_offset = ((diff_ns + 500_000_000) / 1_000_000_000) as i64;
        let kernel_tai = kernel_offset != 0 && !system_on_tai;
        let offset_secs = if system_on_tai {
            0
        } else if kernel_tai {
            kernel_offset
        } else {
            utc_offset as i64
        };
        TaiClock {
            offset_secs,
            utc_offset: if kernel_tai {
                kernel_offset as i16
            } else {
                utc_offset
            },
            kernel_tai,
            system_on_tai,
            error_ns: 0,
            phc: None,
        }
    }

    /// Serve the time of this PHC (already set to TAI) instead of the
    /// system clock.
    pub fn with_phc(mut self, clock_id: libc::clockid_t) -> Self {
        self.phc = Some(clock_id);
        self
    }

    /// Serve time deliberately off by `secs` (fault injection for testing
    /// monitors and switches; independent of the host's TAI configuration).
    pub fn with_error(mut self, secs: f64) -> Self {
        self.error_ns = (secs * 1e9).round() as i128;
        self
    }

    pub fn now(&self) -> Timestamp {
        match self.phc {
            Some(id) => raw(id),
            None => self.realtime_to_tai(raw(libc::CLOCK_REALTIME)),
        }
    }

    /// Convert a CLOCK_REALTIME-based timestamp (e.g. a kernel software
    /// packet timestamp) to the PTP timescale.
    pub fn realtime_to_tai(&self, t: Timestamp) -> Timestamp {
        self.realtime_ns_to_tai(t.to_ns())
    }

    pub fn realtime_ns_to_tai(&self, ns: i128) -> Timestamp {
        Timestamp::from_ns(ns + self.offset_secs as i128 * 1_000_000_000 + self.error_ns)
    }

    /// Inverse of `realtime_ns_to_tai`: the CLOCK_REALTIME reading, ns.
    pub fn tai_to_realtime_ns(&self, t: Timestamp) -> i128 {
        t.to_ns() - self.offset_secs as i128 * 1_000_000_000 - self.error_ns
    }

    /// The served time (ns) at a CLOCK_REALTIME instant, e.g. a PPS edge.
    /// For a PHC the instant is carried over by a fresh cross-timestamp,
    /// which is good to about a µs.
    pub fn served_ns_at_realtime(&self, real_ns: i128) -> i128 {
        match self.phc {
            Some(id) => {
                let a = raw(libc::CLOCK_REALTIME).to_ns();
                let p = raw(id).to_ns();
                let b = raw(libc::CLOCK_REALTIME).to_ns();
                p - (a + b) / 2 + real_ns
            }
            None => self.realtime_ns_to_tai(real_ns).to_ns(),
        }
    }

    /// The served time is a NIC hardware clock.
    pub fn is_phc(&self) -> bool {
        self.phc.is_some()
    }

    pub fn utc_offset(&self) -> i16 {
        self.utc_offset
    }

    pub fn describe(&self) -> &'static str {
        if self.system_on_tai {
            "system clock on TAI"
        } else if self.kernel_tai {
            "system clock (kernel TAI offset)"
        } else {
            "system clock + static UTC offset"
        }
    }
}

/// Convert a raw packet timestamp to the PTP (TAI) timescale. Hardware
/// stamps are in the PHC timebase: as they are when the PHC is the time
/// source, else shifted by a fresh (PHC, CLOCK_REALTIME) cross-timestamp.
/// Software stamps are CLOCK_REALTIME-based.
pub fn stamp_to_tai(
    stamp: Option<RawStamp>,
    sock: &RawSock,
    clock: &TaiClock,
) -> Option<Timestamp> {
    let s = stamp?;
    if s.hardware && clock.phc.is_some() {
        Some(s.ts)
    } else if s.hardware {
        let (phc_ns, real_ns) = sock.phc()?.sample_offset_pair()?;
        Some(clock.realtime_ns_to_tai(s.ts.to_ns() - phc_ns + real_ns))
    } else {
        Some(clock.realtime_to_tai(s.ts))
    }
}

/// Hardware timestamping is on, but this transmit got no hardware stamp
/// (late, dropped by the driver, or only a software one).
pub fn tx_stamp_missed(sock: &RawSock, raw: &Option<RawStamp>) -> bool {
    sock.is_hardware_ts() && !raw.is_some_and(|s| s.hardware)
}

/// A packet timestamp on a free-running local timebase that is never stepped
/// or slewed: the raw PHC for hardware stamps, CLOCK_MONOTONIC_RAW otherwise
/// (software stamps are shifted from CLOCK_REALTIME by a fresh sample pair).
/// Used to measure a master's stability independently of NTP/chrony acting
/// on the system clock.
pub fn stamp_to_local_ns(stamp: Option<RawStamp>) -> i128 {
    match stamp {
        Some(s) if s.hardware => s.ts.to_ns(),
        Some(s) => {
            let a = raw(libc::CLOCK_REALTIME).to_ns();
            let m = raw(libc::CLOCK_MONOTONIC_RAW).to_ns();
            let b = raw(libc::CLOCK_REALTIME).to_ns();
            s.ts.to_ns() - (a + b) / 2 + m
        }
        None => raw(libc::CLOCK_MONOTONIC_RAW).to_ns(),
    }
}

fn raw(clock: libc::clockid_t) -> Timestamp {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe { libc::clock_gettime(clock, &mut ts) };
    Timestamp {
        secs: ts.tv_sec as u64,
        nanos: ts.tv_nsec as u32,
    }
}
