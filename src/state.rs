//! Status shared between the grandmaster engine and the UI.

use std::collections::VecDeque;
use std::time::{Instant, SystemTime, UNIX_EPOCH};

use crate::clock::TaiClock;
use crate::ptp::AnnounceData;

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Role {
    /// Actively sending Announce + Sync/Follow_Up.
    ActiveGm,
    /// --seed-from-gnss: silent, taking the time from a GNSS-locked master
    /// before announcing.
    Seeding,
    /// Handed over (or manually stopped): silent except peer-delay responses.
    Passive,
    /// Slave monitor (--monitor): follows the best master and watches its
    /// time for jumps and instability, without adjusting any clock.
    Monitor,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum SyncState {
    /// No Announce from any master.
    NoMaster,
    /// Master known, collecting samples for the drift model.
    Learning,
    Locked,
    /// Residual jitter above threshold.
    Unstable,
    /// Master announced but Sync/Follow_Up stopped arriving.
    SyncLost,
}

impl SyncState {
    pub fn label(&self) -> &'static str {
        match self {
            SyncState::NoMaster => "no-master",
            SyncState::Learning => "learning",
            SyncState::Locked => "locked",
            SyncState::Unstable => "unstable",
            SyncState::SyncLost => "sync-lost",
        }
    }
}

/// Slave-monitor view of the selected master's time.
///
/// "Offset" is master time minus local time; the local reference is a
/// free-running timebase (raw PHC or CLOCK_MONOTONIC_RAW), so a constant
/// frequency difference shows up as `drift_ppb` and everything else —
/// steps, spikes, wander — as the residual of a linear fit.
#[derive(Clone)]
pub struct SyncMonitor {
    /// What is monitored: gPTP, or IEEE 1588 (--ptp) and its transport.
    pub protocol: String,
    /// 1588: the path delay is measured end to end, not by peer delay.
    pub e2e: bool,
    pub state: SyncState,
    pub master_port: Option<[u8; 10]>,
    pub gm: Option<AnnounceData>,
    pub sync_interval_ms: Option<f64>,
    pub sync_rx: u64,
    pub follow_up_rx: u64,
    /// Syncs lost according to sequence-number gaps.
    pub missing_syncs: u64,
    /// Two-step Syncs whose Follow_Up never arrived.
    pub missing_follow_ups: u64,
    pub sync_timeouts: u64,
    pub gm_changes: u64,
    pub time_base_changes: u64,
    pub steps: u64,
    pub spikes: u64,
    pub freq_changes: u64,
    /// Drift model discarded because the master's time was erratic.
    pub relearns: u64,
    /// Jitter bursts (1-s jitter level far above baseline) seen by the diagnostics.
    pub bursts: u64,
    pub in_burst: bool,
    /// CSV captures written to --capture-dir.
    pub captures: u64,
    /// Sync interval announced by the master (logMessageInterval), ns.
    pub nominal_interval_ns: f64,
    /// Residual of the last sample against the drift model, ns.
    pub residual_ns: Option<f64>,
    /// RMS of the residuals in the fit window, ns.
    pub rms_ns: Option<f64>,
    /// Robust σ of a master too noisy for the configured thresholds.
    pub noise_ns: Option<f64>,
    /// Largest |residual| since start (steps excluded), ns.
    pub peak_ns: f64,
    pub last_step_ns: Option<f64>,
    /// Master frequency relative to the local oscillator, ppb.
    pub drift_ppb: Option<f64>,
    /// Master time minus our system clock (TAI), ns — shows whether the
    /// master's absolute time is plausible.
    pub offset_to_system_ns: Option<f64>,
    /// correctionField of the last Sync+Follow_Up (bridge residence time), ns.
    pub correction_ns: Option<i64>,
    /// Recent |residual| values for the sparkline, ns, newest last.
    pub history: VecDeque<f64>,
    /// Sending nothing (another gPTP stack such as ptp4l serves the port).
    pub listen_only: bool,
    pub time_sync: Option<crate::config::TimeSync>,
    /// Clocks kept in sync by the built-in servo.
    pub clocks: Vec<crate::clocksync::ClockView>,
    /// linuxptp units set up by --setup-time-sync and their state.
    pub linuxptp_status: Option<String>,
    /// UTC offset the followed master announces, and whether it is valid.
    pub master_utc_offset: Option<(i32, bool)>,
}

impl Default for SyncMonitor {
    fn default() -> Self {
        SyncMonitor {
            protocol: String::new(),
            e2e: false,
            state: SyncState::NoMaster,
            master_port: None,
            gm: None,
            sync_interval_ms: None,
            sync_rx: 0,
            follow_up_rx: 0,
            missing_syncs: 0,
            missing_follow_ups: 0,
            sync_timeouts: 0,
            gm_changes: 0,
            time_base_changes: 0,
            steps: 0,
            spikes: 0,
            freq_changes: 0,
            relearns: 0,
            bursts: 0,
            in_burst: false,
            captures: 0,
            nominal_interval_ns: 125_000_000.0,
            residual_ns: None,
            rms_ns: None,
            noise_ns: None,
            peak_ns: 0.0,
            last_step_ns: None,
            drift_ppb: None,
            offset_to_system_ns: None,
            correction_ns: None,
            history: VecDeque::new(),
            listen_only: false,
            time_sync: None,
            clocks: Vec::new(),
            linuxptp_status: None,
            master_utc_offset: None,
        }
    }
}

#[derive(Clone, Copy, Default)]
pub struct Counters {
    pub announce_tx: u64,
    pub sync_tx: u64,
    pub follow_up_tx: u64,
    pub pdelay_req_rx: u64,
    pub pdelay_resp_tx: u64,
    pub pdelay_req_tx: u64,
    pub announce_rx: u64,
    pub foreign_sync_rx: u64,
    /// Sent event messages (Sync, Pdelay) without a hardware transmit
    /// stamp although hardware timestamping is on: their time was taken
    /// from a clock reading instead (µs error).
    pub tx_stamp_missed: u64,
}

/// The IEEE 1588 port served beside gPTP (`--ptp`).
#[derive(Clone, Default)]
pub struct Ptp1588Status {
    /// Transport, domain, interval — or why it could not be opened.
    pub desc: String,
    pub error: Option<String>,
    pub announce_tx: u64,
    pub sync_tx: u64,
    pub follow_up_tx: u64,
    pub delay_req_rx: u64,
    pub delay_resp_tx: u64,
    /// Devices sending Delay_Req (1588 slaves), recently heard.
    pub clients: Vec<Ptp1588Client>,
    /// Other 1588 grandmasters seen in our domain.
    pub foreign_masters: usize,
}

#[derive(Clone)]
pub struct Ptp1588Client {
    pub port: [u8; 10],
    /// IPv4 address or MAC.
    pub addr: String,
    pub last_seen: Instant,
    pub requests: u64,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum ProbeMethod {
    None,
    Icmp,
    Arp,
}

#[derive(Clone, Copy, PartialEq, Eq)]
pub enum NameSource {
    /// From the --names file; never overwritten by discovered names.
    Static,
    Dhcp,
    Mdns,
    Lldp,
}

impl NameSource {
    pub fn label(&self) -> &'static str {
        match self {
            NameSource::Static => "static",
            NameSource::Dhcp => "dhcp",
            NameSource::Mdns => "mdns",
            NameSource::Lldp => "lldp",
        }
    }
}

/// A device seen on the network segment (inventory), with network-level
/// latency stats. RTT/jitter describe path+stack latency, not sync accuracy.
#[derive(Clone)]
pub struct NodeInfo {
    pub mac: [u8; 6],
    pub ip: Option<std::net::Ipv4Addr>,
    pub name: Option<(String, NameSource)>,
    pub last_seen: Instant,
    pub frames: u64,
    pub rtt_last_us: Option<f64>,
    pub rtt_avg_us: Option<f64>,
    pub jitter_us: Option<f64>,
    pub probes_sent: u64,
    pub probes_lost: u64,
    /// The latest probe round went unanswered.
    pub last_probe_lost: bool,
    pub method: ProbeMethod,
    /// Observed traffic from this node, bits/s over the last second.
    pub rate_bps: f64,
}

impl NodeInfo {
    pub fn new(mac: [u8; 6], now: Instant) -> Self {
        NodeInfo {
            mac,
            ip: None,
            name: None,
            last_seen: now,
            frames: 0,
            rtt_last_us: None,
            rtt_avg_us: None,
            jitter_us: None,
            probes_sent: 0,
            probes_lost: 0,
            last_probe_lost: false,
            method: ProbeMethod::None,
            rate_bps: 0.0,
        }
    }

    /// Set the display name; static (curated) names always win.
    pub fn set_name(&mut self, name: String, source: NameSource) {
        if source != NameSource::Static && matches!(self.name, Some((_, NameSource::Static))) {
            return;
        }
        self.name = Some((name, source));
    }
}

/// One error/drop counter of the local interface.
#[derive(Clone)]
pub struct CounterStat {
    pub name: String,
    pub total: u64,
    /// Increase during the last sampling second.
    pub delta: u64,
}

/// Local interface health from /sys/class/net/<if>/statistics.
#[derive(Clone, Default)]
pub struct LinkHealth {
    pub rx_bps: f64,
    pub tx_bps: f64,
    pub rx_pps: u64,
    pub tx_pps: u64,
    /// Error counters with a nonzero total, most recently increased first.
    pub problems: Vec<CounterStat>,
}

/// A monitored packet stream with a sequence counter (RTP/AVTP/SOME-IP).
#[derive(Clone)]
pub struct StreamInfo {
    pub kind: &'static str,
    pub src_mac: [u8; 6],
    pub dst: String,
    pub rate_bps: f64,
    pub packets: u64,
    pub lost: u64,
    pub duplicates: u64,
    pub out_of_order: u64,
}

#[derive(Clone)]
pub struct ForeignMaster {
    pub data: AnnounceData,
    pub last_seen: Instant,
    pub announces: u64,
    /// True if this master would beat us in the BMCA while we are active;
    /// in monitor mode, true for the master we follow.
    pub would_win: bool,
}

#[derive(Clone)]
pub struct Status {
    pub role: Role,
    pub iface: String,
    pub clock_identity: [u8; 8],
    pub priority1: u8,
    pub priority2: u8,
    pub clock_class: u8,
    pub domain: u8,
    pub time_source_desc: String,
    /// Active packet-timestamping mode (and why, if degraded).
    pub ts_desc: String,
    pub ts_hardware: bool,
    pub utc_offset: i16,
    pub started: Instant,
    pub handover_deadline: Option<Instant>,
    pub handover_minutes: Option<f64>,
    pub counters: Counters,
    /// Peer-to-peer link delay (median of recent Pdelay_Req measurements), ns.
    pub link_delay_ns: Option<f64>,
    pub foreign_masters: Vec<ForeignMaster>,
    pub nodes: Vec<NodeInfo>,
    pub streams: Vec<StreamInfo>,
    pub link: LinkHealth,
    /// Newest first, the last 200.
    pub events: VecDeque<String>,
    /// Events logged since start, including those dropped from `events`.
    pub events_logged: u64,
    pub tai_now_secs: u64,
    /// Present in monitor mode.
    pub sync: Option<SyncMonitor>,
    /// IEEE 1588 PTP served beside gPTP (--ptp).
    pub ptp1588: Option<Ptp1588Status>,
    /// The clock the engine serves (grandmaster) or keeps (monitor), set
    /// once it is known: the GNSS comparison measures this one.
    pub served_clock: Option<TaiClock>,
    /// Comparison with a GNSS receiver (--pps-compare / --gnss).
    pub gnss: Option<GnssStatus>,
}

/// This host's clock compared with GNSS time.
#[derive(Clone, Default)]
pub struct GnssStatus {
    /// What is compared, e.g. "PPS /dev/pps0 + SBP 10.0.0.5:55555".
    pub source: String,
    pub has_pps: bool,
    pub has_receiver: bool,
    /// "SBP" or "NMEA" once messages arrive.
    pub protocol: Option<&'static str>,
    pub connected: bool,
    /// The receiver reports valid time (fix, or propagated from one).
    pub time_valid: bool,
    pub last_msg: Option<Instant>,
    pub last_pps: Option<Instant>,
    pub pulses: u64,
    /// Local (PTP timescale) minus GNSS time, ns.
    pub offset_ns: Option<f64>,
    /// `offset_ns` is from a PPS edge (µs); else from messages (ms,
    /// includes their latency) or, without messages, only within the
    /// second.
    pub precision: GnssPrecision,
    /// Rate of `offset_ns` over the last minutes, ppm (+: local runs fast).
    pub drift_ppm: Option<f64>,
    /// RMS of the PPS offsets around the drift line, ns.
    pub jitter_ns: Option<f64>,
    /// How late the time messages arrive after the second they name (from
    /// the PPS), ns: a sanity check of the labelling (must stay < 0.5 s).
    pub msg_latency_ns: Option<f64>,
    /// --lock-to-gnss: the state of the servo steering this clock.
    pub lock: Option<GnssLock>,
    /// The servo's frequency correction of the system clock, ppm.
    pub lock_freq_ppm: Option<f64>,
    /// GNSS lost while locked: since when.
    pub holdover_since: Option<Instant>,
    pub error: Option<String>,
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum GnssLock {
    /// No usable GNSS time yet.
    Waiting,
    /// Removing a large offset by a rate change (--gnss-late-fix slew).
    Slewing,
    /// Pulling in a small offset.
    Settling,
    Locked,
    /// GNSS lost: running on the learned rate (announced as clockClass 7).
    Holdover,
    /// GNSS lost longer than --gnss-holdover.
    HoldoverExpired,
    /// Not steering (no permission, or another time service is running).
    Disabled,
}

impl GnssLock {
    pub fn label(&self) -> &'static str {
        match self {
            GnssLock::Waiting => "waiting",
            GnssLock::Slewing => "slewing",
            GnssLock::Settling => "settling",
            GnssLock::Locked => "locked",
            GnssLock::Holdover => "holdover",
            GnssLock::HoldoverExpired => "holdover-expired",
            GnssLock::Disabled => "disabled",
        }
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Default, Debug)]
pub enum GnssPrecision {
    #[default]
    None,
    /// From the time messages only.
    Message,
    /// PPS without messages: the offset is only known modulo 1 s.
    PpsFraction,
    /// PPS edge labelled by a message.
    Pps,
}

impl Status {
    pub fn new(iface: String) -> Self {
        Status {
            role: Role::ActiveGm,
            iface,
            clock_identity: [0; 8],
            priority1: 0,
            priority2: 0,
            clock_class: 0,
            domain: 0,
            time_source_desc: String::new(),
            ts_desc: String::new(),
            ts_hardware: false,
            utc_offset: 0,
            started: Instant::now(),
            handover_deadline: None,
            handover_minutes: None,
            counters: Counters::default(),
            link_delay_ns: None,
            foreign_masters: Vec::new(),
            nodes: Vec::new(),
            streams: Vec::new(),
            link: LinkHealth::default(),
            events: VecDeque::new(),
            events_logged: 0,
            tai_now_secs: 0,
            sync: None,
            ptp1588: None,
            served_clock: None,
            gnss: None,
        }
    }

    pub fn log(&mut self, msg: impl Into<String>) {
        let secs = SystemTime::now()
            .duration_since(UNIX_EPOCH)
            .map(|d| d.as_secs())
            .unwrap_or(0);
        let (h, m, s) = (secs / 3600 % 24, secs / 60 % 60, secs % 60);
        self.events
            .push_front(format!("{h:02}:{m:02}:{s:02}Z  {}", msg.into()));
        self.events.truncate(200);
        self.events_logged += 1;
    }

    /// Events logged after the first `seen` ones, oldest first (those
    /// already dropped from `events` are skipped).
    pub fn events_since(&self, seen: u64) -> impl Iterator<Item = &String> {
        let new = self.events_logged.saturating_sub(seen) as usize;
        self.events.iter().take(new).rev()
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn events_since_survives_the_cap() {
        let mut st = Status::new("eth0".into());
        for i in 0..250 {
            st.log(format!("e{i}"));
        }
        assert_eq!(st.events.len(), 200);
        let seen = st.events_logged;
        st.log("e250");
        st.log("e251");
        let new: Vec<_> = st.events_since(seen).collect();
        assert_eq!(new.len(), 2);
        assert!(new[0].ends_with("e250") && new[1].ends_with("e251"));
        // Dropped events are skipped, the rest come oldest first.
        let all: Vec<_> = st.events_since(0).collect();
        assert_eq!(all.len(), 200);
        assert!(all[0].ends_with("e52"));
    }
}
