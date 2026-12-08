//! Command-line configuration.

use clap::{Parser, ValueEnum};

/// How the slave monitor keeps the Linux system time in sync.
#[derive(ValueEnum, Clone, Copy, Debug, PartialEq, Eq)]
pub enum TimeSync {
    /// gptp-gm keeps the clocks in sync itself — the receiving NIC's
    /// hardware clock (with hardware timestamps), the system clock, and
    /// --sync-phc NICs; replaces ptp4l + phc2sys ("servo" also accepted)
    #[value(alias = "servo")]
    Builtin,
    /// linuxptp (ptp4l + phc2sys, set up with --setup-time-sync) keeps the
    /// NIC hardware clocks and the system clock in sync; gptp-gm monitors
    /// listen-only beside it
    Linuxptp,
    /// NTP (systemd-timesyncd) keeps the system clock; other time services
    /// such as chrony are disabled by --setup-time-sync. The monitor checks
    /// the system clock against the master's UTC
    Ntp,
}

/// --lock-to-gnss: a large offset found while already serving.
#[derive(ValueEnum, Clone, Copy, Debug, PartialEq, Eq)]
pub enum LateFix {
    /// Step the clock once (the slaves see one jump)
    Step,
    /// Change its rate by up to --gnss-max-slew until the offset is gone
    Slew,
}

/// The timescale of the system clock (`--system-clock`).
#[derive(ValueEnum, Clone, Copy, Debug, PartialEq, Eq)]
pub enum SystemClockScale {
    /// UTC, as usual
    Utc,
    /// TAI (UTC + --utc-offset), the PTP timescale
    Tai,
}

/// Transport of the IEEE 1588 PTP served beside gPTP (`--ptp`).
#[derive(ValueEnum, Clone, Copy, Debug, PartialEq, Eq)]
pub enum PtpTransport {
    /// UDP/IPv4 multicast 224.0.1.129, ports 319/320 (most devices)
    Udp,
    /// Ethernet, EtherType 0x88F7 to 01:1B:19:00:00:00
    L2,
}

/// Where the grandmaster's time comes from.
#[derive(ValueEnum, Clone, Copy, Debug, PartialEq, Eq)]
pub enum GmClock {
    /// phc-disciplined with hardware timestamps, system otherwise
    Auto,
    /// The system clock: each hardware stamp is converted with a fresh
    /// NIC/system clock reading (its noise and NTP adjustments reach the
    /// network directly)
    System,
    /// The NIC hardware clock alone: set once from the system clock, then
    /// free-running — smoothest, but drifts from UTC with the NIC's crystal
    Phc,
    /// The NIC hardware clock, steered slowly toward the system clock (like
    /// phc2sys): smooth and on UTC
    PhcDisciplined,
}

/// When headless mode prints the `node:` lines (`--node-log-interval`).
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NodeLog {
    /// All nodes every this many seconds; 0 = never.
    Every(u64),
    /// A node when it appears, when it goes silent or is heard again, and
    /// probe loss or jitter crossing the thresholds.
    Changed,
}

fn parse_positive_ms(s: &str) -> Result<f64, String> {
    match s.parse::<f64>() {
        Ok(v) if v > 0.0 && v <= 60_000.0 => Ok(v),
        _ => Err(format!("expected milliseconds > 0 (up to 60000), got {s}")),
    }
}

fn parse_node_log(s: &str) -> Result<NodeLog, String> {
    if s == "changed" {
        return Ok(NodeLog::Changed);
    }
    s.parse()
        .map(NodeLog::Every)
        .map_err(|_| format!("'{s}' is neither a number of seconds nor 'changed'"))
}

/// gPTP (IEEE 802.1AS) grandmaster with timed handover, and slave monitor.
///
/// Sends Announce + Sync/Follow_Up as forced grandmaster on one interface and
/// answers peer-delay requests. With --handover, announcing stops after the
/// given number of minutes so the automotive Ethernet switch takes over as GM.
/// With --monitor, acts as a passive slave instead and reports jumps and
/// instability in the master's time; --time-sync keeps the system time in
/// sync with the master.
///
/// --setup-time-sync / --remove-time-sync configure the system for that
/// (one-shot, as root) and exit.
#[derive(Parser, Clone, Debug)]
#[command(version, about)]
pub struct Config {
    /// Network interface to serve gPTP on (e.g. eth0)
    #[arg(required_unless_present_any = ["remove_time_sync", "set_system_clock"])]
    pub interface: Option<String>,

    /// Serve time for this many minutes, then hand over to the switch.
    /// Omit to act as grandmaster indefinitely. Fractions allowed (0.5 = 30 s).
    #[arg(long, value_name = "MINUTES", conflicts_with = "monitor")]
    pub handover: Option<f64>,

    /// Slave monitor mode: never announce; follow the best master on the
    /// link and report time steps, spikes, frequency changes, jitter, Sync
    /// loss and GM changes. No clock is adjusted unless --time-sync builtin.
    #[arg(long)]
    pub monitor: bool,

    /// Grandmaster time source (needs hardware timestamps for phc modes)
    #[arg(
        long,
        value_enum,
        value_name = "SOURCE",
        default_value = "auto",
        conflicts_with = "monitor"
    )]
    pub gm_clock: GmClock,

    /// Before announcing, take the time and frequency from a GNSS-locked
    /// master already on the network (clockClass 6 or 7, usually behind the
    /// switch), then take over with our priority — the network stays on
    /// GNSS time instead of jumping to ours. Sets the system clock (needs
    /// CAP_SYS_TIME). Gives up after --seed-wait and announces unseeded.
    #[arg(long, conflicts_with = "monitor")]
    pub seed_from_gnss: bool,

    /// Seconds to wait for a GNSS-locked master with --seed-from-gnss
    #[arg(
        long,
        value_name = "SECONDS",
        default_value_t = 60.0,
        requires = "seed_from_gnss"
    )]
    pub seed_wait: f64,

    /// IEEE 1588 PTP (default profile: two-step, end-to-end delay), for
    /// devices that do not speak gPTP. Grandmaster: also serve it, the same
    /// time from the same clock, beside gPTP while we are grandmaster.
    /// Monitor: watch a 1588 master instead of gPTP
    #[arg(long, value_enum, value_name = "TRANSPORT")]
    pub ptp: Option<PtpTransport>,

    /// 1588 domainNumber (--ptp); the devices' or the master's domain
    #[arg(long, value_name = "N", default_value_t = 0, requires = "ptp")]
    pub ptp_domain: u8,

    /// 1588 log2 Sync interval in seconds (--ptp; 0 = 1 per second)
    #[arg(
        long,
        value_name = "LOG2",
        default_value_t = 0,
        requires = "ptp",
        allow_negative_numbers = true
    )]
    pub ptp_log_sync_interval: i8,

    /// 1588 log2 Announce interval in seconds (--ptp; 1 = every 2 s)
    #[arg(
        long,
        value_name = "LOG2",
        default_value_t = 1,
        requires = "ptp",
        allow_negative_numbers = true
    )]
    pub ptp_log_announce_interval: i8,

    /// Monitor: a deviation from the drift model beyond this is a spike
    /// (one sample) or a step (persistent). Default 1000 ns with hardware
    /// timestamps, 250000 ns with software timestamps.
    #[arg(long, value_name = "NS", requires = "monitor")]
    pub jump_threshold: Option<f64>,

    /// Monitor: a change of the master's frequency beyond this is reported.
    /// Default 100 ppb with hardware timestamps, 5000 ppb with software.
    #[arg(long, value_name = "PPB", requires = "monitor")]
    pub freq_threshold: Option<f64>,

    /// Monitor: on every alarm (step, jitter burst, GM change, Sync loss,
    /// ...) write a per-Sync CSV from ~30 s before to ~10 s after it into
    /// this directory, for offline analysis
    #[arg(long, value_name = "DIR", requires = "monitor")]
    pub capture_dir: Option<String>,

    /// Monitor: send nothing (no peer delay), only listen. Needed when
    /// another gPTP stack such as ptp4l serves the same port — two
    /// responders on one link make the bridge stop sending Sync. Enabled
    /// automatically when ptp4l is running or with --time-sync linuxptp.
    #[arg(long, requires = "monitor")]
    pub listen_only: bool,

    /// Monitor: keep the Linux system time in sync with the master
    #[arg(long, value_name = "MODE", requires = "monitor")]
    pub time_sync: Option<TimeSync>,

    /// Configure this system for --time-sync MODE (default ntp) and exit
    /// (as root), without asking: disables conflicting time services such
    /// as chrony (recorded, restored by --remove-time-sync); ntp enables
    /// systemd-timesyncd; linuxptp also writes the gPTP ptp4l config and
    /// ptp4l/phc2sys systemd units for this interface
    #[arg(
        long,
        value_name = "MODE",
        num_args = 0..=1,
        default_missing_value = "ntp",
        conflicts_with = "remove_time_sync"
    )]
    pub setup_time_sync: Option<TimeSync>,

    /// Also keep this NIC's hardware clock in sync, e.g. a second port used
    /// for sensor timestamps. Repeatable. With --time-sync builtin at runtime,
    /// with --setup-time-sync linuxptp via phc2sys.
    #[arg(long, value_name = "IFACE")]
    pub sync_phc: Vec<String>,

    /// With --setup-time-sync linuxptp: ptp4l neighborPropDelayThresh in ns
    /// (the link is not used above it; 800 is the 802.1AS default)
    #[arg(long, value_name = "NS", default_value_t = 800)]
    pub neighbor_prop_delay_thresh: u32,

    /// Undo --setup-time-sync: stop and remove the units and config it
    /// created and re-enable the time services it disabled; then exit
    #[arg(long)]
    pub remove_time_sync: bool,

    /// With --setup-time-sync / --remove-time-sync: print what would be
    /// done (files, systemctl commands) without changing anything
    #[arg(long)]
    pub dry_run: bool,

    /// grandmasterPriority1 — lower wins the BMCA; 1 outranks any default
    /// device (switches/endpoints typically use 246-255)
    #[arg(long, default_value_t = 1)]
    pub priority1: u8,

    /// grandmasterPriority2 (tie-breaker after clock quality)
    #[arg(long, default_value_t = 1)]
    pub priority2: u8,

    /// clockClass advertised in Announce (248 = default, free-running)
    #[arg(long, default_value_t = 248)]
    pub clock_class: u8,

    /// clockAccuracy advertised in Announce (0xFE = unknown)
    #[arg(long, default_value_t = 0xFE)]
    pub clock_accuracy: u8,

    /// offsetScaledLogVariance advertised in Announce
    #[arg(long, default_value_t = 0x4E5D)]
    pub variance: u16,

    /// timeSource advertised in Announce (0xA0 = internal oscillator,
    /// 0x20 = GPS, 0x50 = NTP)
    #[arg(long, default_value_t = 0xA0)]
    pub time_source: u8,

    /// gPTP domain number
    #[arg(long, default_value_t = 0)]
    pub domain: u8,

    /// log2 of the Sync interval in seconds (-3 = 8 per second, gPTP default)
    #[arg(long, default_value_t = -3)]
    pub log_sync_interval: i8,

    /// log2 of the Announce interval in seconds (0 = 1 per second, gPTP
    /// default). Other devices time out a GM after 3 Announce intervals, so a
    /// slower rate also delays the takeover after a handover or failure.
    #[arg(
        long,
        value_name = "LOG2",
        default_value_t = 0,
        allow_negative_numbers = true,
        value_parser = clap::value_parser!(i8).range(-3..=4)
    )]
    pub log_announce_interval: i8,

    /// log2 of the Pdelay_Req interval in seconds (0 = 1 per second, gPTP
    /// default), for the peer-delay measurement to the neighbor. Requests
    /// from the neighbor are answered regardless.
    #[arg(
        long,
        value_name = "LOG2",
        default_value_t = 0,
        allow_negative_numbers = true,
        value_parser = clap::value_parser!(i8).range(-3..=5)
    )]
    pub log_pdelay_req_interval: i8,

    /// UTC-to-TAI offset in seconds, used when the kernel TAI offset is unset
    #[arg(long, default_value_t = 37)]
    pub utc_offset: i16,

    /// Grandmaster: the timescale of the system clock. tai: it already
    /// holds TAI (set with --set-system-clock tai) and is served unchanged;
    /// Announce still carries the UTC offset
    #[arg(
        long,
        value_enum,
        value_name = "SCALE",
        default_value = "utc",
        conflicts_with = "monitor"
    )]
    pub system_clock: SystemClockScale,

    /// Step the system clock to this timescale and exit (as root): tai adds
    /// --utc-offset once (recorded in /run, so repeated calls and reboots do
    /// not add it twice), utc undoes the recorded step
    #[arg(long, value_enum, value_name = "SCALE", conflicts_with_all = ["remove_time_sync", "setup_time_sync"])]
    pub set_system_clock: Option<SystemClockScale>,

    /// With --set-system-clock: the clock was just set to UTC (e.g. by
    /// NTP), so an earlier step no longer applies
    #[arg(long, requires = "set_system_clock")]
    pub clock_just_set: bool,

    /// Do not use NIC hardware timestamping even if available
    #[arg(long)]
    pub force_sw_timestamps: bool,

    /// Fault injection for tests: serve time this many seconds off
    /// (fractions allowed, negative = behind)
    #[arg(long, value_name = "SECONDS", default_value_t = 0.0, hide = true)]
    pub time_error: f64,

    /// Actively ARP-sweep this subnet (e.g. 10.0.0.0/24, max /22) to find
    /// nodes that never talk on their own
    #[arg(long, value_name = "CIDR")]
    pub scan_subnet: Option<String>,

    /// Disable the node inventory (passive discovery + ICMP/ARP latency probes)
    #[arg(long)]
    pub no_inventory: bool,

    /// Inventory: probe each node (ICMP echo + ARP request) every this many
    /// seconds
    #[arg(
        long,
        value_name = "SECS",
        default_value_t = 1,
        value_parser = clap::value_parser!(u64).range(1..=3600)
    )]
    pub probe_interval: u64,

    /// Names file for the inventory: one "<mac|ip> = <display name>" per
    /// line. Curated names always win over discovered ones.
    #[arg(long, value_name = "FILE")]
    pub names: Option<String>,

    /// Append a JSONL metrics snapshot (gPTP counters, link errors, nodes,
    /// streams) to this file every 5 s, for offline fault correlation
    #[arg(long, value_name = "FILE")]
    pub log_metrics: Option<String>,

    /// Compare this host's clock (the served time on a grandmaster) with
    /// the PPS of a GNSS receiver on this PPS device (e.g. /dev/pps0 from
    /// the pps-gpio overlay): µs-accurate offset within the second. The
    /// whole seconds come from --gnss
    #[arg(long, value_name = "DEV")]
    pub pps_compare: Option<String>,

    /// GNSS receiver whose time messages label the PPS edges (or, without
    /// --pps-compare, give a ms-accurate offset): TCP host[:port], default
    /// port 55555 (Swift Navigation SBP; NMEA ZDA/RMC also understood)
    #[arg(long, value_name = "HOST[:PORT]")]
    pub gnss: Option<String>,

    /// Grandmaster: steer the system clock to the GNSS (the PPS, labelled
    /// by --gnss): stepped once, then a slow servo on its rate; holdover
    /// with the learned rate while GNSS is lost. Announces clockClass 6
    /// (locked) / 7 (holdover) and timeSource GPS. Needs CAP_SYS_TIME
    #[arg(
        long,
        requires_all = ["pps_compare", "gnss"],
        conflicts_with_all = ["monitor", "seed_from_gnss"]
    )]
    pub lock_to_gnss: bool,

    /// --lock-to-gnss: at startup, stay silent until locked to GNSS, at
    /// most this many seconds (0 = announce at once); then announce with
    /// the current time and lock later (see --gnss-late-fix)
    #[arg(
        long,
        value_name = "SECS",
        default_value_t = 300,
        requires = "lock_to_gnss",
        value_parser = clap::value_parser!(u64).range(0..=86400)
    )]
    pub gnss_wait: u64,

    /// --lock-to-gnss: when GNSS time comes (back) while already serving and
    /// the clock is more than --gnss-step-threshold off: step = one jump,
    /// the slaves follow at once; slew = no jump, the rate is changed by up
    /// to --gnss-max-slew until the offset is gone (1 s takes 10000 s at
    /// 100 ppm)
    #[arg(
        long,
        value_enum,
        value_name = "MODE",
        default_value = "step",
        requires = "lock_to_gnss"
    )]
    pub gnss_late_fix: LateFix,

    /// --lock-to-gnss: offsets above this (ms) are stepped or slewed (see
    /// --gnss-late-fix); below it, the servo pulls them in
    #[arg(
        long,
        value_name = "MS",
        default_value_t = 1.0,
        requires = "lock_to_gnss",
        value_parser = parse_positive_ms
    )]
    pub gnss_step_threshold: f64,

    /// --lock-to-gnss: largest rate change used for slewing, ppm (gPTP
    /// clocks must stay within ±100 ppm)
    #[arg(
        long,
        value_name = "PPM",
        default_value_t = 100,
        requires = "lock_to_gnss",
        value_parser = clap::value_parser!(u32).range(1..=500)
    )]
    pub gnss_max_slew: u32,

    /// --lock-to-gnss: after losing GNSS, announce holdover (clockClass 7)
    /// for this many seconds, then the configured --clock-class
    #[arg(
        long,
        value_name = "SECS",
        default_value_t = 3600,
        requires = "lock_to_gnss",
        value_parser = clap::value_parser!(u64).range(0..=604800)
    )]
    pub gnss_holdover: u64,

    /// Log the offset to GNSS time and the drift as an event every this
    /// many seconds (0 = only changes)
    #[arg(
        long,
        value_name = "SECS",
        default_value_t = 60,
        value_parser = clap::value_parser!(u64).range(0..=86400)
    )]
    pub gnss_log_interval: u64,

    /// Run without the TUI and log status lines to stdout instead. Events
    /// (ALARM, WARNING, ...) are printed as they happen
    #[arg(long)]
    pub no_tui: bool,

    /// --no-tui: print the status lines (status:, sync:, clock:, ...) every
    /// this many seconds
    #[arg(
        long,
        value_name = "SECS",
        default_value_t = 5,
        value_parser = clap::value_parser!(u64).range(1..=86400)
    )]
    pub status_interval: u64,

    /// --no-tui: print the node: lines of the inventory every this many
    /// seconds (default: the status interval; 0 = never), or "changed": a
    /// node only when it appears, its IP or name changes, it goes silent
    /// (nothing heard for 120 s) or is heard again, or its probe loss or
    /// jitter (> 1 ms) starts or ends
    #[arg(long, value_name = "SECS|changed", value_parser = parse_node_log)]
    pub node_log_interval: Option<NodeLog>,
}

impl Config {
    /// The network interface; present unless only --remove-time-sync runs.
    pub fn iface(&self) -> &str {
        self.interface.as_deref().unwrap_or("")
    }
}
