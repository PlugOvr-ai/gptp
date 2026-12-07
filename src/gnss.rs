//! Compare this host's clock with a GNSS receiver (--pps-compare, --gnss).
//!
//! The receiver's PPS marks the start of each GPS second to tens of ns; the
//! kernel timestamps the edge with CLOCK_REALTIME (pps-gpio: a few µs of
//! interrupt latency). That gives the offset within the second. Which
//! second it was comes from the receiver's time messages (SBP MSG_GPS_TIME,
//! or NMEA ZDA/RMC) over TCP: they arrive some ms late, which is fine for
//! picking the whole second. Without a PPS the messages alone give a
//! ms-accurate offset (it includes their latency).
//!
//! Everything is compared on the PTP timescale: the time this host serves
//! (grandmaster, also a NIC clock) or keeps (monitor), against GNSS time
//! converted to TAI (GPS + 19 s; NMEA UTC + the UTC offset).

use std::collections::VecDeque;
use std::io::Read;
use std::net::{TcpStream, ToSocketAddrs};
use std::os::fd::AsRawFd;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::clock::TaiClock;
use crate::config::Config;
use crate::monitor::fmt_ns;
use crate::state::{GnssPrecision, GnssStatus, Status};

const NS: i128 = 1_000_000_000;
/// Default TCP port of Swift Navigation receivers (SBP).
const DEFAULT_PORT: u16 = 55555;
/// PTP time (TAI, s since 1970) at the GPS epoch, 1980-01-06 00:00:00 GPS.
const GPS_EPOCH_TAI: i128 = 315_964_800 + 19;
/// Drift and jitter are fitted over this window.
const WINDOW: Duration = Duration::from_secs(600);
/// Coarse (message) offsets kept for labelling PPS edges.
const COARSE_KEEP: Duration = Duration::from_secs(10);
/// No PPS edge for this long: lost (the receiver sends one per second).
const PPS_LOST: Duration = Duration::from_secs(3);
/// No valid time message for this long: no time from the receiver.
const MSG_LOST: Duration = Duration::from_secs(5);

/// Start the comparison threads, if configured.
pub fn start(
    cfg: &Config,
    clock: TaiClock,
    state: &Arc<Mutex<Status>>,
    quit: &Arc<AtomicBool>,
) -> Vec<JoinHandle<()>> {
    if cfg.pps_compare.is_none() && cfg.gnss.is_none() {
        return Vec::new();
    }
    let mut source = Vec::new();
    if let Some(p) = &cfg.pps_compare {
        source.push(format!("PPS {p}"));
    }
    if let Some(g) = &cfg.gnss {
        source.push(with_port(g));
    }
    state.lock().unwrap().gnss = Some(GnssStatus {
        source: source.join(" + "),
        has_pps: cfg.pps_compare.is_some(),
        has_receiver: cfg.gnss.is_some(),
        ..Default::default()
    });
    let shared = Arc::new(Mutex::new(Shared {
        coarse: VecDeque::new(),
        tracker: Tracker::new(Duration::from_secs(cfg.gnss_log_interval)),
        last_pps: None,
    }));
    let mut threads = Vec::new();
    if let Some(dev) = cfg.pps_compare.clone() {
        let (state, quit, shared) = (Arc::clone(state), Arc::clone(quit), Arc::clone(&shared));
        threads.push(thread::spawn(move || {
            pps_loop(&dev, clock, &state, &quit, &shared)
        }));
    }
    if let Some(addr) = cfg.gnss.clone() {
        let (state, quit) = (Arc::clone(state), Arc::clone(quit));
        threads.push(thread::spawn(move || {
            msg_loop(&with_port(&addr), clock, &state, &quit, &shared)
        }));
    }
    threads
}

fn with_port(addr: &str) -> String {
    let has_port = match addr.rsplit_once(':') {
        Some((h, p)) => p.parse::<u16>().is_ok() && (!h.contains(':') || h.ends_with(']')),
        None => false,
    };
    if has_port {
        addr.to_string()
    } else if addr.contains(':') && !addr.starts_with('[') {
        format!("[{addr}]:{DEFAULT_PORT}")
    } else {
        format!("{addr}:{DEFAULT_PORT}")
    }
}

/// The served clock (once the engine has set it up), else the base clock.
fn served(state: &Mutex<Status>, base: TaiClock) -> TaiClock {
    state.lock().unwrap().served_clock.unwrap_or(base)
}

fn realtime_ns() -> i128 {
    let mut ts = libc::timespec {
        tv_sec: 0,
        tv_nsec: 0,
    };
    unsafe { libc::clock_gettime(libc::CLOCK_REALTIME, &mut ts) };
    ts.tv_sec as i128 * NS + ts.tv_nsec as i128
}

struct Shared {
    /// (received, local − GNSS time) of valid time messages.
    coarse: VecDeque<(Instant, i128)>,
    tracker: Tracker,
    last_pps: Option<Instant>,
}

impl Shared {
    /// Smallest coarse offset received within `window`: the one with the
    /// least message latency.
    fn best_coarse(&self, now: Instant, window: Duration) -> Option<i128> {
        self.coarse
            .iter()
            .filter(|(t, _)| now.duration_since(*t) <= window)
            .map(|&(_, c)| c)
            .min()
    }

    fn pps_active(&self, now: Instant) -> bool {
        self.last_pps
            .is_some_and(|t| now.duration_since(t) < PPS_LOST)
    }
}

/// The local time at a PPS edge minus GNSS time, from the edge's position
/// within the local second (`edge_ns`, local timescale) and, if known, a
/// coarse offset from the time messages (< 0.5 s off).
fn pps_offset(edge_ns: i128, coarse: Option<i128>) -> (i128, GnssPrecision) {
    let mut frac = edge_ns.rem_euclid(NS);
    if frac >= NS / 2 {
        frac -= NS;
    }
    match coarse {
        Some(c) => {
            let secs = (c - frac + NS / 2).div_euclid(NS);
            (frac + secs * NS, GnssPrecision::Pps)
        }
        None => (frac, GnssPrecision::PpsFraction),
    }
}

// ---------------------------------------------------------------- tracker

/// Fits the offsets over time: drift (ppm), jitter, steps, periodic log.
struct Tracker {
    start: Instant,
    /// (s since start, offset ns)
    samples: VecDeque<(f64, f64)>,
    precision: GnssPrecision,
    log_interval: Duration,
    last_log: Option<Instant>,
}

#[derive(Debug, PartialEq)]
struct Fit {
    ppm: f64,
    rms_ns: f64,
    /// Fitted offset at the last sample, ns.
    at_last: f64,
    slope: f64,
}

impl Tracker {
    fn new(log_interval: Duration) -> Self {
        Tracker {
            start: Instant::now(),
            samples: VecDeque::new(),
            precision: GnssPrecision::None,
            log_interval,
            last_log: None,
        }
    }

    /// Add an offset; returns the events to log.
    fn add(
        &mut self,
        now: Instant,
        offset_ns: i128,
        precision: GnssPrecision,
        g: &mut GnssStatus,
    ) -> Vec<String> {
        let mut events = Vec::new();
        let t = now.duration_since(self.start).as_secs_f64();
        let mut y = offset_ns as f64;
        if precision != self.precision {
            events.push(format!(
                "GNSS: offset {} ({})",
                fmt_ns(y),
                precision_label(precision)
            ));
            self.samples.clear();
            self.precision = precision;
            self.last_log = Some(now);
        } else if let Some(&(t0, y0)) = self.samples.back() {
            if precision == GnssPrecision::PpsFraction {
                // Only known modulo 1 s: keep it continuous across ±0.5 s.
                y += ((y0 - y) / 1e9).round() * 1e9;
            }
            let fit = fit(&self.samples, 10.0);
            let expected = fit.as_ref().map_or(y0, |f| f.at_last + f.slope * (t - t0));
            let limit = match precision {
                GnssPrecision::Message => 50e6,
                _ => 1e6,
            };
            if (y - expected).abs() > limit {
                events.push(format!(
                    "GNSS: local clock stepped by {} — offset now {}",
                    fmt_ns(y - expected),
                    fmt_ns(y)
                ));
                self.samples.clear();
            }
        }
        self.samples.push_back((t, y));
        while self
            .samples
            .front()
            .is_some_and(|&(t0, _)| t - t0 > WINDOW.as_secs_f64())
        {
            self.samples.pop_front();
        }
        // Message latency varies by ms: their drift needs a longer base.
        let min_span = if precision == GnssPrecision::Message {
            60.0
        } else {
            10.0
        };
        let fit = fit(&self.samples, min_span);
        g.offset_ns = Some(y);
        g.precision = precision;
        g.drift_ppm = fit.as_ref().map(|f| f.ppm);
        g.jitter_ns = fit
            .as_ref()
            .filter(|_| precision != GnssPrecision::Message)
            .map(|f| f.rms_ns);
        if !self.log_interval.is_zero()
            && self
                .last_log
                .is_none_or(|l| now.duration_since(l) >= self.log_interval)
        {
            self.last_log = Some(now);
            events.push(format!("GNSS: {}", summary(g)));
        }
        events
    }
}

/// Least-squares line through the samples (needs `min_span` s of them).
fn fit(samples: &VecDeque<(f64, f64)>, min_span: f64) -> Option<Fit> {
    let n = samples.len() as f64;
    let (first, last) = (samples.front()?, samples.back()?);
    if samples.len() < 5 || last.0 - first.0 < min_span {
        return None;
    }
    let mt = samples.iter().map(|s| s.0).sum::<f64>() / n;
    let my = samples.iter().map(|s| s.1).sum::<f64>() / n;
    let (mut stt, mut sty) = (0.0, 0.0);
    for &(t, y) in samples {
        stt += (t - mt) * (t - mt);
        sty += (t - mt) * (y - my);
    }
    let slope = sty / stt;
    let rss: f64 = samples
        .iter()
        .map(|&(t, y)| (y - my - slope * (t - mt)).powi(2))
        .sum();
    Some(Fit {
        ppm: slope / 1e3,
        rms_ns: (rss / n).sqrt(),
        at_last: my + slope * (last.0 - mt),
        slope,
    })
}

fn precision_label(p: GnssPrecision) -> &'static str {
    match p {
        GnssPrecision::None => "none",
        GnssPrecision::Message => "from time messages, includes their latency",
        GnssPrecision::PpsFraction => "PPS only: within the second, whole seconds unknown",
        GnssPrecision::Pps => "PPS",
    }
}

/// One-line summary for the log: offset, drift, jitter.
pub fn summary(g: &GnssStatus) -> String {
    let Some(off) = g.offset_ns else {
        return "no offset yet".into();
    };
    let mut s = format!("offset {}", fmt_ns(off));
    match g.precision {
        GnssPrecision::Message => s.push_str(" (messages)"),
        GnssPrecision::PpsFraction => s.push_str(" (mod 1 s)"),
        _ => {}
    }
    if let Some(d) = g.drift_ppm {
        s.push_str(&format!(", drift {d:+.3} ppm"));
    }
    if let Some(j) = g.jitter_ns {
        s.push_str(&format!(", jitter {}", fmt_ns(j).trim_start_matches('+')));
    }
    if let Some(l) = g.msg_latency_ns {
        s.push_str(&format!(", msg latency {}", fmt_ns(l)));
    }
    s
}

fn with_gnss(state: &Mutex<Status>, f: impl FnOnce(&mut GnssStatus) -> Option<String>) {
    let mut st = state.lock().unwrap();
    if let Some(e) = st.gnss.as_mut().and_then(f) {
        st.log(e);
    }
}

/// Sleep up to `d`, returning early (true) when quitting.
fn sleep_or_quit(d: Duration, quit: &AtomicBool) -> bool {
    let end = Instant::now() + d;
    while Instant::now() < end {
        if quit.load(Ordering::SeqCst) {
            return true;
        }
        thread::sleep(Duration::from_millis(100));
    }
    quit.load(Ordering::SeqCst)
}

// -------------------------------------------------------------------- PPS

#[repr(C)]
#[derive(Default, Clone, Copy)]
struct PpsKtime {
    sec: i64,
    nsec: i32,
    flags: u32,
}

#[repr(C)]
#[derive(Default)]
struct PpsKinfo {
    assert_sequence: u32,
    clear_sequence: u32,
    assert_tu: PpsKtime,
    clear_tu: PpsKtime,
    current_mode: i32,
}

#[repr(C)]
#[derive(Default)]
struct PpsFdata {
    info: PpsKinfo,
    timeout: PpsKtime,
}

/// `_IOWR('p', 0xa4, struct pps_fdata *)`: the size field is a pointer's.
const PPS_FETCH: u32 =
    (3 << 30) | ((std::mem::size_of::<usize>() as u32) << 16) | ((b'p' as u32) << 8) | 0xa4;

/// Wait up to 2 s for the next PPS event. Ok(None) on timeout, else the
/// assert sequence number and CLOCK_REALTIME timestamp (ns).
fn pps_fetch(fd: i32) -> std::io::Result<Option<(u32, i128)>> {
    let mut d = PpsFdata {
        timeout: PpsKtime {
            sec: 2,
            ..Default::default()
        },
        ..Default::default()
    };
    if unsafe { libc::ioctl(fd, PPS_FETCH as _, &mut d as *mut PpsFdata) } < 0 {
        let e = std::io::Error::last_os_error();
        return match e.raw_os_error() {
            Some(libc::ETIMEDOUT) | Some(libc::EINTR) => Ok(None),
            _ => Err(e),
        };
    }
    let ts = d.info.assert_tu;
    Ok(Some((
        d.info.assert_sequence,
        ts.sec as i128 * NS + ts.nsec as i128,
    )))
}

fn pps_loop(
    dev: &str,
    base: TaiClock,
    state: &Mutex<Status>,
    quit: &AtomicBool,
    shared: &Mutex<Shared>,
) {
    let mut last_err = String::new();
    while !quit.load(Ordering::SeqCst) {
        let err = match std::fs::File::open(dev) {
            Ok(f) => match pps_read(&f, base, state, quit, shared) {
                Ok(()) => return,
                Err(e) => format!("PPS {dev}: {e}"),
            },
            Err(e) => format!("PPS {dev}: {e}"),
        };
        if err != last_err {
            with_gnss(state, |g| {
                g.error = Some(err.clone());
                Some(format!("GNSS: {err} — retrying"))
            });
            last_err = err;
        }
        if sleep_or_quit(Duration::from_secs(10), quit) {
            return;
        }
    }
}

fn pps_read(
    f: &std::fs::File,
    base: TaiClock,
    state: &Mutex<Status>,
    quit: &AtomicBool,
    shared: &Mutex<Shared>,
) -> std::io::Result<()> {
    let mut last_seq = None;
    let mut present = false;
    let opened = Instant::now();
    let mut warned = false;
    while !quit.load(Ordering::SeqCst) {
        let now = Instant::now();
        let Some((seq, edge_real)) = pps_fetch(f.as_raw_fd())? else {
            if !present && !warned && now.duration_since(opened) >= PPS_LOST {
                warned = true;
                with_gnss(state, |_| {
                    Some(
                        "GNSS: no PPS edges yet — check the wiring, the receiver's PPS \
                         setting and the pps-gpio overlay (ppstest)"
                            .to_string(),
                    )
                });
            }
            if present && !shared.lock().unwrap().pps_active(now) {
                present = false;
                with_gnss(state, |_| {
                    Some("GNSS: PPS lost — no edge for 3 s".to_string())
                });
            }
            continue;
        };
        // A clear edge (if captured) also wakes the fetch.
        if last_seq == Some(seq) || edge_real == 0 {
            continue;
        }
        last_seq = Some(seq);
        let edge = served(state, base).served_ns_at_realtime(edge_real);
        let mut sh = shared.lock().unwrap();
        sh.last_pps = Some(now);
        let coarse = sh.best_coarse(now, COARSE_KEEP);
        let (offset, precision) = pps_offset(edge, coarse);
        let mut st = state.lock().unwrap();
        let Some(g) = st.gnss.as_mut() else {
            return Ok(());
        };
        g.last_pps = Some(now);
        g.pulses += 1;
        g.error = None;
        g.msg_latency_ns = coarse.map(|c| (c - offset) as f64);
        let mut events = sh.tracker.add(now, offset, precision, g);
        drop(sh);
        if !present {
            present = true;
            events.insert(0, "GNSS: PPS edges arriving".to_string());
        }
        for e in events {
            st.log(e);
        }
    }
    Ok(())
}

// --------------------------------------------------------- time messages

fn msg_loop(
    addr: &str,
    base: TaiClock,
    state: &Mutex<Status>,
    quit: &AtomicBool,
    shared: &Mutex<Shared>,
) {
    let mut last_err = String::new();
    while !quit.load(Ordering::SeqCst) {
        let err = match connect(addr) {
            Ok(s) => {
                last_err.clear();
                with_gnss(state, |g| {
                    g.connected = true;
                    g.error = None;
                    Some(format!("GNSS: connected to {addr}"))
                });
                let e = msg_read(s, base, state, quit, shared);
                with_gnss(state, |g| {
                    g.connected = false;
                    g.time_valid = false;
                    (!quit.load(Ordering::SeqCst))
                        .then(|| format!("GNSS: connection to {addr} lost: {e}"))
                });
                if quit.load(Ordering::SeqCst) {
                    return;
                }
                format!("{addr}: {e}")
            }
            Err(e) => format!("{addr}: {e}"),
        };
        if err != last_err {
            with_gnss(state, |g| {
                g.error = Some(err.clone());
                Some(format!("GNSS: {err} — retrying"))
            });
            last_err = err;
        }
        if sleep_or_quit(Duration::from_secs(5), quit) {
            return;
        }
    }
}

fn connect(addr: &str) -> std::io::Result<TcpStream> {
    let mut last = std::io::Error::other("no address");
    for a in addr.to_socket_addrs()? {
        match TcpStream::connect_timeout(&a, Duration::from_secs(3)) {
            Ok(s) => {
                s.set_read_timeout(Some(Duration::from_secs(1)))?;
                return Ok(s);
            }
            Err(e) => last = e,
        }
    }
    Err(last)
}

/// Read time messages until the connection fails; returns why.
fn msg_read(
    mut s: TcpStream,
    base: TaiClock,
    state: &Mutex<Status>,
    quit: &AtomicBool,
    shared: &Mutex<Shared>,
) -> String {
    let mut parser = Parser::new(served(state, base).utc_offset());
    let mut buf = [0u8; 4096];
    let mut last_valid: Option<Instant> = None;
    let mut last_any = Instant::now();
    let mut valid = false;
    let mut last_fed: Option<Instant> = None;
    while !quit.load(Ordering::SeqCst) {
        let n = match s.read(&mut buf) {
            Ok(0) => return "closed by the receiver".into(),
            Ok(n) => n,
            Err(e)
                if matches!(
                    e.kind(),
                    std::io::ErrorKind::WouldBlock | std::io::ErrorKind::TimedOut
                ) =>
            {
                0
            }
            Err(e) => return e.to_string(),
        };
        let now = Instant::now();
        let recv = served(state, base).served_ns_at_realtime(realtime_ns());
        let msgs = parser.push(&buf[..n]);
        if !msgs.is_empty() {
            last_any = now;
        }
        let mut sh = shared.lock().unwrap();
        for m in &msgs {
            if m.valid {
                last_valid = Some(now);
                sh.coarse.push_back((now, recv - m.tai_ns));
            }
        }
        while sh
            .coarse
            .front()
            .is_some_and(|(t, _)| now.duration_since(*t) > COARSE_KEEP)
        {
            sh.coarse.pop_front();
        }
        let now_valid = last_valid.is_some_and(|t| now.duration_since(t) < MSG_LOST);
        // Without PPS edges, the messages give the offset, once a second.
        let mut events = Vec::new();
        let feed = now_valid
            && !sh.pps_active(now)
            && last_fed.is_none_or(|t| now.duration_since(t) >= Duration::from_secs(1));
        let mut st = state.lock().unwrap();
        let Some(g) = st.gnss.as_mut() else {
            return "stopped".into();
        };
        if let Some(m) = msgs.last() {
            g.protocol = Some(m.protocol);
            g.last_msg = Some(now);
        }
        if now_valid != valid {
            valid = now_valid;
            g.time_valid = valid;
            events.push(if valid {
                format!("GNSS: receiver time valid ({})", g.protocol.unwrap_or("?"))
            } else {
                "GNSS: receiver time not valid (no fix?) — PPS edges are not labelled".into()
            });
        }
        if feed {
            if let Some(c) = sh.best_coarse(now, Duration::from_secs(1)) {
                last_fed = Some(now);
                g.msg_latency_ns = None;
                events.extend(sh.tracker.add(now, c, GnssPrecision::Message, g));
            }
        }
        drop(sh);
        for e in events {
            st.log(e);
        }
        drop(st);
        if now.duration_since(last_any) > Duration::from_secs(10) {
            return "no time messages for 10 s (SBP MSG_GPS_TIME or NMEA ZDA/RMC)".into();
        }
    }
    "stopped".into()
}

// ----------------------------------------------------------------- parser

#[derive(Debug, PartialEq)]
struct TimeMsg {
    /// The time the message names, PTP timescale (TAI), ns.
    tai_ns: i128,
    valid: bool,
    protocol: &'static str,
}

/// Finds SBP frames and NMEA sentences in a byte stream.
struct Parser {
    buf: Vec<u8>,
    utc_offset: i64,
}

const SBP_PREAMBLE: u8 = 0x55;
const SBP_GPS_TIME: u16 = 0x0102;
const SBP_GPS_TIME_GNSS: u16 = 0x0104;

impl Parser {
    fn new(utc_offset: i16) -> Self {
        Parser {
            buf: Vec::new(),
            utc_offset: utc_offset as i64,
        }
    }

    fn push(&mut self, data: &[u8]) -> Vec<TimeMsg> {
        self.buf.extend_from_slice(data);
        let mut out = Vec::new();
        let mut i = 0;
        while i < self.buf.len() {
            match self.scan(&self.buf[i..]) {
                Scan::Frame(len, msg) => {
                    out.extend(msg);
                    i += len;
                }
                Scan::Invalid => i += 1,
                // A start byte inside other data can look like a frame
                // that is not complete yet: skip it if a complete frame
                // follows.
                Scan::Incomplete => match (i + 1..self.buf.len())
                    .find(|&j| matches!(self.scan(&self.buf[j..]), Scan::Frame(..)))
                {
                    Some(j) => i = j,
                    None => break,
                },
            }
        }
        self.buf.drain(..i);
        out
    }

    /// The frame (SBP, CRC checked) or sentence (NMEA, checksum checked)
    /// at the start of `b`.
    fn scan(&self, b: &[u8]) -> Scan {
        match b[0] {
            SBP_PREAMBLE => {
                if b.len() < 6 {
                    return Scan::Incomplete;
                }
                let total = 6 + b[5] as usize + 2;
                if b.len() < total {
                    return Scan::Incomplete;
                }
                let crc = u16::from_le_bytes([b[total - 2], b[total - 1]]);
                if crc16(&b[1..total - 2]) != crc {
                    return Scan::Invalid;
                }
                let typ = u16::from_le_bytes([b[1], b[2]]);
                Scan::Frame(total, sbp_time(typ, &b[6..total - 2]))
            }
            b'$' => match b.iter().take(NMEA_MAX).position(|&c| c == b'\n') {
                Some(end) => match std::str::from_utf8(&b[..end]) {
                    Ok(l) if nmea_checksum_ok(l.trim_end()) => {
                        Scan::Frame(end + 1, nmea_time(l.trim_end(), self.utc_offset))
                    }
                    _ => Scan::Invalid,
                },
                None if b.len() < NMEA_MAX => Scan::Incomplete,
                None => Scan::Invalid,
            },
            _ => Scan::Invalid,
        }
    }
}

enum Scan {
    /// Length, and the time if it is a time message.
    Frame(usize, Option<TimeMsg>),
    Incomplete,
    Invalid,
}

/// Longest NMEA sentence accepted (the standard allows 82 bytes).
const NMEA_MAX: usize = 120;

fn nmea_checksum_ok(line: &str) -> bool {
    let Some((body, cs)) = line.strip_prefix('$').and_then(|b| b.split_once('*')) else {
        return false;
    };
    cs.get(..2)
        .and_then(|c| u8::from_str_radix(c, 16).ok())
        .is_some_and(|c| body.bytes().fold(0, |a, b| a ^ b) == c)
}

/// CRC-16-CCITT (XMODEM: poly 0x1021, init 0), as used by SBP.
fn crc16(data: &[u8]) -> u16 {
    let mut crc: u16 = 0;
    for &b in data {
        crc ^= (b as u16) << 8;
        for _ in 0..8 {
            crc = if crc & 0x8000 != 0 {
                (crc << 1) ^ 0x1021
            } else {
                crc << 1
            };
        }
    }
    crc
}

/// MSG_GPS_TIME(_GNSS): wn u16, tow u32 ms, ns_residual i32, flags u8.
fn sbp_time(typ: u16, p: &[u8]) -> Option<TimeMsg> {
    if (typ != SBP_GPS_TIME && typ != SBP_GPS_TIME_GNSS) || p.len() < 11 {
        return None;
    }
    let wn = u16::from_le_bytes([p[0], p[1]]) as i128;
    let tow_ms = u32::from_le_bytes([p[2], p[3], p[4], p[5]]) as i128;
    let residual = i32::from_le_bytes([p[6], p[7], p[8], p[9]]) as i128;
    Some(TimeMsg {
        tai_ns: (GPS_EPOCH_TAI + wn * 604_800) * NS + tow_ms * 1_000_000 + residual,
        valid: p[10] & 0x07 != 0,
        protocol: "SBP",
    })
}

/// $--ZDA,hhmmss.ss,dd,mm,yyyy,... or $--RMC,hhmmss.ss,A,...,ddmmyy,...
fn nmea_time(line: &str, utc_offset: i64) -> Option<TimeMsg> {
    let (body, _) = line.strip_prefix('$')?.split_once('*')?;
    let f: Vec<&str> = body.split(',').collect();
    let kind = f[0].get(2..)?;
    let (time, (y, m, d), valid) = match kind {
        "ZDA" if f.len() >= 5 => (
            f[1],
            (f[4].parse().ok()?, f[3].parse().ok()?, f[2].parse().ok()?),
            true,
        ),
        "RMC" if f.len() >= 10 => {
            let dt = f[9];
            if dt.len() != 6 {
                return None;
            }
            (
                f[1],
                (
                    2000 + dt[4..6].parse::<i64>().ok()?,
                    dt[2..4].parse().ok()?,
                    dt[0..2].parse().ok()?,
                ),
                f[2] == "A",
            )
        }
        _ => return None,
    };
    if time.len() < 6 || !time.is_char_boundary(6) {
        return None;
    }
    let (hh, mm, ss): (i64, i64, i64) = (
        time[0..2].parse().ok()?,
        time[2..4].parse().ok()?,
        time[4..6].parse().ok()?,
    );
    let frac_ns = match time.get(6..) {
        Some(fr) if fr.len() > 1 => (fr.parse::<f64>().ok()? * 1e9).round() as i128,
        _ => 0,
    };
    let unix = days_from_civil(y, m, d) * 86_400 + hh * 3600 + mm * 60 + ss;
    Some(TimeMsg {
        tai_ns: (unix + utc_offset) as i128 * NS + frac_ns,
        valid,
        protocol: "NMEA",
    })
}

/// Days since 1970-01-01 of a proleptic Gregorian date.
fn days_from_civil(y: i64, m: i64, d: i64) -> i64 {
    let y = if m <= 2 { y - 1 } else { y };
    let era = y.div_euclid(400);
    let yoe = y - era * 400;
    let mp = (m + 9) % 12;
    let doy = (153 * mp + 2) / 5 + d - 1;
    let doe = yoe * 365 + yoe / 4 - yoe / 100 + doy;
    era * 146_097 + doe - 719_468
}

#[cfg(test)]
mod tests {
    use super::*;

    fn sbp_frame(typ: u16, payload: &[u8]) -> Vec<u8> {
        let mut f = vec![SBP_PREAMBLE];
        f.extend_from_slice(&typ.to_le_bytes());
        f.extend_from_slice(&0x1234u16.to_le_bytes());
        f.push(payload.len() as u8);
        f.extend_from_slice(payload);
        let crc = crc16(&f[1..]);
        f.extend_from_slice(&crc.to_le_bytes());
        f
    }

    fn gps_time(wn: u16, tow_ms: u32, residual: i32, flags: u8) -> Vec<u8> {
        let mut p = wn.to_le_bytes().to_vec();
        p.extend_from_slice(&tow_ms.to_le_bytes());
        p.extend_from_slice(&residual.to_le_bytes());
        p.push(flags);
        sbp_frame(SBP_GPS_TIME, &p)
    }

    fn nmea(body: &str) -> String {
        let cs = body.bytes().fold(0, |a, b| a ^ b);
        format!("${body}*{cs:02X}\r\n")
    }

    #[test]
    fn crc16_xmodem_check_value() {
        assert_eq!(crc16(b"123456789"), 0x31C3);
    }

    #[test]
    fn sbp_gps_time_to_tai() {
        // GPS week 2400, tow 345600 s = 2026-01-08 00:00:00 GPS
        // = 2026-01-07 23:59:42 UTC = Unix 1767830382 → TAI 1767830419.
        let mut p = Parser::new(37);
        // junk, a false preamble and a false NMEA start
        let mut stream = vec![0x00, 0x55, 0x01, b'$', b'x'];
        stream.extend(gps_time(2400, 345_600_000, 250, 1));
        stream.extend(sbp_frame(0xFFFF, &[1, 2, 3])); // another message
        stream.extend(gps_time(2400, 345_600_100, 0, 0));
        stream.push(b'\n'); // ends the false NMEA start: must not eat frames
                            // Split anywhere: the parser waits for complete frames.
        let (a, b) = stream.split_at(9);
        let mut got = p.push(a);
        got.extend(p.push(b));
        assert_eq!(
            got,
            vec![
                TimeMsg {
                    tai_ns: 1_767_830_419 * NS + 250,
                    valid: true,
                    protocol: "SBP"
                },
                TimeMsg {
                    tai_ns: 1_767_830_419 * NS + 100_000_000,
                    valid: false,
                    protocol: "SBP"
                },
            ]
        );
        // A corrupted frame is skipped.
        let mut bad = gps_time(2400, 1, 0, 1);
        bad[8] ^= 0xFF;
        assert!(p.push(&bad).is_empty());
    }

    #[test]
    fn nmea_zda_and_rmc_to_tai() {
        let mut p = Parser::new(37);
        let mut s = nmea("GPZDA,235942.50,07,01,2026,00,00");
        s += &nmea("GNRMC,235942.00,A,4807.038,N,01131.000,E,0.0,0.0,070126,,,A");
        s += &nmea("GNRMC,235943.00,V,,,,,,,070126,,,N");
        s += "$GPZDA,235942.50,07,01,2026,00,00*00\r\n"; // bad checksum
        let got = p.push(s.as_bytes());
        let t = 1_767_830_382 + 37;
        assert_eq!(got.len(), 3);
        assert_eq!(got[0].tai_ns, t * NS + 500_000_000);
        assert!(got[0].valid);
        assert_eq!(got[1].tai_ns, t * NS);
        assert!(got[1].valid);
        assert_eq!(got[2].tai_ns, (t + 1) * NS);
        assert!(!got[2].valid);
        assert_eq!(got[0].protocol, "NMEA");
    }

    #[test]
    fn pps_offset_takes_whole_seconds_from_the_messages() {
        let s = 1_767_830_419 * NS;
        // 412 µs ahead; the messages say about +2 s (+30 ms latency).
        assert_eq!(
            pps_offset(s + 412_000, Some(2 * NS + 30_000_000)),
            (2 * NS + 412_000, GnssPrecision::Pps)
        );
        // 412 µs behind: the edge comes just before the local second.
        assert_eq!(
            pps_offset(s - 412_000, Some(-NS + 20_000_000)),
            (-NS - 412_000, GnssPrecision::Pps)
        );
        assert_eq!(
            pps_offset(s - 412_000, None),
            (-412_000, GnssPrecision::PpsFraction)
        );
    }

    #[test]
    fn tracker_fits_drift_and_reports_steps() {
        let mut tr = Tracker::new(Duration::ZERO);
        let mut g = GnssStatus::default();
        let t0 = Instant::now();
        let mut events = Vec::new();
        // +5 ppm = 5000 ns/s, ±200 ns of jitter.
        for i in 0..60i128 {
            let jitter = if i % 2 == 0 { 200 } else { -200 };
            let off = 2 * NS + 1_000 + 5_000 * i + jitter;
            events.extend(tr.add(
                t0 + Duration::from_secs(i as u64),
                off,
                GnssPrecision::Pps,
                &mut g,
            ));
        }
        assert_eq!(events.len(), 1, "{events:?}"); // the first offset
        assert!((g.drift_ppm.unwrap() - 5.0).abs() < 0.01);
        assert!((g.jitter_ns.unwrap() - 200.0).abs() < 5.0);
        // The clock is stepped by -37 s.
        let ev = tr.add(
            t0 + Duration::from_secs(60),
            2 * NS + 301_000 - 37 * NS,
            GnssPrecision::Pps,
            &mut g,
        );
        assert!(ev[0].contains("stepped by -37.000000 s"), "{ev:?}");
        assert_eq!(g.drift_ppm, None);
    }

    #[test]
    fn tracker_unwraps_the_pps_fraction() {
        let mut tr = Tracker::new(Duration::ZERO);
        let mut g = GnssStatus::default();
        let t0 = Instant::now();
        // Drifting through the ±0.5 s wrap: no step.
        for i in 0..20i128 {
            let mut off = 499_990_000 + 2_000 * i; // +2 ppm
            if off >= NS / 2 {
                off -= NS;
            }
            let ev = tr.add(
                t0 + Duration::from_secs(i as u64),
                off,
                GnssPrecision::PpsFraction,
                &mut g,
            );
            assert!(i == 0 || ev.is_empty(), "{ev:?}");
        }
        assert!((g.drift_ppm.unwrap() - 2.0).abs() < 0.01);
    }

    #[test]
    fn default_port() {
        assert_eq!(with_port("10.0.0.5"), "10.0.0.5:55555");
        assert_eq!(with_port("10.0.0.5:2101"), "10.0.0.5:2101");
        assert_eq!(with_port("duro.local"), "duro.local:55555");
        assert_eq!(with_port("fe80::1"), "[fe80::1]:55555");
        assert_eq!(with_port("[fe80::1]:2101"), "[fe80::1]:2101");
    }

    #[test]
    fn days_from_civil_known_dates() {
        assert_eq!(days_from_civil(1970, 1, 1), 0);
        assert_eq!(days_from_civil(1980, 1, 6), 3657);
        assert_eq!(days_from_civil(2026, 1, 7), 20460);
    }
}
