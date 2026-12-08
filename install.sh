#!/bin/sh
# gptp-gm installer.
#
#   curl -fsSL https://github.com/PlugOvr-ai/gptp/releases/latest/download/install.sh | sudo sh
#
# Install and set up the systemd service in one step — the network interface
# first, then gptp-gm options (--no-tui is added automatically):
#
#   curl -fsSL .../install.sh | sudo sh -s -- eth0 --handover 15        # grandmaster: gptp-gm.service
#   curl -fsSL .../install.sh | sudo sh -s -- eth0 --monitor \
#        --log-metrics /var/log/gptp/monitor.jsonl --capture-dir /var/log/gptp/captures
#                                                                        # slave monitor: gptp-monitor.service
#   curl -fsSL .../install.sh | sudo sh -s -- --uninstall [gm|monitor]   # remove service(s); binary when unused
#
# Time source: by default the system clock comes from NTP (systemd-timesyncd),
# and other time services (chrony, ntpd, ptp4l/phc2sys, ...) are disabled
# without asking - for the grandmaster and the monitor (which then checks the
# clock against the master). --time-sync none leaves them alone; with
# --ntp-once, --seed-from-gnss or --lock-to-gnss all of them are disabled,
# timesyncd too.
#
# Slave monitor that also keeps this machine's time in sync with the master:
#
#   ... | sudo sh -s -- eth0 --monitor --time-sync builtin [--sync-phc eth1]
#        gptp-gm disciplines the NIC hardware clock, the system clock and
#        further NIC clocks itself (replaces ptp4l + phc2sys)
#   ... | sudo sh -s -- mgbe0_0 --monitor --time-sync linuxptp [--sync-phc mgbe3_0]
#        sets up ptp4l + phc2sys (needs linuxptp installed); gptp-gm
#        monitors listen-only beside it
#
# Both disable conflicting time services (systemd-timesyncd, chrony, ntpd,
# other ptp4l/phc2sys); --uninstall restores them (once no service is left).
#
# Grandmaster without a battery-backed RTC (e.g. Raspberry Pi 5): set the
# clock once per start from NTP, then freeze it, so no NTP step or slew
# reaches the network while it serves:
#
#   ... | sudo sh -s -- eth0 --ntp-once 192.168.1.1 [--internet-check 1.1.1.1,google.com]
#        before the grandmaster starts: router reachable → internet + DNS
#        reachable → systemd-timesyncd until synced → stop it → hwclock -w.
#        systemd-timesyncd is disabled otherwise (restored by --uninstall gm).
#        The wait is bounded by GM_PREP_MAX_WAIT (s, default 600, set in the
#        unit); then the grandmaster starts anyway, with a WARNING.
#   ... | sudo sh -s -- eth0 --ntp-once 192.168.1.1 --system-clock tai
#        the system clock runs on TAI (UTC + --utc-offset, 37 s), like slaves
#        that copy PTP time unchanged (phc2sys -O 0): stepped early at boot
#        (RTC, UTC) and after each NTP sync; the RTC stays UTC. Served as it
#        is. --uninstall gm steps it back.
#   ... | sudo sh -s -- eth0 --pps-compare /dev/pps0 --gnss 192.168.0.222 \
#        --lock-to-gnss [--gnss-wait 300] [--gnss-late-fix step|slew]
#        the grandmaster steers its clock to a GNSS receiver (its PPS on a
#        GPIO, its time messages over TCP) and announces clockClass 6, in
#        holdover 7; other time services are disabled. Combinable with
#        --ntp-once (a rough time at boot) and --system-clock tai.
#
# The service logs a status block every 5 s, with one node: line per node of
# the inventory. To write less to the journal (e.g. on an SD card):
#
#   ... | sudo sh -s -- eth0 --status-interval 60 --node-log-interval changed --probe-interval 5
#
# Running it again without arguments updates the binary and restarts the
# installed services.
#
# Environment: GPTP_VERSION=v0.2.0 to pin a release, GPTP_BIN_DIR to change
# /usr/local/bin, GPTP_DOWNLOAD_URL to download the release files from a
# mirror instead of GitHub, GPTP_BINARY=<file> to install a local binary
# instead of downloading (used by scripts/install-service.sh).
set -eu

REPO="PlugOvr-ai/gptp"
VERSION="${GPTP_VERSION:-latest}"
BIN_DIR="${GPTP_BIN_DIR:-/usr/local/bin}"
BIN="$BIN_DIR/gptp-gm"
UNIT_DIR=/etc/systemd/system

say() { printf '\033[1m%s\033[0m\n' "$*"; }
die() {
    printf 'error: %s\n' "$*" >&2
    exit 1
}

[ "$(uname -s)" = "Linux" ] || die "gptp-gm supports Linux only (found $(uname -s))."

SUDO=""
if [ "$(id -u)" -ne 0 ]; then
    command -v sudo >/dev/null 2>&1 || die "run as root: gptp-gm needs raw sockets and runs as a system service"
    SUDO="sudo"
fi

have_systemd() { [ -d /run/systemd/system ] && command -v systemctl >/dev/null 2>&1; }
unit_path() { echo "$UNIT_DIR/$1.service"; }

# --- --ntp-once: set the clock once before the grandmaster starts ----------------------------
GATE="$BIN_DIR/gptp-gm-ntp-once"
NTP_STATE=/etc/gptp-gm/ntp-once.state

write_gate() {
    $SUDO tee "$GATE" >/dev/null <<'EOF'
#!/bin/sh
# gptp-gm --ntp-once gate (written by install.sh, runs as ExecStartPre=+):
# set the system clock once from NTP, then stop NTP so the grandmaster
# serves a clock that no longer steps or slews.
#
#   gptp-gm-ntp-once <router> <host,host,...>
#
# GM_PREP_MAX_WAIT (s, default 600) bounds the whole wait; on expiry the
# grandmaster starts anyway - a GM with the wrong time beats no GM.
# GM_SYSTEM_CLOCK=tai: the system clock runs on TAI (UTC + GM_UTC_OFFSET,
# default 37 s); after the NTP sync it is stepped there again.
ROUTER="$1"
HOSTS="$(printf '%s' "$2" | tr ',' ' ')"
MAX_WAIT="${GM_PREP_MAX_WAIT:-600}"
SYNCED=/run/systemd/timesync/synchronized
SCALE=UTC
[ "${GM_SYSTEM_CLOCK:-utc}" != tai ] || SCALE=TAI
now() { date -u "+%F %T $SCALE"; }

# Seconds since boot: the NTP step moves the wall clock, not this.
uptime_s() { cut -d. -f1 /proc/uptime; }
DEADLINE=$(($(uptime_s) + MAX_WAIT))
in_time() { [ "$(uptime_s)" -lt "$DEADLINE" ]; }
give_up() {
    systemctl stop systemd-timesyncd 2>/dev/null
    echo "WARNING: $1 within ${MAX_WAIT}s (GM_PREP_MAX_WAIT) - starting the grandmaster with an unsynced clock: $(now)"
    exit 0
}
reachable() { ping -c 1 -W 2 "$1" >/dev/null 2>&1; }

echo "Waiting for the router $ROUTER..."
until reachable "$ROUTER"; do
    in_time || give_up "router $ROUTER not reachable"
    sleep 1
done
for h in $HOSTS; do
    echo "Waiting for $h (internet, DNS)..."
    until reachable "$h"; do
        in_time || give_up "$h not reachable"
        sleep 1
    done
done
echo "Setting the clock with systemd-timesyncd (now $(now))..."
rm -f "$SYNCED"
# restart, not start: a running instance may only poll again much later.
systemctl restart systemd-timesyncd || give_up "systemd-timesyncd did not start"
until [ -e "$SYNCED" ]; do
    in_time || give_up "NTP did not sync"
    sleep 1
done
systemctl stop systemd-timesyncd
SCALE=UTC
echo "Clock set: $(now) - NTP stopped, the clock runs free while the grandmaster serves it"
if { [ -e /dev/rtc0 ] || [ -e /dev/rtc ]; } && command -v hwclock >/dev/null 2>&1; then
    if hwclock -w; then echo "Saved to the RTC"; else echo "warning: writing the RTC failed"; fi
fi
if [ "${GM_SYSTEM_CLOCK:-utc}" = tai ]; then
    # After the RTC got UTC. NTP set the clock to UTC: step it to TAI again.
    if "$(dirname "$0")/gptp-gm" --set-system-clock tai --clock-just-set --utc-offset "${GM_UTC_OFFSET:-37}"; then
        SCALE=TAI
        echo "System clock on TAI: $(now)"
    else
        echo "WARNING: stepping the system clock to TAI failed - it stays on UTC"
    fi
fi
exit 0
EOF
    $SUDO chmod 0755 "$GATE"
}

# Undo --ntp-once: systemd-timesyncd back to how it was before.
restore_ntp() {
    [ -e "$NTP_STATE" ] || return 0
    prev="$(cat "$NTP_STATE")"
    case "$prev" in
        enabled) $SUDO systemctl enable --now systemd-timesyncd >/dev/null 2>&1 || say "warning: re-enabling systemd-timesyncd failed" ;;
        masked) $SUDO systemctl mask systemd-timesyncd >/dev/null 2>&1 || true ;;
    esac
    $SUDO rm -f "$NTP_STATE" "$GATE"
    say "Restored systemd-timesyncd (${prev:-disabled})"
}

# --system-clock tai: an early boot unit steps the system clock from UTC (RTC)
# to TAI before other services start, and back when stopped.
TAI_UNIT=gptp-gm-system-clock-tai

write_tai_unit() { # <utc offset>
    $SUDO tee "$(unit_path "$TAI_UNIT")" >/dev/null <<EOF
[Unit]
Description=gptp-gm: system clock on TAI (UTC + $1 s)
Documentation=https://github.com/$REPO
DefaultDependencies=no
After=local-fs.target fake-hwclock.service
Before=sysinit.target time-set.target shutdown.target gptp-gm.service
Conflicts=shutdown.target

[Service]
Type=oneshot
RemainAfterExit=yes
ExecStart=$BIN --set-system-clock tai --utc-offset $1
ExecStop=$BIN --set-system-clock utc

[Install]
WantedBy=sysinit.target
EOF
}

# Undo --system-clock tai: back to UTC, unit removed.
remove_tai_unit() {
    [ -e "$(unit_path "$TAI_UNIT")" ] || return 0
    $SUDO systemctl disable --now "$TAI_UNIT" >/dev/null 2>&1 || say "warning: stepping the system clock back to UTC failed"
    $SUDO rm -f "$(unit_path "$TAI_UNIT")"
    say "System clock back on UTC"
}

# NTP clients whose packages exclude systemd-timesyncd's (Debian/Ubuntu:
# all provide time-daemon). Installing timesyncd removes them; recorded here
# and reinstalled by --uninstall.
REPLACED=/etc/gptp-gm/replaced-packages

# systemd-timesyncd installed and usable, replacing e.g. chrony if needed.
ensure_timesyncd() {
    systemctl cat systemd-timesyncd.service >/dev/null 2>&1 && return 0
    command -v apt-get >/dev/null 2>&1 || return 1
    gone="$(dpkg-query -W -f '${Package} ${db:Status-Status}\n' chrony ntp ntpsec openntpd 2>/dev/null \
        | awk '$2 == "installed" { print $1 }' | tr '\n' ' ')"
    say "Installing systemd-timesyncd${gone:+ (replaces $gone- reinstalled by --uninstall)}..."
    $SUDO env DEBIAN_FRONTEND=noninteractive apt-get install -y -q systemd-timesyncd >/dev/null || return 1
    # Removing a package leaves its daemon running.
    for svc in chrony chronyd ntp ntpd ntpsec openntpd; do
        $SUDO systemctl stop "$svc.service" >/dev/null 2>&1 || true
    done
    if [ -n "$gone" ]; then
        $SUDO mkdir -p "$(dirname "$REPLACED")"
        for p in $gone; do
            grep -qsx "$p" "$REPLACED" || echo "$p" | $SUDO tee -a "$REPLACED" >/dev/null
        done
    fi
    systemctl cat systemd-timesyncd.service >/dev/null 2>&1
}

# Undo ensure_timesyncd: the NTP client packages it replaced come back.
restore_packages() {
    [ -s "$REPLACED" ] || return 0
    pkgs="$(tr '\n' ' ' <"$REPLACED")"
    say "Reinstalling $pkgs(replaced by systemd-timesyncd)..."
    # shellcheck disable=SC2086
    if $SUDO env DEBIAN_FRONTEND=noninteractive apt-get install -y -q $pkgs >/dev/null; then
        for svc in chrony chronyd ntp ntpd ntpsec openntpd; do
            if systemctl cat "$svc.service" >/dev/null 2>&1; then
                $SUDO systemctl enable --now "$svc.service" >/dev/null 2>&1 || true
            fi
        done
        $SUDO rm -f "$REPLACED"
    else
        say "warning: reinstalling $pkgs failed - install them yourself: sudo apt-get install $pkgs"
    fi
}

# --- Uninstall -------------------------------------------------------------------------------
if [ "${1:-}" = "--uninstall" ]; then
    case "${2:-all}" in
        gm) remove="gptp-gm" ;;
        monitor) remove="gptp-monitor" ;;
        all) remove="gptp-gm gptp-monitor" ;;
        *) die "--uninstall takes gm, monitor, or nothing" ;;
    esac
    for svc in $remove; do
        if [ -e "$(unit_path "$svc")" ]; then
            $SUDO systemctl disable --now "$svc" 2>/dev/null || true
            $SUDO rm -f "$(unit_path "$svc")"
            say "Removed $svc service"
        fi
    done
    case " $remove " in *" gptp-gm "*)
        remove_tai_unit
        restore_ntp
        ;;
    esac
    # The time services setup is shared: undone with the last service.
    if [ ! -e "$(unit_path gptp-gm)" ] && [ ! -e "$(unit_path gptp-monitor)" ] \
        && [ -e /etc/gptp-gm/time-sync.state ] && [ -x "$BIN" ]; then
        $SUDO "$BIN" --remove-time-sync || say "warning: undoing the time sync setup failed"
    fi
    if [ ! -e "$(unit_path gptp-gm)" ] && [ ! -e "$(unit_path gptp-monitor)" ]; then
        restore_packages
    fi
    if have_systemd; then $SUDO systemctl daemon-reload; fi
    if [ -e "$(unit_path gptp-gm)" ] || [ -e "$(unit_path gptp-monitor)" ]; then
        say "Kept $BIN (still used by an installed service)"
    else
        $SUDO rm -f "$BIN"
        say "Removed $BIN"
    fi
    exit 0
fi

# --- Arguments for the service (validated before downloading anything) ----------------------
IFACE=""
if [ $# -gt 0 ]; then
    IFACE="$1"
    shift
    case "$IFACE" in -*) die "the first argument must be the network interface (e.g. eth0), got $IFACE" ;; esac
    have_systemd || die "no systemd here: install without arguments and run gptp-gm $IFACE ... yourself"
fi
MONITOR=0
METRICS_FILE=""
CAPTURE_DIR=""
TIME_SYNC=""
SYNC_PHCS=""
SETUP_EXTRA=""
NTP_ONCE=""
INTERNET_CHECK=""
SEED=0
LOCK=0
PTP=""
SYSTEM_CLOCK=""
UTC_OFFSET=37
prev=""
for arg in "$@"; do
    case "$prev" in
        --ntp-once) NTP_ONCE="$arg" ;;
        --ptp) PTP="$arg" ;;
        --internet-check) INTERNET_CHECK="$arg" ;;
        --log-metrics) METRICS_FILE="$arg" ;;
        --capture-dir) CAPTURE_DIR="$arg" ;;
        --time-sync) TIME_SYNC="$arg" ;;
        --sync-phc) SYNC_PHCS="$SYNC_PHCS $arg" ;;
        --system-clock) SYSTEM_CLOCK="$arg" ;;
        --utc-offset | --neighbor-prop-delay-thresh) SETUP_EXTRA="$SETUP_EXTRA $prev $arg" ;;
    esac
    [ "$prev" != --utc-offset ] || UTC_OFFSET="$arg"
    case "$arg" in
        --monitor) MONITOR=1 ;;
        --seed-from-gnss) SEED=1 ;;
        --lock-to-gnss) LOCK=1 ;;
        --ptp=*) PTP="${arg#--ptp=}" ;;
        --ntp-once=*) NTP_ONCE="${arg#--ntp-once=}" ;;
        --internet-check=*) INTERNET_CHECK="${arg#--internet-check=}" ;;
        --log-metrics=*) METRICS_FILE="${arg#--log-metrics=}" ;;
        --capture-dir=*) CAPTURE_DIR="${arg#--capture-dir=}" ;;
        --time-sync=*) TIME_SYNC="${arg#--time-sync=}" ;;
        --sync-phc=*) SYNC_PHCS="$SYNC_PHCS ${arg#--sync-phc=}" ;;
        --system-clock=*) SYSTEM_CLOCK="${arg#--system-clock=}" ;;
        --utc-offset=* | --neighbor-prop-delay-thresh=*) SETUP_EXTRA="$SETUP_EXTRA $arg" ;;
        *" "*) die "arguments with spaces are not supported in the service command line: $arg" ;;
    esac
    case "$arg" in --utc-offset=*) UTC_OFFSET="${arg#--utc-offset=}" ;; esac
    prev="$arg"
done
case "$SYSTEM_CLOCK" in
    "" | utc) ;;
    tai) [ -n "$NTP_ONCE" ] || [ "$LOCK" -eq 1 ] || die "--system-clock tai needs --ntp-once or --lock-to-gnss (the clock is set from NTP or GNSS, then kept on TAI)" ;;
    *) die "--system-clock takes utc or tai, got $SYSTEM_CLOCK" ;;
esac
case "$UTC_OFFSET" in "" | *[!0-9]*) die "--utc-offset must be whole seconds, got $UTC_OFFSET" ;; esac
case "$TIME_SYNC" in
    "" | none | ntp | builtin | linuxptp) ;;
    servo) TIME_SYNC=builtin ;;
    *) die "--time-sync takes ntp, builtin, linuxptp or none, got $TIME_SYNC" ;;
esac
# What --setup-time-sync configures: NTP unless told otherwise; --ntp-once,
# --seed-from-gnss and --lock-to-gnss set the clock themselves, so nothing
# else may (also not a monitor installed beside an --ntp-once grandmaster).
case "$TIME_SYNC" in
    none) SETUP="" ;;
    "")
        if [ -n "$NTP_ONCE" ] || [ "$SEED" -eq 1 ] || [ "$LOCK" -eq 1 ] || { [ "$MONITOR" -eq 1 ] && [ -e "$NTP_STATE" ]; }; then
            SETUP=builtin
        else
            SETUP=ntp
        fi
        ;;
    *) SETUP="$TIME_SYNC" ;;
esac
GM_PREP_MAX_WAIT="${GM_PREP_MAX_WAIT:-600}"
if [ -n "$NTP_ONCE" ]; then
    case "$TIME_SYNC" in "" | none) ;; *) die "--ntp-once and --time-sync $TIME_SYNC exclude each other: --ntp-once sets the clock" ;; esac
    [ "$MONITOR" -eq 0 ] || die "--ntp-once is for the grandmaster, not with --monitor"
    case "$NTP_ONCE" in -*) die "--ntp-once needs the router's address, got $NTP_ONCE" ;; esac
    INTERNET_CHECK="${INTERNET_CHECK:-1.1.1.1,google.com}"
    case "$GM_PREP_MAX_WAIT" in "" | *[!0-9]*) die "GM_PREP_MAX_WAIT must be seconds, got $GM_PREP_MAX_WAIT" ;; esac
    command -v ping >/dev/null 2>&1 || die "--ntp-once needs ping (apt install iputils-ping)"
    systemctl cat systemd-timesyncd.service >/dev/null 2>&1 || command -v apt-get >/dev/null 2>&1 \
        || die "--ntp-once needs systemd-timesyncd, installed and not masked"
elif [ -n "$INTERNET_CHECK" ]; then
    die "--internet-check needs --ntp-once"
fi
case "$TIME_SYNC" in
    builtin | linuxptp) [ "$MONITOR" -eq 1 ] || die "--time-sync $TIME_SYNC needs --monitor" ;;
    ntp)
        [ "$SEED" -eq 0 ] || die "--seed-from-gnss and --time-sync ntp exclude each other: NTP would pull the seeded clock away"
        [ "$LOCK" -eq 0 ] || die "--lock-to-gnss and --time-sync ntp exclude each other: both would steer the clock"
        ;;
esac
# The service command line: phc2sys does the --sync-phc work with linuxptp,
# the --ntp-once gate the installer's own options; --time-sync is the
# installer's for the grandmaster and set here for the monitor.
SERVICE_ARGS=""
skip=0
for arg in "$@"; do
    if [ "$skip" -eq 1 ]; then
        skip=0
        continue
    fi
    case "$arg" in
        --ntp-once | --internet-check | --time-sync) skip=1 && continue ;;
        --ntp-once=* | --internet-check=* | --time-sync=*) continue ;;
    esac
    if [ "$TIME_SYNC" = linuxptp ]; then
        case "$arg" in
            --sync-phc) skip=1 && continue ;;
            --sync-phc=*) continue ;;
        esac
    fi
    SERVICE_ARGS="$SERVICE_ARGS $arg"
done
# The monitor's own mode: as given, or checking NTP when that is the default.
if [ "$MONITOR" -eq 1 ]; then
    case "$TIME_SYNC" in
        none) ;;
        "") [ "$SETUP" != ntp ] || SERVICE_ARGS="$SERVICE_ARGS --time-sync ntp" ;;
        *) SERVICE_ARGS="$SERVICE_ARGS --time-sync $TIME_SYNC" ;;
    esac
fi
for path in "$METRICS_FILE" "$CAPTURE_DIR"; do
    case "$path" in
        "" | /*) ;;
        *) die "--log-metrics / --capture-dir need absolute paths for the service: $path" ;;
    esac
done

# --- Proxy -----------------------------------------------------------------------------------
# `curl ... | sudo sh` loses the caller's environment (sudo resets it), so also look where
# proxies are configured system-wide. Only the downloads below use it.
PROXY="" PROXY_FROM="" NOPROXY=""
proxy_in_file() { # $1 = variable name pattern, $2... = files
    pattern="$1"
    shift
    sed -n "s/^[[:space:]]*\(export[[:space:]][[:space:]]*\)\{0,1\}\($pattern\)=[\"']\{0,1\}\([^\"'[:space:]]*\).*/\3/p" "$@" 2>/dev/null | head -n 1
}
for v in https_proxy HTTPS_PROXY http_proxy HTTP_PROXY all_proxy ALL_PROXY; do
    eval "val=\${$v:-}"
    if [ -n "$val" ]; then
        PROXY="$val"
        PROXY_FROM="environment"
        break
    fi
done
if [ -z "$PROXY" ]; then
    for f in /etc/environment /etc/profile.d/*.sh; do
        [ -r "$f" ] || continue
        val="$(proxy_in_file 'https_proxy\|HTTPS_PROXY\|http_proxy\|HTTP_PROXY' "$f")"
        if [ -n "$val" ]; then
            PROXY="$val"
            PROXY_FROM="$f"
            break
        fi
    done
fi
if [ -z "$PROXY" ] && command -v apt-config >/dev/null 2>&1; then
    val="$(apt-config dump 2>/dev/null | sed -n 's/^Acquire::https\{0,1\}::Proxy "\(.*\)";$/\1/p' | grep -vi '^\(direct\|false\|\)$' | head -n 1)"
    [ -z "$val" ] || {
        PROXY="$val"
        PROXY_FROM="apt configuration"
    }
fi
if [ -z "$PROXY" ]; then
    for f in /etc/dnf/dnf.conf /etc/yum.conf; do
        val="$(sed -n 's/^proxy[[:space:]]*=[[:space:]]*//p' "$f" 2>/dev/null | head -n 1)"
        if [ -n "$val" ] && [ "$val" != "_none_" ]; then
            PROXY="$val"
            PROXY_FROM="$f"
            break
        fi
    done
fi
if [ -z "$PROXY" ] && [ -n "${SUDO_USER:-}" ] && command -v gsettings >/dev/null 2>&1; then
    # Desktop proxy setting of the user who ran sudo (GNOME and friends).
    if [ "$(sudo -u "$SUDO_USER" gsettings get org.gnome.system.proxy mode 2>/dev/null)" = "'manual'" ]; then
        host="$(sudo -u "$SUDO_USER" gsettings get org.gnome.system.proxy.https host 2>/dev/null | tr -d "'")"
        port="$(sudo -u "$SUDO_USER" gsettings get org.gnome.system.proxy.https port 2>/dev/null)"
        if [ -z "$host" ]; then
            host="$(sudo -u "$SUDO_USER" gsettings get org.gnome.system.proxy.http host 2>/dev/null | tr -d "'")"
            port="$(sudo -u "$SUDO_USER" gsettings get org.gnome.system.proxy.http port 2>/dev/null)"
        fi
        [ -z "$host" ] || [ "${port:-0}" = 0 ] || {
            PROXY="http://$host:$port"
            PROXY_FROM="desktop settings of $SUDO_USER"
        }
    fi
fi
if [ -n "$PROXY" ] && [ -z "${GPTP_BINARY:-}" ]; then
    case "$PROXY" in *://*) ;; *) PROXY="http://$PROXY" ;; esac
    NOPROXY="${no_proxy:-${NO_PROXY:-}}"
    [ -n "$NOPROXY" ] || NOPROXY="$(proxy_in_file 'no_proxy\|NO_PROXY' /etc/environment /etc/profile.d/*.sh)"
    NOPROXY="${NOPROXY:+$NOPROXY,}localhost,127.0.0.1,::1"
    export http_proxy="$PROXY" https_proxy="$PROXY" HTTP_PROXY="$PROXY" HTTPS_PROXY="$PROXY"
    export no_proxy="$NOPROXY" NO_PROXY="$NOPROXY"
    say "Using proxy $(printf '%s' "$PROXY" | sed 's#//[^@/]*@#//***@#') (from $PROXY_FROM)"
fi

# --- Binary ----------------------------------------------------------------------------------
TMP="$(mktemp -d)"
trap 'rm -rf "$TMP"' EXIT INT TERM

if [ -n "${GPTP_BINARY:-}" ]; then
    [ -x "$GPTP_BINARY" ] || die "GPTP_BINARY=$GPTP_BINARY is not an executable file"
    cp "$GPTP_BINARY" "$TMP/gptp-gm"
else
    case "$(uname -m)" in
        x86_64 | amd64) TARGET="x86_64-unknown-linux-musl" ;;
        aarch64 | arm64) TARGET="aarch64-unknown-linux-musl" ;;
        armv7* | armv8l) TARGET="armv7-unknown-linux-musleabihf" ;;
        armv6*) TARGET="arm-unknown-linux-musleabihf" ;;
        *) die "no prebuilt binary for CPU architecture $(uname -m) - build from source: git clone https://github.com/$REPO && sudo gptp/scripts/install-service.sh" ;;
    esac

    if [ -n "${GPTP_DOWNLOAD_URL:-}" ]; then
        BASE="${GPTP_DOWNLOAD_URL%/}"
    elif [ "$VERSION" = "latest" ]; then
        BASE="https://github.com/$REPO/releases/latest/download"
    else
        BASE="https://github.com/$REPO/releases/download/$VERSION"
    fi

    fetch() {
        if command -v curl >/dev/null 2>&1; then
            curl -fsSL "$1" -o "$2"
        elif command -v wget >/dev/null 2>&1; then
            wget -q "$1" -O "$2"
        else
            die "curl or wget is required"
        fi
    }

    ARCHIVE="gptp-gm-$TARGET.tar.gz"
    say "Downloading gptp-gm ($VERSION, $TARGET)..."
    fetch "$BASE/$ARCHIVE" "$TMP/$ARCHIVE" || die "download failed: $BASE/$ARCHIVE"
    fetch "$BASE/$ARCHIVE.sha256" "$TMP/$ARCHIVE.sha256" || die "download failed: $BASE/$ARCHIVE.sha256"
    if command -v sha256sum >/dev/null 2>&1; then
        (cd "$TMP" && sha256sum -c "$ARCHIVE.sha256" >/dev/null) || die "checksum mismatch - download corrupted?"
    else
        say "(sha256sum not found, skipping checksum verification)"
    fi
    tar -xzf "$TMP/$ARCHIVE" -C "$TMP"
fi

$SUDO mkdir -p "$BIN_DIR"
$SUDO install -m 0755 "$TMP/gptp-gm" "$BIN"
say "Installed $("$BIN" --version) to $BIN"

if [ -z "$IFACE" ]; then
    # Update: restart installed services on the new binary (and gate).
    [ ! -e "$GATE" ] || write_gate
    restarted=""
    for svc in gptp-gm gptp-monitor; do
        if [ -e "$(unit_path "$svc")" ] && have_systemd; then
            # --no-block: the --ntp-once gate may wait minutes for the network.
            $SUDO systemctl restart --no-block "$svc"
            restarted="$restarted $svc"
        fi
    done
    if [ -n "$restarted" ]; then
        say "Restarted:$restarted"
    else
        echo
        echo "Next: run it with the TUI            sudo gptp-gm eth0 [--handover 15 | --monitor]"
        echo "      or install it as a service     curl -fsSL https://github.com/$REPO/releases/latest/download/install.sh | sudo sh -s -- eth0 [options]"
    fi
    exit 0
fi

# --- Service ---------------------------------------------------------------------------------
if [ "$MONITOR" -eq 1 ]; then
    SERVICE=gptp-monitor OTHER=gptp-gm OTHER_ARG=gm DESCRIPTION="gPTP slave monitor on $IFACE"
    [ -z "$PTP" ] || DESCRIPTION="PTP (IEEE 1588) slave monitor on $IFACE"
else
    SERVICE=gptp-gm OTHER=gptp-monitor OTHER_ARG=monitor DESCRIPTION="gPTP grandmaster on $IFACE"
fi
UNIT="$(unit_path "$SERVICE")"

[ -e "/sys/class/net/$IFACE" ] || say "warning: interface $IFACE does not exist right now - installing anyway"
if grep -qs "^ExecStart=$BIN $IFACE " "$(unit_path "$OTHER")"; then
    say "warning: $OTHER is also installed on $IFACE - both would answer peer delay on the same port; remove one with: --uninstall $OTHER_ARG"
fi

AFTER_EXTRA=""
CAPS_EXTRA=""
case "$TIME_SYNC" in
    builtin) CAPS_EXTRA=" CAP_SYS_TIME" ;;
    linuxptp) AFTER_EXTRA=" gptp-ptp4l-$IFACE.service" ;;
esac
# --seed-from-gnss sets the system clock from a GNSS master before serving,
# --lock-to-gnss steers it to the GNSS receiver.
[ "$SEED" -eq 0 ] && [ "$LOCK" -eq 0 ] || CAPS_EXTRA=" CAP_SYS_TIME"
# --ptp udp binds the PTP ports 319/320.
[ "$PTP" != udp ] || CAPS_EXTRA="$CAPS_EXTRA CAP_NET_BIND_SERVICE"

if [ "$SETUP" = ntp ] || [ -n "$NTP_ONCE" ]; then
    if ! ensure_timesyncd; then
        [ -z "$NTP_ONCE" ] || die "--ntp-once needs systemd-timesyncd (installing it failed)"
        say "warning: systemd-timesyncd is not available - the time services were left alone"
        SETUP=""
        [ "$MONITOR" -eq 0 ] || [ -n "$TIME_SYNC" ] || SERVICE_ARGS="${SERVICE_ARGS% --time-sync ntp}"
    fi
fi

GATE_LINES=""
if [ -n "$NTP_ONCE" ]; then
    $SUDO mkdir -p "$(dirname "$NTP_STATE")"
    # Record the state only once: a reinstall finds timesyncd disabled by us.
    if [ ! -e "$NTP_STATE" ]; then
        prev="$(systemctl is-enabled systemd-timesyncd 2>/dev/null || true)"
        echo "${prev:-disabled}" | $SUDO tee "$NTP_STATE" >/dev/null
    fi
    $SUDO systemctl disable --now systemd-timesyncd >/dev/null 2>&1 || true
    write_gate
    say "systemd-timesyncd disabled - it only runs once per start of $SERVICE, before it serves"
    # "+": the gate sets the clock, outside the service's sandbox. The gate
    # bounds its own wait, so systemd must not cut it short.
    GATE_LINES="Environment=GM_PREP_MAX_WAIT=$GM_PREP_MAX_WAIT
ExecStartPre=+$GATE $NTP_ONCE $INTERNET_CHECK
TimeoutStartSec=infinity"
elif [ "$MONITOR" -eq 0 ]; then
    restore_ntp # reinstalled without --ntp-once
fi
if [ "$SYSTEM_CLOCK" = tai ]; then
    write_tai_unit "$UTC_OFFSET"
    $SUDO systemctl daemon-reload
    $SUDO systemctl enable --now "$TAI_UNIT" >/dev/null 2>&1 || die "stepping the system clock to TAI failed (systemctl status $TAI_UNIT)"
    say "System clock on TAI (UTC + $UTC_OFFSET s): stepped early at boot and after each NTP sync; the RTC stays UTC"
    GATE_LINES="$GATE_LINES
Environment=GM_SYSTEM_CLOCK=tai GM_UTC_OFFSET=$UTC_OFFSET"
    AFTER_EXTRA="$AFTER_EXTRA $TAI_UNIT.service"
elif [ "$MONITOR" -eq 0 ]; then
    remove_tai_unit # reinstalled without --system-clock tai
fi

# --- Time sync (one-shot system configuration) ------------------------------------------------
# After the --ntp-once step, which owns systemd-timesyncd.
if [ -n "$SETUP" ]; then
    setup_args=""
    for phc in $SYNC_PHCS; do setup_args="$setup_args --sync-phc $phc"; done
    say "Configuring time sync ($SETUP)..."
    # shellcheck disable=SC2086
    if ! $SUDO "$BIN" "$IFACE" --setup-time-sync "$SETUP" $setup_args $SETUP_EXTRA; then
        [ -z "$TIME_SYNC" ] || die "time sync setup failed (see above)"
        say "warning: time sync setup failed (see above) - other time services were left alone"
    fi
fi

RW_DIRS=""
[ -z "$METRICS_FILE" ] || RW_DIRS="$(dirname "$METRICS_FILE")"
[ -z "$CAPTURE_DIR" ] || RW_DIRS="${RW_DIRS:+$RW_DIRS }$CAPTURE_DIR"
RW_LINE=""
if [ -n "$RW_DIRS" ]; then
    # shellcheck disable=SC2086
    $SUDO mkdir -p $RW_DIRS
    RW_LINE="ReadWritePaths=$RW_DIRS"
fi

$SUDO tee "$UNIT" >/dev/null <<EOF
[Unit]
Description=$DESCRIPTION
Documentation=https://github.com/$REPO
After=network-online.target sys-subsystem-net-devices-$IFACE.device$AFTER_EXTRA
Wants=network-online.target

[Service]
Type=simple
$GATE_LINES
ExecStart=$BIN $IFACE --no-tui$SERVICE_ARGS
# Runs as root for /dev/ptp* (PTP hardware clock) access, with capabilities
# bounded to raw sockets + NIC timestamping configuration (+ setting clocks
# with --time-sync builtin, --seed-from-gnss or --lock-to-gnss, + PTP's UDP
# ports with --ptp udp).
CapabilityBoundingSet=CAP_NET_RAW CAP_NET_ADMIN$CAPS_EXTRA
NoNewPrivileges=yes
ProtectSystem=strict
ProtectHome=yes
PrivateTmp=yes
$RW_LINE
Restart=on-failure
RestartSec=2

[Install]
WantedBy=multi-user.target
EOF

$SUDO systemctl daemon-reload
$SUDO systemctl enable "$SERVICE" >/dev/null 2>&1
# restart, not start: a reinstall must pick up the new binary and arguments.
if [ -n "$NTP_ONCE" ]; then
    $SUDO systemctl restart --no-block "$SERVICE"
    say "Starting $SERVICE - it serves once the clock is set (journalctl -fu $SERVICE)"
    sleep 2
else
    $SUDO systemctl restart "$SERVICE"
fi

echo
$SUDO systemctl --no-pager --lines 0 status "$SERVICE" || true
echo
say "Installed $SERVICE.service"
echo "logs:      journalctl -fu $SERVICE"
[ -z "$NTP_ONCE" ] || echo "clock:     set once per start via $NTP_ONCE ($INTERNET_CHECK), max wait ${GM_PREP_MAX_WAIT}s"
[ "$SYSTEM_CLOCK" != tai ] || echo "           system clock on TAI (UTC + $UTC_OFFSET s), $TAI_UNIT.service"
[ -z "$METRICS_FILE" ] || echo "metrics:   $METRICS_FILE"
[ -z "$CAPTURE_DIR" ] || echo "captures:  $CAPTURE_DIR"
echo "remove:    curl -fsSL https://github.com/$REPO/releases/latest/download/install.sh | sudo sh -s -- --uninstall $([ "$MONITOR" -eq 1 ] && echo monitor || echo gm)"
