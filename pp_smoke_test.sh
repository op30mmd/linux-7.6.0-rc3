#!/usr/bin/env bash
#
# PowerPlay smoke test for the SI (Oland) backend: drives the DPM sysfs
# surface while a GPU load runs, samples clocks/temps every second, and
# fails a phase if dmesg picks up a gfx ring timeout, GPU reset, SMC
# error, WARN/Oops, or a thermal event during it.
#
# Run ON THE TARGET BOX with the PowerPlay amdgpu.ko loaded:
#   sudo ./pp_smoke_test.sh [-t SECS] [--soak SECS] [--burst N] [--jobs N] [--keep-od]
#                              [--light] [--od] [--od-mclk] [--dpms]
#                              [--load "CMD"] [--no-load] [--abort-on-fail]
#                              [--gtaiv] [--wait-proc PATTERN] [--wait-timeout SECS]
#                              [--drm-debug]
#
#   -t SECS          seconds per phase (default 10)
#   --soak SECS      length of the full-load soak in auto (default 60,
#                    0 skips it)
#   --burst N        freeze/thaw cycles of the load (default 20, 0 skips):
#                    the card drops to the bottom level and slams back to
#                    the top every ~1.5 s, i.e. a 150<->1300 MHz MCLK
#                    switch with the display up on every edge, followed
#                    by N rapid low/high forced-level flips and N rapid
#                    low/auto flips (SMC-driven ramp) under load
#   --jobs N         parallel load instances (default 3)
#   --light          the old single default-rotation glmark2 instead of
#                    N instances looping its heaviest scenes
#   --od             also exercise pp_od_clk_voltage SCLK OD (+25 MHz on
#                    the top level) and hwmon power1_cap
#   --od-mclk        also bump MCLK OD (+25 MHz). This is the known
#                    mid-frame MCLK switch hazard; off unless asked for.
#   --dpms           blank/unblank the display under load (xset), which
#                    forces a display-config change and SMC re-upload.
#   --load "CMD"     custom load generator (single instance) instead of
#                    the glmark2/vkcube/glxgears autodetect. Needs
#                    a desktop session; see --user/--display.
#   --no-load        sysfs-only run, no load generator
#   --gtaiv          wait for GTAIV.exe (Heroic/Wine) to spawn, then profile
#                    it instead of starting glmark2. Same as
#                    --wait-proc "GTAIV.exe". The game is started manually;
#                    the script blocks at the load phase until the process
#                    appears, profiles it through soak/burst/flutter, and
#                    never stops/kills it on teardown.
#   --wait-proc PATTERN  wait for `pgrep -f PATTERN` to appear before the
#                    load phases, then profile that external process instead
#                    of starting one. Freeze/thaw is skipped for external
#                    loads (no SIGSTOP to the game); forced-level flips and
#                    sampling still run.
#   --wait-timeout SECS  how long to wait for --wait-proc/--gtaiv before
#                    giving up (default 300). 0 waits forever.
#   --user NAME      desktop user to run the load as (default: SUDO_USER,
#                    else the seat owner from loginctl, else logname). The
#                    display env (DISPLAY, WAYLAND_DISPLAY, XAUTHORITY,
#                    XDG_RUNTIME_DIR, DBUS address) is lifted from that
#                    user's session processes, so plain sudo is enough;
#                    no -E needed (sudo-rs has none).
#   --display :N     override the discovered DISPLAY
#   --keep-od        test at the current pp_sclk_od/pp_mclk_od overclock.
#                    Default is to zero both for the run (restored at the
#                    end) so an unstable OC cannot look like a DPM fault.
#   --sclk-od MHz    run with this pp_sclk_od (0 = stock), restored after
#   --mclk-od MHz    run with this pp_mclk_od (0 = stock), restored after.
#                    E.g. --sclk-od 1000 --mclk-od 0 vs --sclk-od 0
#                    --mclk-od 1300 splits a hang between core and memory.
#   --flutter SECS   short GPU bursts separated by short idles for SECS,
#                    the DPM churn a browser makes (several ramps a
#                    second instead of a few a minute). This is the
#                    pattern the ring timeouts during ordinary desktop
#                    use appear under, so it is the fast reproducer:
#                    --flutter 1800 --soak 0 --burst 0 -t 5
#   --flutter-duty ON/OFF  extra ms to hold at the top / after the drop,
#                    on top of waiting for the transition itself (0/0)
#   --abort-on-fail  stop at the first failed phase instead of continuing
#                    (a gfx ring timeout / GPU reset always ends the run)
#   --drm-debug      also set drm.debug=0x2 (driver-level DRM debug)
#
# Output: ./pp-smoke-<timestamp>/ with run.log (narrative + verdicts),
# dmesg.log (dmesg -w for the whole run, with "pp_smoke:" phase markers
# injected through /dev/kmsg), samples.csv (1 Hz clocks/temps/fan/busy),
# sysfs-before.txt / sysfs-after.txt, and dyndbg.txt (the amd/pm
# dynamic-debug sites that were enabled).
#
set -u

PHASE_SECS=10
DO_OD=0
DO_OD_MCLK=0
DO_DPMS=0
LOAD_CMD=""
NO_LOAD=0
ABORT_ON_FAIL=0
DRM_DEBUG=0
SOAK_SECS=60
BURST_N=20
LOAD_JOBS=3
LIGHT_LOAD=0
LOAD_USER=""
LOAD_DISPLAY=""
KEEP_OD=0
SET_SCLK_OD=""
SET_MCLK_OD=""
FLUTTER_SECS=0
FLUTTER_ON_MS=250
FLUTTER_OFF_MS=0
FLUTTER_WAIT=25	# poll steps of 200 ms to wait for a level change
WAIT_PROC=""
WAIT_TIMEOUT=300

while [ $# -gt 0 ]; do
	case "$1" in
		-t) PHASE_SECS="$2"; shift 2 ;;
		-t*) PHASE_SECS="${1#-t}"; shift ;;
		--od) DO_OD=1; shift ;;
		--od-mclk) DO_OD=1; DO_OD_MCLK=1; shift ;;
		--dpms) DO_DPMS=1; shift ;;
		--load) LOAD_CMD="$2"; shift 2 ;;
		--no-load) NO_LOAD=1; shift ;;
		--gtaiv) WAIT_PROC="GTAIV.exe"; shift ;;
		--wait-proc) WAIT_PROC="$2"; shift 2 ;;
		--wait-timeout) WAIT_TIMEOUT="$2"; shift 2 ;;
		--soak) SOAK_SECS="$2"; shift 2 ;;
		--burst) BURST_N="$2"; shift 2 ;;
		--jobs) LOAD_JOBS="$2"; shift 2 ;;
		--light) LIGHT_LOAD=1; shift ;;
		--user) LOAD_USER="$2"; shift 2 ;;
		--display) LOAD_DISPLAY="$2"; shift 2 ;;
		--keep-od) KEEP_OD=1; shift ;;
		--sclk-od) SET_SCLK_OD="$2"; shift 2 ;;
		--mclk-od) SET_MCLK_OD="$2"; shift 2 ;;
		--flutter) FLUTTER_SECS="$2"; shift 2 ;;
		--flutter-duty) FLUTTER_ON_MS="${2%%/*}"; FLUTTER_OFF_MS="${2##*/}"; shift 2 ;;
		--abort-on-fail) ABORT_ON_FAIL=1; shift ;;
		--drm-debug) DRM_DEBUG=1; shift ;;
		-h|--help) sed -n '2,84p' "$0"; exit 0 ;;
		*) echo "unknown option: $1" >&2; exit 1 ;;
	esac
done

[ "$(id -u)" -eq 0 ] || { echo "run as root (sudo $0 ...)" >&2; exit 1; }

# ---------------------------------------------------------------- setup

LOGDIR="$(pwd)/pp-smoke-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$LOGDIR"
RUNLOG="$LOGDIR/run.log"
SAMPLES="$LOGDIR/samples.csv"
DMESG="$LOGDIR/dmesg.log"

FAILS=0
WARNS=0
PHASES=0
declare -a VERDICTS

# the log file is written first and the terminal is best effort: after a
# GPU reset the desktop (and this tty) may die under us
log() { local l; l="$(date +%H:%M:%S) $*"; printf '%s\n' "$l" >> "$RUNLOG"; printf '%s\n' "$l" 2>/dev/null || true; }
kmsg() { echo "pp_smoke: $*" > /dev/kmsg 2>/dev/null || true; }
die() { log "FATAL: $*"; exit 1; }
warn() { WARNS=$((WARNS + 1)); log "  WARNING: $*"; }

# find the amdgpu card (PP_SMOKE_FAKE_DEV=<dir> points everything at a
# mock tree instead, for exercising the script itself off the box)
CARD=""
if [ -n "${PP_SMOKE_FAKE_DEV:-}" ]; then
	CARD="$PP_SMOKE_FAKE_DEV/card0"
	DEV="$CARD/device"
	HWMON="$DEV/hwmon/hwmon0"
	PMINFO="$PP_SMOKE_FAKE_DEV/amdgpu_pm_info"
	DYNDBG="$PP_SMOKE_FAKE_DEV/dynamic_debug_control"
else
	for c in /sys/class/drm/card[0-9]*; do
		[ -e "$c/device/driver" ] || continue
		case "$(readlink -f "$c/device/driver")" in
			*/amdgpu) CARD="$c"; break ;;
		esac
	done
	[ -n "$CARD" ] || die "no amdgpu card under /sys/class/drm"
	DEV="$CARD/device"
	MINOR="${CARD##*/card}"
	HWMON="$(ls -d "$DEV"/hwmon/hwmon* 2>/dev/null | head -1)"
	PMINFO="/sys/kernel/debug/dri/$MINOR/amdgpu_pm_info"
	DYNDBG=/sys/kernel/debug/dynamic_debug/control
fi

[ -f "$DEV/pp_dpm_sclk" ] || die "$DEV/pp_dpm_sclk missing: PowerPlay not active?"
[ -n "$HWMON" ] || die "no hwmon under $DEV"

sysfs_snapshot() {
	{
		echo "## $(date)"
		echo "## uname: $(uname -r)   module: $(modinfo -F srcversion amdgpu 2>/dev/null)"
		for f in power_dpm_force_performance_level power_dpm_state pp_num_states \
			 pp_cur_state pp_dpm_sclk pp_dpm_mclk pp_dpm_pcie pp_od_clk_voltage \
			 pp_sclk_od pp_mclk_od gpu_busy_percent mem_busy_percent; do
			[ -e "$DEV/$f" ] && { echo "--- $f"; timeout 5 cat "$DEV/$f" 2>&1; }
		done
		echo "--- hwmon ($HWMON)"
		for f in "$HWMON"/{temp1_input,temp1_crit,fan1_input,fan1_target,fan1_min,fan1_max,pwm1,pwm1_enable,pwm1_min,pwm1_max,power1_cap,power1_cap_min,power1_cap_max,power1_cap_default,freq1_input,freq2_input}; do
			[ -e "$f" ] && printf '%s: %s\n' "${f##*/}" "$(timeout 5 cat "$f" 2>&1)"
		done
		[ -r "$PMINFO" ] && { echo "--- amdgpu_pm_info"; timeout 5 sed -n '1,12p' "$PMINFO"; }
	} > "$1"
}

# verbose logging: dynamic debug on the amd/pm sources (paths in an
# external-module build are absolute, so match by basename glob)
enable_dyndbg() {
	local on="$1" op
	[ -w "$DYNDBG" ] || { log "dynamic debug control not writable, skipping verbose kernel logging"; return; }
	[ "$on" = 1 ] && op="+p" || op="-p"
	for f in si_hwmgr.c si_smumgr.c si_powertune.c hwmgr.c hardwaremanager.c \
		 pp_psm.c amd_powerplay.c amdgpu_dpm.c amdgpu_pm.c smu_helper.c; do
		echo "module amdgpu file *$f $op" > "$DYNDBG" 2>/dev/null \
			|| echo "file *$f $op" > "$DYNDBG" 2>/dev/null \
			|| log "  dyndbg: could not set $op on $f"
	done
	if [ "$on" = 1 ]; then
		grep -E 'si_hwmgr|si_smumgr|pp_psm|amd_powerplay' "$DYNDBG" | grep '=p' > "$LOGDIR/dyndbg.txt"
		log "dynamic debug enabled on $(wc -l < "$LOGDIR/dyndbg.txt") amd/pm call sites"
	fi
}

# ------------------------------------------------------------- sampling

cur_level() {  # index of the '*' line in pp_dpm_sclk, -1 if none
	timeout 5 awk '/\*/ {sub(":", "", $1); print $1; f=1; exit} END {if (!f) print -1}' "$DEV/pp_dpm_sclk" 2>/dev/null || echo -1
}
rd() { timeout 5 cat "$1" 2>/dev/null || echo "-"; }
pminfo_field() {  # pminfo_field "(SCLK)" -> MHz number
	[ -r "$PMINFO" ] || { echo "-"; return; }
	timeout 5 awk -v k="$1" 'index($0, k) {print $1; exit}' "$PMINFO" 2>/dev/null || echo "-"
}

SAMPLER_PID=""
CUR_PHASE="setup"
MAINPID=$$
start_sampler() {
	echo "time,phase,dpm_level,cur_level,pmi_sclk_mhz,pmi_mclk_mhz,pmi_vddgfx_mv,temp_mc,fan_rpm,pwm,gpu_busy,cur_state" > "$SAMPLES"
	(
		while kill -0 "$MAINPID" 2>/dev/null; do
			printf '%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s\n' \
				"$(date +%H:%M:%S)" "$(cat "$LOGDIR/.phase" 2>/dev/null)" \
				"$(rd "$DEV/power_dpm_force_performance_level")" "$(cur_level)" \
				"$(pminfo_field '(SCLK)')" "$(pminfo_field '(MCLK)')" "$(pminfo_field '(VDDGFX)')" \
				"$(rd "$HWMON/temp1_input")" "$(rd "$HWMON/fan1_input")" "$(rd "$HWMON/pwm1")" \
				"$(rd "$DEV/gpu_busy_percent")" "$(rd "$DEV/pp_cur_state")" >> "$SAMPLES"
			sleep 1
		done
	) &
	SAMPLER_PID=$!
}
set_phase() { CUR_PHASE="$1"; echo "$1" > "$LOGDIR/.phase"; }

# ------------------------------------------------------------ dmesg gate

DMESG_PID=""
DMESG_MARK=0
start_dmesg() {
	dmesg -w --time-format reltime > "$DMESG" 2>/dev/null &
	DMESG_PID=$!
	sleep 0.5
}
mark_dmesg() { DMESG_MARK=$(wc -l < "$DMESG"); }

BAD_RE='ring [a-z0-9_]* timeout|timeout, signaled seq|GPU reset|gpu recover|amdgpu: .*reset|failed|Failed|FAILED|si failed to send message|si_.* failed|SMC.*(fail|error)|WARNING:|Call Trace|BUG:|Oops|over temperature|under temperature|CTF|[^a-z]hung[^a-z]|[^a-z]stall|NULL pointer|soft lockup'
# things that match BAD_RE but are known-benign
BENIGN_RE='pp_smoke:|snap-|apparmor|audit:|fusermount|hp-wmi|usb .*device descriptor|Deferring console'
# a phase that hits one of these ends the run
FATAL_RE='ring [a-z0-9_]* timeout|GPU reset begin|gpu recover'

# check_phase NAME -> appends a verdict; returns 1 on failure
check_phase() {
	local name="$1" new bad n
	sync
	sleep 1
	new="$(tail -n +"$((DMESG_MARK + 1))" "$DMESG")"
	bad="$(printf '%s\n' "$new" | grep -E "$BAD_RE" | grep -vE "$BENIGN_RE" || true)"
	n=$(printf '%s' "$bad" | grep -c . || true)
	PHASES=$((PHASES + 1))
	if [ "$n" -gt 0 ]; then
		FAILS=$((FAILS + 1))
		VERDICTS+=("FAIL  $name ($n suspicious dmesg lines)")
		log "  >> FAIL: $name -- $n suspicious dmesg lines:"
		printf '%s\n' "$bad" | head -20 | sed 's/^/     /' >> "$RUNLOG"
		printf '%s\n' "$bad" | head -20 | sed 's/^/     /' 2>/dev/null || true
		if printf '%s\n' "$bad" | grep -qE "$FATAL_RE"; then
			# the GPU was reset: VRAM is gone, every context is dead and
			# the desktop is probably going down. Nothing after this
			# point would measure the driver, so save what we can and stop.
			if [ -r "$DEV/devcoredump/data" ]; then
				cat "$DEV/devcoredump/data" > "$LOGDIR/devcoredump.txt" 2>/dev/null \
					&& log "  saved $DEV/devcoredump/data -> devcoredump.txt"
			fi
			log "  >> FATAL: gfx ring timeout / GPU reset during '$name', aborting the run"
			exit 3
		fi
		[ "$ABORT_ON_FAIL" = 1 ] && { log "aborting on first failure"; exit 2; }
		return 1
	fi
	VERDICTS+=("ok    $name")
	log "  ok: $name"
	return 0
}

phase_begin() {
	set_phase "$1"
	log "=== PHASE: $1"
	kmsg "PHASE $1"
	mark_dmesg
}

# --------------------------------------------------------------- helpers

set_dpm_level() {
	local want="$1" got
	echo "$want" > "$DEV/power_dpm_force_performance_level" 2>>"$RUNLOG" \
		|| log "  write '$want' to power_dpm_force_performance_level failed"
	got="$(rd "$DEV/power_dpm_force_performance_level")"
	[ "$got" = "$want" ] || warn "level readback '$got' != '$want'"
}

sample_line() {
	log "  levels sclk=[$(awk '{printf "%s%s ", $2, ($3=="*")?"*":""}' "$DEV/pp_dpm_sclk")] mclk=[$(awk '{printf "%s%s ", $2, ($3=="*")?"*":""}' "$DEV/pp_dpm_mclk")] pmi sclk=$(pminfo_field '(SCLK)') mclk=$(pminfo_field '(MCLK)') vddgfx=$(pminfo_field '(VDDGFX)') temp=$(rd "$HWMON/temp1_input") fan=$(rd "$HWMON/fan1_input") pwm=$(rd "$HWMON/pwm1") busy=$(rd "$DEV/gpu_busy_percent")%"
}

hold() {  # hold SECS: wait, logging a sample line at start, middle and end
	local s="$1"
	sample_line
	sleep "$((s / 2))"
	sample_line
	sleep "$((s - s / 2))"
	sample_line
}

LOAD_PIDS=()
LOAD_KIND=""
EXT_LOAD=0

# external load (e.g. GTA IV under Wine): pids matching --wait-proc
ext_procs() { [ -n "$WAIT_PROC" ] && pgrep -f "$WAIT_PROC" 2>/dev/null || true; }

# 1 if the load (spawned or external) has at least one live process
load_alive() {
	if [ "$EXT_LOAD" = 1 ]; then
		[ -n "$(ext_procs | head -1)" ]
	else
		local p
		for p in "${LOAD_PIDS[@]}"; do kill -0 "$p" 2>/dev/null && return 0; done
		return 1
	fi
}

# wait_for_external_load: block until `pgrep -f "$WAIT_PROC"` matches,
# then profiling starts. Returns 1 on timeout (caller aborts, it must not
# fall back to glmark2 and misattribute a GTA IV hang to the wrong load).
wait_for_external_load() {
	local pat="$1" timeout="$2" waited=0 found=""
	[ -n "$pat" ] || return 1
	log "load: waiting for '$pat' to spawn (timeout ${timeout}s, start the game now)..."
	kmsg "WAIT $pat"
	while :; do
		found="$(pgrep -f "$pat" 2>/dev/null | head -5)"
		if [ -n "$found" ]; then
			EXT_LOAD=1
			LOAD_KIND="external:$pat"
			log "load: found '$pat': $(echo "$found" | tr '\n' ' ')"
			kmsg "FOUND $pat"
			sample_line
			return 0
		fi
		if [ "$timeout" -gt 0 ] && [ "$waited" -ge "$timeout" ]; then
			log "load: timed out after ${timeout}s waiting for '$pat' (pgrep -f found nothing)"
			return 1
		fi
		sleep 1; waited=$((waited + 1))
		[ $((waited % 15)) -eq 0 ] && log "load: still waiting for '$pat' (${waited}s)..."
	done
}

# heavy glmark2 scene list: terrain/jellyfish/shadow/refract are the
# shader- and bandwidth-heaviest scenes it has, and looping them keeps
# the card pinned instead of glmark2's default light rotation
GLMARK2_HEAVY="-b terrain -b jellyfish -b shadow -b refract -b bump:bump-render=height -b buffer:update-fraction=0.5:update-dispersion=0.9"

# Desktop session discovery. No sudo -E needed (sudo-rs on Ubuntu >= 25.10
# has no -E): pick the desktop user (--user, else SUDO_USER, else the
# owner of the seat via loginctl, else logname) and lift DISPLAY /
# WAYLAND_DISPLAY / XAUTHORITY / XDG_RUNTIME_DIR / DBUS_SESSION_BUS_ADDRESS
# out of the environment of one of their session processes.
SESSION_ENV=()
resolve_session() {
	local pid v var
	if [ -z "$LOAD_USER" ]; then
		LOAD_USER="${SUDO_USER:-}"
		[ -n "$LOAD_USER" ] || LOAD_USER="$(loginctl list-sessions --no-legend 2>/dev/null | awk '$3 != "root" && $3 != "gdm" {print $3; exit}')"
		[ -n "$LOAD_USER" ] || LOAD_USER="$(logname 2>/dev/null)"
	fi
	if [ -z "$LOAD_USER" ] || ! id "$LOAD_USER" >/dev/null 2>&1; then
		log "session: cannot determine the desktop user (use --user NAME)"
		return 1
	fi
	# explicit values win, then the caller's own environment; root's own
	# runtime dir / bus are never the desktop user's, drop them
	[ -n "$LOAD_DISPLAY" ] && export DISPLAY="$LOAD_DISPLAY"
	if [ "$LOAD_USER" != root ]; then
		unset XDG_RUNTIME_DIR DBUS_SESSION_BUS_ADDRESS
	fi
	if [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
		for pid in $(pgrep -u "$LOAD_USER" -x '(gnome-shell|kwin_wayland|kwin_x11|plasmashell|Xorg|Xwayland|sway|xfwm4|mutter)' 2>/dev/null) \
			   $(pgrep -u "$LOAD_USER" 2>/dev/null); do
			[ -r "/proc/$pid/environ" ] || continue
			if tr '\0' '\n' < "/proc/$pid/environ" 2>/dev/null | grep -qE '^(DISPLAY|WAYLAND_DISPLAY)='; then
				for var in DISPLAY WAYLAND_DISPLAY XAUTHORITY XDG_RUNTIME_DIR DBUS_SESSION_BUS_ADDRESS XDG_SESSION_TYPE; do
					v="$(tr '\0' '\n' < "/proc/$pid/environ" | sed -n "s/^$var=//p" | head -1)"
					[ -n "$v" ] && export "$var=$v"
				done
				log "session: took display env from pid $pid ($(cat "/proc/$pid/comm" 2>/dev/null))"
				break
			fi
		done
	fi
	if [ -z "${DISPLAY:-}" ] && [ -z "${WAYLAND_DISPLAY:-}" ]; then
		log "session: no DISPLAY/WAYLAND_DISPLAY found for $LOAD_USER, trying DISPLAY=:0"
		export DISPLAY=:0
	fi
	[ -n "${XDG_RUNTIME_DIR:-}" ] || export XDG_RUNTIME_DIR="/run/user/$(id -u "$LOAD_USER")"
	[ -n "${DBUS_SESSION_BUS_ADDRESS:-}" ] || export DBUS_SESSION_BUS_ADDRESS="unix:path=$XDG_RUNTIME_DIR/bus"
	SESSION_ENV=()
	for var in DISPLAY WAYLAND_DISPLAY XAUTHORITY XDG_RUNTIME_DIR DBUS_SESSION_BUS_ADDRESS XDG_SESSION_TYPE; do
		[ -n "${!var:-}" ] && SESSION_ENV+=("$var=${!var}")
	done
	log "session: user=$LOAD_USER ${SESSION_ENV[*]}"
	return 0
}

# as_user CMD...: run as the desktop user with the session env, no sudo
as_user() {
	if [ -n "$LOAD_USER" ] && [ "$LOAD_USER" != root ] && command -v runuser >/dev/null; then
		runuser -u "$LOAD_USER" -- env "${SESSION_ENV[@]}" "$@"
	elif [ -n "$LOAD_USER" ] && [ "$LOAD_USER" != root ] && command -v setpriv >/dev/null; then
		setpriv --reuid="$LOAD_USER" --regid="$(id -g "$LOAD_USER")" --init-groups env "${SESSION_ENV[@]}" "$@"
	else
		env "${SESSION_ENV[@]}" "$@"
	fi
}

# spawn_load CMD LOGSUFFIX: run CMD as the desktop user, record its pid
spawn_load() {
	local cmd="$1" tag="$2"
	as_user bash -c "exec $cmd" > "$LOGDIR/load-$tag.log" 2>&1 &
	LOAD_PIDS+=("$!")
}

# every process under the spawned pids (runuser -> GL app)
load_procs() {
	local p
	for p in "${LOAD_PIDS[@]}"; do
		echo "$p"
		pgrep -P "$p" 2>/dev/null
	done
}

start_load() {
	local i n
	[ "$NO_LOAD" = 1 ] && { log "load: disabled (--no-load)"; return; }
	if [ -n "$WAIT_PROC" ]; then
		resolve_session 2>/dev/null || true
		if ! wait_for_external_load "$WAIT_PROC" "$WAIT_TIMEOUT"; then
			log "load: aborting, '$WAIT_PROC' never spawned; re-run with --wait-timeout 0 to wait forever or without --wait-proc for the built-in load"
			exit 2
		fi
		return
	fi
	resolve_session || { log "load: no desktop session, running without load"; NO_LOAD=1; return; }
	if [ -n "$LOAD_CMD" ]; then
		LOAD_KIND="custom"
		log "load: starting '$LOAD_CMD'"
		spawn_load "$LOAD_CMD" 0
	elif command -v glmark2 >/dev/null; then
		if [ "$LIGHT_LOAD" = 1 ]; then
			LOAD_KIND="glmark2"
			log "load: glmark2 default rotation, 1 instance (--light)"
			spawn_load "glmark2 --run-forever --fullscreen" 0
		else
			LOAD_KIND="glmark2-heavy"
			log "load: glmark2 heavy scenes x$LOAD_JOBS (terrain/jellyfish/shadow/refract/bump/effect2d/buffer)"
			spawn_load "glmark2 --run-forever --fullscreen $GLMARK2_HEAVY" 0
			for i in $(seq 2 "$LOAD_JOBS"); do
				spawn_load "glmark2 --run-forever --size 1280x720 $GLMARK2_HEAVY" "$i"
			done
		fi
	elif command -v vkcube >/dev/null; then
		LOAD_KIND="vkcube"
		n=$([ "$LIGHT_LOAD" = 1 ] && echo 1 || echo "$LOAD_JOBS")
		log "load: vkcube x$n"
		for i in $(seq 1 "$n"); do spawn_load "vkcube" "$i"; done
	elif command -v glxgears >/dev/null; then
		LOAD_KIND="glxgears"
		n=$([ "$LIGHT_LOAD" = 1 ] && echo 1 || echo "$LOAD_JOBS")
		log "load: glxgears x$n (weak load; install glmark2 for a real one)"
		spawn_load "glxgears -fullscreen" 0
		for i in $(seq 2 "$n"); do spawn_load "glxgears" "$i"; done
	else
		log "load: no glmark2/vkcube/glxgears in PATH, running without load"
		NO_LOAD=1
		return
	fi
	sleep 4
	local alive=0 p
	for p in "${LOAD_PIDS[@]}"; do kill -0 "$p" 2>/dev/null && alive=$((alive + 1)); done
	if [ "$alive" -eq 0 ]; then
		log "load: every instance exited early, see load-*.log:"
		tail -5 "$LOGDIR"/load-0.log | sed 's/^/     /' | tee -a "$RUNLOG"
		NO_LOAD=1
		LOAD_PIDS=()
	else
		log "load: $alive/${#LOAD_PIDS[@]} instances running ($LOAD_KIND), $(load_procs | wc -l) processes"
	fi
}

stop_load() {
	if [ "$EXT_LOAD" = 1 ]; then
		log "load: external '$WAIT_PROC' left running (never killed)"
		return
	fi
	[ "${#LOAD_PIDS[@]}" -gt 0 ] || return
	local p
	resume_load
	for p in $(load_procs); do kill "$p" 2>/dev/null; done
	for p in "${LOAD_PIDS[@]}"; do wait "$p" 2>/dev/null; done
	LOAD_PIDS=()
	log "load: stopped"
}

# freeze / thaw the GL processes: the card goes idle within a frame and
# comes back at full tilt, which is the fastest way to force repeated
# low<->high state switches (150<->top MCLK) with a display up.
# Skipped for external loads (never SIGSTOP someone's game).
pause_load()  { [ "$EXT_LOAD" = 1 ] && return 0; local p; for p in $(load_procs); do kill -STOP "$p" 2>/dev/null; done; }
resume_load() { [ "$EXT_LOAD" = 1 ] && return 0; local p; for p in $(load_procs); do kill -CONT "$p" 2>/dev/null; done; }

# ------------------------------------------------------------- teardown

cleanup() {
	trap - EXIT INT TERM
	set_phase "teardown"
	log "=== teardown"
	stop_load
	echo auto > "$DEV/power_dpm_force_performance_level" 2>/dev/null
	[ -e "$HWMON/pwm1_enable" ] && echo 2 > "$HWMON/pwm1_enable" 2>/dev/null
	if [ "$DO_OD" = 1 ] && [ -e "$DEV/pp_od_clk_voltage" ]; then
		echo r > "$DEV/pp_od_clk_voltage" 2>/dev/null
		echo c > "$DEV/pp_od_clk_voltage" 2>/dev/null
	fi
	if [ -n "${SAVED_POWER_CAP:-}" ] && [ "$SAVED_POWER_CAP" != "-" ] &&
	   [ -e "$HWMON/power1_cap" ]; then
		echo "$SAVED_POWER_CAP" > "$HWMON/power1_cap" 2>/dev/null
		log "power1_cap restored to $(rd "$HWMON/power1_cap")"
	fi
	if [ -n "${SAVED_SCLK_OD:-}" ] && [ "$SAVED_SCLK_OD" != "-" ]; then
		echo "$SAVED_SCLK_OD" > "$DEV/pp_sclk_od" 2>/dev/null
		echo "$SAVED_MCLK_OD" > "$DEV/pp_mclk_od" 2>/dev/null
		log "clocks: OverDrive restored (pp_sclk_od=$SAVED_SCLK_OD pp_mclk_od=$SAVED_MCLK_OD)"
	fi
	[ -n "$SAMPLER_PID" ] && kill "$SAMPLER_PID" 2>/dev/null
	sysfs_snapshot "$LOGDIR/sysfs-after.txt"
	enable_dyndbg 0
	[ "$DRM_DEBUG" = 1 ] && echo 0 > /sys/module/drm/parameters/debug 2>/dev/null
	kmsg "END fails=$FAILS phases=$PHASES"
	sleep 1
	[ -n "$DMESG_PID" ] && kill "$DMESG_PID" 2>/dev/null
	log ""
	log "=== SUMMARY: $((PHASES - FAILS))/$PHASES phases ok, $FAILS failed, $WARNS behavioural warnings (grep WARNING run.log)"
	for v in "${VERDICTS[@]}"; do log "  $v"; done
	if grep -qE 'ring [a-z0-9_]* timeout|GPU reset' "$DMESG"; then
		log "  !! gfx ring timeout / GPU reset seen in dmesg.log"
	fi
	log "logs: $LOGDIR"
	[ "$FAILS" -eq 0 ]
}
trap cleanup EXIT
trap 'log "interrupted"; exit 130' INT TERM
# keep going if the terminal/desktop dies (GPU reset), the logs are on disk
trap '' HUP PIPE

# ================================================================== run

log "PowerPlay smoke test on $CARD ($(cat "$DEV/vendor" 2>/dev/null):$(cat "$DEV/device" 2>/dev/null)), $PHASE_SECS s/phase, logs in $LOGDIR"
log "kernel $(uname -r), amdgpu srcversion $(modinfo -F srcversion amdgpu 2>/dev/null)"
start_dmesg
kmsg "START $(date)"
if ! grep -q 'powerplay: SI DPM enabled\|hwmgr_sw_init smu backed is si_smu' "$DMESG" && ! dmesg | grep -q 'hwmgr_sw_init smu backed is si_smu'; then
	log "WARNING: no PowerPlay SI marker in dmesg, is this the legacy si_dpm module?"
fi
sysfs_snapshot "$LOGDIR/sysfs-before.txt"
enable_dyndbg 1
[ "$DRM_DEBUG" = 1 ] && echo 0x2 > /sys/module/drm/parameters/debug
start_sampler

NLEVELS=$(grep -c . "$DEV/pp_dpm_sclk" 2>/dev/null); NLEVELS=${NLEVELS:-0}; NLEVELS=${NLEVELS%%[^0-9]*}; NLEVELS=${NLEVELS:-0}
LEVELS_OK=1
if [ "$NLEVELS" -eq 0 ]; then
	# legacy si_dpm has no emit_clock_levels: no per-level view, only the
	# forced-level and load phases are meaningful (A/B runs)
	LEVELS_OK=0; NLEVELS=1
	log "WARNING: pp_dpm_sclk unreadable ($(cat "$DEV/pp_dpm_sclk" 2>&1 | head -1)): legacy backend? level checks and manual/profile/OD phases are skipped"
fi
TOP=$((NLEVELS - 1))
log "state: $(rd "$DEV/pp_num_states" | head -1), $NLEVELS DPM levels, cur_state=$(rd "$DEV/pp_cur_state")"
log "pp_dpm_sclk:"; sed 's/^/     /' "$DEV/pp_dpm_sclk" | tee -a "$RUNLOG"
log "pp_dpm_mclk:"; sed 's/^/     /' "$DEV/pp_dpm_mclk" | tee -a "$RUNLOG"

# 1. idle baseline
phase_begin "idle-auto"
set_dpm_level auto
hold "$PHASE_SECS"
check_phase "idle-auto"

# 1b. clocks: the smoke test runs at stock unless --keep-od, so that an
# overclock cannot masquerade as a DPM fault. The user's OD is restored
# in teardown.
SAVED_SCLK_OD=""; SAVED_MCLK_OD=""
# the user may run a raised power cap (OD TDP); restore theirs, not the default
SAVED_POWER_CAP="$(rd "$HWMON/power1_cap")"
if [ -e "$DEV/pp_sclk_od" ]; then
	SAVED_SCLK_OD="$(rd "$DEV/pp_sclk_od")"; SAVED_MCLK_OD="$(rd "$DEV/pp_mclk_od")"
	if [ "$KEEP_OD" = 0 ] && { [ "$SAVED_SCLK_OD" != 0 ] || [ "$SAVED_MCLK_OD" != 0 ]; }; then
		log "clocks: OverDrive is active (pp_sclk_od=$SAVED_SCLK_OD pp_mclk_od=$SAVED_MCLK_OD), testing at stock; use --keep-od to test the overclock"
		echo 0 > "$DEV/pp_sclk_od" 2>>"$RUNLOG"; echo 0 > "$DEV/pp_mclk_od" 2>>"$RUNLOG"
		sleep 2
		log "pp_dpm_sclk at stock:"; sed 's/^/     /' "$DEV/pp_dpm_sclk" >> "$RUNLOG"
		log "pp_dpm_mclk at stock:"; sed 's/^/     /' "$DEV/pp_dpm_mclk" >> "$RUNLOG"
	elif [ "$KEEP_OD" = 1 ]; then
		log "clocks: keeping OverDrive (pp_sclk_od=$SAVED_SCLK_OD pp_mclk_od=$SAVED_MCLK_OD)"
	fi
	# explicit per-clock values for the run (MHz, 0 = stock), to split a
	# hang between the core and the memory side
	if [ -n "$SET_SCLK_OD" ] || [ -n "$SET_MCLK_OD" ]; then
		[ -n "$SET_SCLK_OD" ] && { echo "$SET_SCLK_OD" > "$DEV/pp_sclk_od" 2>>"$RUNLOG" || warn "pp_sclk_od <- $SET_SCLK_OD rejected"; }
		[ -n "$SET_MCLK_OD" ] && { echo "$SET_MCLK_OD" > "$DEV/pp_mclk_od" 2>>"$RUNLOG" || warn "pp_mclk_od <- $SET_MCLK_OD rejected"; }
		sleep 2
		log "clocks: running with pp_sclk_od=$(rd "$DEV/pp_sclk_od") pp_mclk_od=$(rd "$DEV/pp_mclk_od")"
		log "pp_dpm_sclk:"; sed 's/^/     /' "$DEV/pp_dpm_sclk" >> "$RUNLOG"
		log "pp_dpm_mclk:"; sed 's/^/     /' "$DEV/pp_dpm_mclk" >> "$RUNLOG"
	fi
fi

# 2. the load comes up with the level pinned at the top: no DPM
# transition can happen, so a hang here is the load/clocks, not switching
phase_begin "load-pinned-high"
set_dpm_level high
sleep 2
start_load
hold "$PHASE_SECS"
[ "$NO_LOAD" = 1 ] || [ "$LEVELS_OK" = 0 ] || [ "$(cur_level)" = "$TOP" ] || warn "pinned high but SMC at $(cur_level)"
check_phase "load-pinned-high"

# 2a. release to auto under load: the SMC now switches levels (and MCLK)
# on its own against the live display
phase_begin "load-auto"
set_dpm_level auto
hold "$PHASE_SECS"
if [ "$NO_LOAD" = 0 ] && [ "$LEVELS_OK" = 1 ]; then
	lvl="$(cur_level)"
	[ "$lvl" = "$TOP" ] || log "  NOTE: under load current level is $lvl, not top ($TOP)"
fi
check_phase "load-auto"

# 2b. soak: full load in auto for a while, the plain "does it choke" test
if [ "$SOAK_SECS" -gt 0 ] && [ "$NO_LOAD" = 0 ]; then
	phase_begin "soak-auto-${SOAK_SECS}s"
	set_dpm_level auto
	t0=$(date +%s); tmax=0; nsamp=0; nthr=0; livemin=999999
	while [ $(( $(date +%s) - t0 )) -lt "$SOAK_SECS" ]; do
		sleep 5
		sample_line
		t="$(rd "$HWMON/temp1_input")"
		[ "$t" != "-" ] && [ "$t" -gt "$tmax" ] 2>/dev/null && tmax="$t"
		# live SPLL clock (amdgpu_pm_info SCLK) vs the level's nominal:
		# a gap is PowerTune pulling the clock down inside the level
		live="$(pminfo_field '(SCLK)')"
		nom="$(awk '/\*/ {gsub("Mhz", "", $2); print $2; exit}' "$DEV/pp_dpm_sclk" 2>/dev/null)"
		if [ -n "$live" ] && [ "$live" != "-" ] && [ -n "$nom" ]; then
			nsamp=$((nsamp + 1))
			[ "$live" -lt "$livemin" ] && livemin="$live"
			[ "$live" -lt $((nom * 95 / 100)) ] && nthr=$((nthr + 1))
		fi
		alive=0; load_alive && alive=1
		if [ "$alive" -eq 0 ]; then
			if [ "$EXT_LOAD" = 1 ]; then warn "external load '$WAIT_PROC' exited during soak"; else warn "load died during soak (see load-*.log)"; fi
			break
		fi
	done
	log "  soak done: peak temp $((tmax / 1000)) C, level now $(cur_level), live sclk min $livemin MHz, $nthr/$nsamp samples >5% below the level clock (PowerTune throttling)"
	[ "$LEVELS_OK" = 0 ] || [ "$(cur_level)" = "$TOP" ] || log "  NOTE: not at top level at the end of the soak (thermal/power throttling or load starved?)"
	check_phase "soak-auto-${SOAK_SECS}s"
fi

# 2c. burst: freeze/thaw the load so the SMC has to walk the whole
# ladder down and up on every edge - each thaw is a 150->top MCLK switch
# against a live display, the SI gfx-hang case - then rapid low/high
# forced-level flips, which are the SMC message path under load
if [ "$BURST_N" -gt 0 ] && [ "$NO_LOAD" = 0 ]; then
	phase_begin "burst-x$BURST_N"
	set_dpm_level auto
	# the SMC steps down on its own activity hysteresis, a few seconds
	# after the load goes quiet: hold each freeze until the level really
	# drops (or 6 s), so every thaw is a genuine bottom->top walk.
	# External loads (GTA IV) are never frozen; the game itself drives
	# the transitions, so only the forced-level flips below run.
	edges=0; drops=0; dropsum=0; prev="$(cur_level)"
	if [ "$EXT_LOAD" = 1 ]; then
		log "  external load: skipping freeze/thaw (game drives the transitions)"
	else
	for i in $(seq 1 "$BURST_N"); do
		pause_load
		w=0
		while [ "$w" -lt 12 ]; do
			sleep 0.5; w=$((w + 1))
			l="$(cur_level)"
			[ "$l" -ge 0 ] && [ "$l" -lt "$TOP" ] && break
		done
		l="$(cur_level)"
		if [ "$l" -ge 0 ] && [ "$l" -lt "$TOP" ]; then drops=$((drops + 1)); dropsum=$((dropsum + w)); fi
		[ "$l" != "$prev" ] && edges=$((edges + 1)); prev="$l"
		echo "$(date +%H:%M:%S),burst-x$BURST_N,paused,$l,$(pminfo_field '(SCLK)'),$(pminfo_field '(MCLK)'),$(pminfo_field '(VDDGFX)'),$(rd "$HWMON/temp1_input"),-,$(rd "$HWMON/pwm1"),-,-" >> "$SAMPLES"
		resume_load; sleep 2
		l="$(cur_level)"; [ "$l" != "$prev" ] && edges=$((edges + 1)); prev="$l"
		[ $((i % 5)) -eq 0 ] && log "  cycle $i/$BURST_N: level $l after thaw, $edges level edges, $drops drops so far"
	done
	log "  freeze/thaw done: $edges level edges, $drops/$BURST_N freezes reached a lower level (avg drop latency $((drops > 0 ? dropsum * 5 / drops : 0)) x100 ms)"
	[ "$drops" -ge $((BURST_N / 2)) ] || log "  NOTE: the card stayed at the top level through most freezes; the SMC did not step down within 6 s of the load going quiet"
	fi
	log "  rapid low/high flips x$BURST_N"
	for i in $(seq 1 "$BURST_N"); do
		echo low > "$DEV/power_dpm_force_performance_level" 2>>"$RUNLOG" || { log "  write failed at flip $i (GPU in reset?)"; break; }; sleep 0.7
		echo high > "$DEV/power_dpm_force_performance_level" 2>>"$RUNLOG" || { log "  write failed at flip $i (GPU in reset?)"; break; }; sleep 0.7
	done
	sample_line
	[ "$LEVELS_OK" = 0 ] || [ "$(cur_level)" = "$TOP" ] || warn "not at top after the last 'high' (at $(cur_level))"
	# low -> auto is different from low -> high: 'high' is one forced
	# jump, 'auto' hands the SMC the whole ladder to climb under load,
	# with the 900 -> 1150 mV step between levels 1 and 2 in the middle
	log "  rapid low/auto flips x$BURST_N (SMC-driven ramp under load)"
	for i in $(seq 1 "$BURST_N"); do
		echo low > "$DEV/power_dpm_force_performance_level" 2>>"$RUNLOG" || { log "  write failed at low/auto flip $i (GPU in reset?)"; break; }; sleep 1
		echo auto > "$DEV/power_dpm_force_performance_level" 2>>"$RUNLOG" || { log "  write failed at low/auto flip $i (GPU in reset?)"; break; }; sleep 1.5
	done
	sample_line
	set_dpm_level auto
	sleep 2
	check_phase "burst-x$BURST_N"
fi

# 2d. flutter: what a browser does to DPM. Short GPU bursts separated by
# short idles make the SMC ramp up and back down several times a second
# instead of a few times a minute, which is the pattern the ring timeouts
# during ordinary desktop use appear under. Runs until the time is up or
# the GPU resets, checking dmesg every 30 s so a hang is attributed to
# this phase rather than the next one.
if [ "$FLUTTER_SECS" -gt 0 ] && [ "$NO_LOAD" = 0 ]; then
	phase_begin "flutter-${FLUTTER_SECS}s"
	set_dpm_level auto
	if [ "$EXT_LOAD" = 1 ]; then
		# GTA IV drives its own bursts; just observe the SMC under the
		# game for FLUTTER_SECS instead of manufacturing churn.
		log "  external load: observing '$WAIT_PROC' for $FLUTTER_SECS s (no manufactured churn)"
		t0=$(date +%s); edges=0; prev="$(cur_level)"; next_check=$(( $(date +%s) + 10 ))
		while [ $(( $(date +%s) - t0 )) -lt "$FLUTTER_SECS" ]; do
			sleep 2
			l="$(cur_level)"; [ "$l" != "$prev" ] && edges=$((edges + 1)); prev="$l"
			if [ "$(date +%s)" -ge "$next_check" ]; then
				next_check=$(( $(date +%s) + 10 ))
				sample_line
				log "  $edges level edges, $(( $(date +%s) - t0 ))s elapsed"
				load_alive || { log "  external load exited, ending flutter early"; break; }
				echo auto > "$DEV/power_dpm_force_performance_level" 2>/dev/null ||
					{ log "  sysfs write failed, GPU in reset?"; break; }
			fi
		done
		log "  flutter done: $edges level edges in $(( $(date +%s) - t0 ))s"
		[ "$edges" -gt 0 ] || warn "no DPM transitions happened: the card stayed at one level, so this phase proved nothing"
		check_phase "flutter-${FLUTTER_SECS}s"
	else
	log "  $FLUTTER_SECS s of ${FLUTTER_ON_MS}ms load / ${FLUTTER_OFF_MS}ms idle bursts (browser-like DPM churn)"
	t0=$(date +%s); edges=0; cycles=0; drops=0; prev="$(cur_level)"; next_check=$(( $(date +%s) + 10 ))
	while [ $(( $(date +%s) - t0 )) -lt "$FLUTTER_SECS" ]; do
		# up: load until the SMC has actually climbed (or the cap)
		resume_load
		w=0
		while [ "$w" -lt "$FLUTTER_WAIT" ]; do
			sleep 0.2; w=$((w + 1))
			l="$(cur_level)"
			[ "$l" -gt 0 ] && break
		done
		l="$(cur_level)"; [ "$l" != "$prev" ] && edges=$((edges + 1)); prev="$l"
		sleep "$(awk -v m="$FLUTTER_ON_MS" 'BEGIN{printf "%.3f", m/1000}')"

		# down: idle until it has actually dropped. The SMC needs
		# seconds of quiet to step down, so a fixed short sleep leaves
		# the card pinned at the top and produces no transitions at all.
		pause_load
		w=0
		while [ "$w" -lt "$FLUTTER_WAIT" ]; do
			sleep 0.2; w=$((w + 1))
			l="$(cur_level)"
			[ "$l" = 0 ] && { drops=$((drops + 1)); break; }
		done
		l="$(cur_level)"; [ "$l" != "$prev" ] && edges=$((edges + 1)); prev="$l"
		cycles=$((cycles + 1))
		if [ "$(date +%s)" -ge "$next_check" ]; then
			next_check=$(( $(date +%s) + 10 ))
			sample_line
			log "  $cycles cycles, $edges level edges, $drops full drops, $(( $(date +%s) - t0 ))s elapsed"
			# a reset makes every sysfs write fail; stop early and let
			# check_phase below record it
			echo auto > "$DEV/power_dpm_force_performance_level" 2>/dev/null ||
				{ log "  sysfs write failed, GPU in reset?"; break; }
		fi
	done
	resume_load
	log "  flutter done: $cycles cycles, $edges level edges, $drops full drops in $(( $(date +%s) - t0 ))s"
	[ "$edges" -gt 0 ] || warn "no DPM transitions happened: the card stayed at one level, so this phase proved nothing"
	check_phase "flutter-${FLUTTER_SECS}s"
	fi
fi

# 3. forced high / low / auto under load
for lv in high low auto; do
	phase_begin "load-$lv"
	set_dpm_level "$lv"
	hold "$PHASE_SECS"
	case "$lv" in
		high) [ "$LEVELS_OK" = 0 ] || [ "$(cur_level)" = "$TOP" ] || warn "high did not pin to level $TOP (at $(cur_level))" ;;
		low)  [ "$LEVELS_OK" = 0 ] || [ "$(cur_level)" = 0 ] || warn "low did not pin to level 0 (at $(cur_level))" ;;
	esac
	check_phase "load-$lv"
done

if [ "$LEVELS_OK" = 1 ]; then
# 4. manual: every single level, then a ceiling, then all
phase_begin "manual-levels"
set_dpm_level manual
for i in $(seq 0 "$TOP"); do
	log "  pp_dpm_sclk <- $i"
	echo "$i" > "$DEV/pp_dpm_sclk" 2>>"$RUNLOG" || log "  write failed"
	sleep "$((PHASE_SECS / 2 > 3 ? PHASE_SECS / 2 : 3))"
	sample_line
	lvl="$(cur_level)"
	if [ "$lvl" -gt "$i" ]; then
		warn "ceiling $i exceeded, SMC at $lvl"
	elif [ "$lvl" -lt "$i" ]; then
		log "  NOTE: ceiling $i, SMC at $lvl (SMC6 can only pin the top level; a mid level is a ceiling it rides under load)"
	fi
done
if [ "$TOP" -ge 1 ]; then
	log "  pp_dpm_sclk <- '0 1' (ceiling at 1, auto below)"
	echo "0 1" > "$DEV/pp_dpm_sclk" 2>>"$RUNLOG"
	sleep 3; sample_line
	lvl="$(cur_level)"; [ "$lvl" -le 1 ] || warn "ceiling 1 ignored, at $lvl"
fi
log "  pp_dpm_mclk <- $TOP (bundled levels: same effect as sclk)"
echo "$TOP" > "$DEV/pp_dpm_mclk" 2>>"$RUNLOG"; sleep 3; sample_line
log "  pp_dpm_sclk <- all"
echo "$(seq -s ' ' 0 "$TOP")" > "$DEV/pp_dpm_sclk" 2>>"$RUNLOG"; sleep 3; sample_line
check_phase "manual-levels"

# 5. manual mask must survive a state switch (display config / readjust)
phase_begin "manual-persist"
echo "$TOP" > "$DEV/pp_dpm_sclk" 2>>"$RUNLOG"
sleep 2
# a power_dpm_state write dispatches a READJUST task through PSM
cat "$DEV/power_dpm_state" > "$LOGDIR/.pds"
echo performance > "$DEV/power_dpm_state" 2>>"$RUNLOG"
sleep 3; sample_line
[ "$(cur_level)" = "$TOP" ] || warn "manual level $TOP lost across readjust (at $(cur_level))"
cat "$LOGDIR/.pds" > "$DEV/power_dpm_state" 2>/dev/null
sleep 2
set_dpm_level auto
check_phase "manual-persist"

# 6. profiling levels
#
# Caveat: amdgpu_ctx remembers the pstate a GL/VK context saw when it was
# created and restores it when that context is destroyed
# (amdgpu_ctx_fini -> amdgpu_ctx_set_stable_pstate). A load generator
# that cycles contexts (glmark2 changes scenes) therefore keeps snapping
# the level back to what it was before the phase; that is upstream
# behaviour, not the backend. Such a revert is reported as a NOTE; use
# --load 'glxgears -fullscreen' (one long-lived context) for a strict
# check of the profile levels.
CTX_NOTE="reverted by a context teardown (amdgpu_ctx stable_pstate restore), not the backend; re-run with --load 'glxgears -fullscreen' for a strict check"
for lv in profile_standard profile_min_sclk profile_min_mclk profile_peak; do
	phase_begin "$lv"
	echo "$lv" > "$DEV/power_dpm_force_performance_level" 2>>"$RUNLOG" \
		|| warn "write '$lv' to power_dpm_force_performance_level failed"
	sleep 3; sample_line
	got="$(rd "$DEV/power_dpm_force_performance_level")"
	if [ "$got" != "$lv" ]; then
		if [ "$NO_LOAD" = 0 ]; then
			log "  NOTE: level reads '$got' 3 s after writing '$lv': $CTX_NOTE"
		else
			warn "level readback '$got' != '$lv'"
		fi
	else
		case "$lv" in
			profile_peak)
				[ "$(cur_level)" = "$TOP" ] || warn "profile_peak not at top (at $(cur_level))"
				[ "$(rd "$HWMON/pwm1")" = 255 ] || log "  NOTE: pwm1=$(rd "$HWMON/pwm1") during profile_peak (expected 255)" ;;
			profile_min_*)
				[ "$(cur_level)" = 0 ] || warn "$lv not at level 0 (at $(cur_level))" ;;
			profile_standard)
				[ "$(cur_level)" -le "$((TOP > 0 ? TOP - 1 : 0))" ] || warn "profile_standard above level $((TOP - 1)) (at $(cur_level))" ;;
		esac
	fi
	sleep "$((PHASE_SECS - 3 > 1 ? PHASE_SECS - 3 : 1))"
	check_phase "$lv"
done
phase_begin "profile-exit"
set_dpm_level auto
sleep 3; sample_line
pw="$(rd "$HWMON/pwm1")"
[ "$pw" != 255 ] || warn "fan still at pwm1=255 after leaving profile_peak"
check_phase "profile-exit"

fi  # LEVELS_OK

# 7. fan control round trip
if [ -e "$HWMON/pwm1_enable" ]; then
	phase_begin "fan-manual"
	f0="$(rd "$HWMON/fan1_input")"
	echo 1 > "$HWMON/pwm1_enable" 2>>"$RUNLOG"
	echo 255 > "$HWMON/pwm1" 2>>"$RUNLOG"
	sleep 5; sample_line
	f1="$(rd "$HWMON/fan1_input")"
	[ "$f1" -gt "$f0" ] 2>/dev/null || log "  NOTE: fan1_input $f0 -> $f1 at pwm 255 (no rise; '-' = read ENOENT = tach period 0, likely no tachometer wire on this board)"
	echo 100 > "$HWMON/pwm1" 2>>"$RUNLOG"
	sleep 4; sample_line
	echo 2 > "$HWMON/pwm1_enable" 2>>"$RUNLOG"
	sleep 3; sample_line
	log "  pwm1_enable back to $(rd "$HWMON/pwm1_enable")"
	check_phase "fan-manual"
fi

# 8. OverDrive (opt-in)
if [ "$DO_OD" = 1 ] && [ -e "$DEV/pp_od_clk_voltage" ]; then
	phase_begin "od-sclk"
	log "  pp_od_clk_voltage before:"; sed 's/^/     /' "$DEV/pp_od_clk_voltage" | tee -a "$RUNLOG"
	top_sclk=$(awk -v t="$TOP" '$1==t":" {gsub("Mhz","",$2); print $2}' "$DEV/pp_dpm_sclk")
	log "  s $TOP $((top_sclk + 25)) ; c"
	echo "s $TOP $((top_sclk + 25))" > "$DEV/pp_od_clk_voltage" 2>>"$RUNLOG" || log "  OD sclk write rejected"
	echo c > "$DEV/pp_od_clk_voltage" 2>>"$RUNLOG"
	set_dpm_level high
	hold "$PHASE_SECS"
	log "  pp_dpm_sclk now:"; sed 's/^/     /' "$DEV/pp_dpm_sclk" | tee -a "$RUNLOG"
	set_dpm_level auto
	echo r > "$DEV/pp_od_clk_voltage" 2>>"$RUNLOG"; echo c > "$DEV/pp_od_clk_voltage" 2>>"$RUNLOG"
	sleep 2
	check_phase "od-sclk"

	if [ "$DO_OD_MCLK" = 1 ]; then
		phase_begin "od-mclk"
		top_mclk=$(awk -v t="$TOP" '$1==t":" {gsub("Mhz","",$2); print $2}' "$DEV/pp_dpm_mclk")
		log "  m $TOP $((top_mclk + 25)) ; c   (all levels pin to it while a display is active)"
		echo "m $TOP $((top_mclk + 25))" > "$DEV/pp_od_clk_voltage" 2>>"$RUNLOG" || log "  OD mclk write rejected"
		echo c > "$DEV/pp_od_clk_voltage" 2>>"$RUNLOG"
		hold "$PHASE_SECS"
		log "  pp_dpm_mclk now:"; sed 's/^/     /' "$DEV/pp_dpm_mclk" | tee -a "$RUNLOG"
		echo r > "$DEV/pp_od_clk_voltage" 2>>"$RUNLOG"; echo c > "$DEV/pp_od_clk_voltage" 2>>"$RUNLOG"
		sleep 2
		check_phase "od-mclk"
	fi

	if [ -e "$HWMON/power1_cap" ] && [ -e "$HWMON/power1_cap_max" ]; then
		phase_begin "power-cap"
		cap0="$(rd "$HWMON/power1_cap")"; capmax="$(rd "$HWMON/power1_cap_max")"
		log "  power1_cap $cap0 -> $capmax"
		echo "$capmax" > "$HWMON/power1_cap" 2>>"$RUNLOG" || log "  power1_cap write rejected"
		sleep 3; log "  power1_cap now $(rd "$HWMON/power1_cap")"
		hold "$((PHASE_SECS / 2 > 2 ? PHASE_SECS / 2 : 2))"
		echo "${SAVED_POWER_CAP:-$(cat "$HWMON/power1_cap_default")}" > "$HWMON/power1_cap" 2>>"$RUNLOG"
		sleep 2; log "  power1_cap restored to $(rd "$HWMON/power1_cap")"
		check_phase "power-cap"
	fi
fi

# 9. display config change under load (opt-in): SMC re-upload mid-load
if [ "$DO_DPMS" = 1 ]; then
	phase_begin "dpms-under-load"
	if command -v xset >/dev/null && [ -n "${DISPLAY:-}" ]; then
		xs() { as_user xset "$@"; }
		for i in 1 2; do
			log "  xset dpms force off"
			xs dpms force off 2>>"$RUNLOG"; sleep 4; sample_line
			log "  xset dpms force on"
			xs dpms force on 2>>"$RUNLOG"; sleep 4; sample_line
		done
	else
		log "  xset/DISPLAY not available, skipping"
	fi
	check_phase "dpms-under-load"
fi

# 10. back to idle: levels should drop
phase_begin "unload-auto"
stop_load
# killing the load destroys its contexts, and amdgpu_ctx_fini puts the
# level back to whatever each context saw at creation (possibly a
# profile_* from an earlier phase), so ask for auto explicitly
lvl_after_kill="$(rd "$DEV/power_dpm_force_performance_level")"
[ "$lvl_after_kill" = auto ] || log "  NOTE: level was '$lvl_after_kill' after the load exited (context-teardown restore), setting auto"
set_dpm_level auto
sleep "$PHASE_SECS"
sample_line
[ "$NO_LOAD" = 1 ] || [ "$LEVELS_OK" = 0 ] || [ "$(cur_level)" -lt "$TOP" ] || log "  NOTE: still at top level $PHASE_SECS s after unload"
check_phase "unload-auto"

[ "$FAILS" -eq 0 ] && exit 0 || exit 1
