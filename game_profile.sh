#!/usr/bin/env bash
#
# game_profile.sh: profile EVERYTHING while a game runs, in one shot.
#
# Target box (this is where it was written for): Ubuntu 26.10 "stonking",
# kernel 7.3.0-rc3+, Intel i5-4590 (Haswell 4C/15GiB), AMD amdgpu (Oland /
# Radeon HD 8570) + Intel i915, Wayland (GNOME), Wine.
#
# What it captures, all timestamped into one run directory:
#   * system snapshot  - uname/lscpu/lsblk/GPU driver+clocks/session/sysctl,
#                        pulled BEFORE any profiler starts, so the profile is
#                        tied to the exact machine state
#   * sysprof.syscap   - system-wide CPU sampling + scheduler + disk + memory
#                        + network stats + perf stack traces + RAPL energy
#                        (the centerpiece; sysprof sees the whole system)
#   * MangoHud CSV     - FPS, frametime, frame graph, CPU/GPU/RAM/VRAM, temps,
#                        auto-started via autostart_log (overlay + log)
#   * perf data        - kernel symbol sampling + perf stat counters
#   * trace-cmd .dat   - amdgpu_bo_move ring (every VRAM/GTT/system move)
#   * bpftrace         - scheduler runqueue latency, vmscan/writeback counts
#   * vmstat/iostat    - system load, run queue, block I/O
#   * gpu-samples.csv  - amdgpu clocks/level/VRAM/GTT/temp at an interval
#   * dmesg.log        - full ring buffer, with amdgpu/TTM/GPU-reset ALERTs
#
# Usage:
#   sudo ./game_profile.sh [options] -- <game command...>
#   sudo ./game_profile.sh [options]            # wait for the game to appear
#   sudo ./game_profile.sh --pid 12345          # profile an already-running game
#
#   -d, --dur SECONDS     stop after SECONDS even if the game is still up
#                         (default 0 = run until the game exits)
#   -c, --cmd "CMD"       launch CMD as the game (quoted; recommended so
#                         MangoHud + perf attach from the very first frame)
#       --pid PID         attach to an already-running game PID
#       --wait-pat RE     when not launching, pgrep pattern that means "game up"
#                         (default: GTAIV\.exe|wine)
#       --wait-timeout S  give up waiting for the game after S seconds (0=off)
#       --interval SEC    sensor/vmstat sample interval (default 1)
#       --out DIR         run directory (default ./game-profile-<timestamp>)
#       --hotkey NAME     in-game key that drops a timestamped marker
#                         (scrolllock, pause, f9-f12, kpenter, ...; default
#                         scrolllock). Enter in this terminal also marks.
#       --power-profile P pass --power-profile= to sysprof
#                         (power-saver|balanced|performance; off by default)
#       --memprof         enable sysprof allocation tracing (heavy)
#       --perf-system-wide  perf record -a instead of just the game PID
#       --no-sysprof      skip sysprof
#       --no-mangohud     skip the MangoHud overlay + CSV log
#       --no-perf         skip perf stat/record (needs root)
#       --no-trace        skip trace-cmd amdgpu_bo_move
#       --no-bpftrace     skip bpftrace scheduler/vmscan
#       --no-sensors      skip vmstat/iostat/gpu-samples
#   -h, --help            show this
#
# Needs a root ticket for perf / trace-cmd / bpftrace / dmesg (this box runs
# with perf_event_paranoid=4). The script runs `sudo -v` up front; if that
# fails it keeps going with everything root-only disabled and says so.
#
# Example (launch + profile GTA IV through Wine, auto-detect the rest):
#   sudo ./game_profile.sh -- /usr/bin/wine ~/GTAIV/GTAIV.exe
#
# Example (profile whatever game you start yourself):
#   sudo ./game_profile.sh --wait-pat 'GTAIV\.exe|Heroic|wine' --dur 600
#
# After the run, open <out>/sysprof.syscap in `sysprof` (GUI) and read the
# CSVs. A SUMMARY.txt is written at the end.
#
set -u

DUR=0
CMD=()
PID=""
WAIT_PAT='GTAIV\.exe|wine'
WAIT_TIMEOUT=300
INTERVAL=1
OUT=""
HOTKEY=scrolllock
POWER_PROFILE=""
MEMPROF=0
PERF_SYSTEM_WIDE=0
DO_SYSPROF=1
DO_MANGOHUD=1
DO_PERF=1
DO_TRACE=1
DO_BPFTRACE=1
DO_SENSORS=1

usage() { sed -n '2,/^set -u$/p' "$0" | head -n -1; exit "${1:-0}"; }

while [ $# -gt 0 ]; do
	case "$1" in
		-d|--dur) DUR="$2"; shift 2 ;;
		-d*) DUR="${1#-d}"; shift ;;
		--dur=*) DUR="${1#*=}"; shift ;;
		-c|--cmd) CMD=($2); shift 2 ;;
		--cmd=*) read -r -a CMD <<<"${1#*=}"; shift ;;
		--pid) PID="$2"; shift 2 ;;
		--pid=*) PID="${1#*=}"; shift ;;
		--wait-pat) WAIT_PAT="$2"; shift 2 ;;
		--wait-pat=*) WAIT_PAT="${1#*=}"; shift ;;
		--wait-timeout) WAIT_TIMEOUT="$2"; shift 2 ;;
		--wait-timeout=*) WAIT_TIMEOUT="${1#*=}"; shift ;;
		--interval) INTERVAL="$2"; shift 2 ;;
		--interval=*) INTERVAL="${1#*=}"; shift ;;
		--out) OUT="$2"; shift 2 ;;
		--out=*) OUT="${1#*=}"; shift ;;
		--hotkey) HOTKEY="$2"; shift 2 ;;
		--hotkey=*) HOTKEY="${1#*=}"; shift ;;
		--no-hotkey) HOTKEY=none; shift ;;
		--power-profile) POWER_PROFILE="$2"; shift 2 ;;
		--power-profile=*) POWER_PROFILE="${1#*=}"; shift ;;
		--memprof) MEMPROF=1; shift ;;
		--perf-system-wide) PERF_SYSTEM_WIDE=1; shift ;;
		--no-sysprof) DO_SYSPROF=0; shift ;;
		--no-mangohud) DO_MANGOHUD=0; shift ;;
		--no-perf) DO_PERF=0; shift ;;
		--no-trace) DO_TRACE=0; shift ;;
		--no-bpftrace) DO_BPFTRACE=0; shift ;;
		--no-sensors) DO_SENSORS=0; shift ;;
		-h|--help) usage 0 ;;
		--) shift; CMD=("$@"); break ;;
		*) echo "unknown option: $1 (see --help)" >&2; exit 1 ;;
	esac
done

RUN_DUR="$DUR"; [ "$RUN_DUR" -eq 0 ] && RUN_DUR=86400   # 0 = run until the game exits
[ -n "$OUT" ] || OUT="$(pwd)/game-profile-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$OUT"
RUNLOG="$OUT/run.log"
SAMPLES="$OUT/gpu-samples.csv"
DMESG="$OUT/dmesg.log"
ALERTS="$OUT/alerts.log"
: > "$ALERTS"

log() { local l; l="$(date +%H:%M:%S) $*"; printf '%s\n' "$l" >> "$RUNLOG"; printf '%s\n' "$l" 2>/dev/null || true; }
die() { log "FATAL: $*"; exit 1; }
rd() { timeout 5 cat "$1" 2>/dev/null || echo "-"; }
have() { command -v "$1" >/dev/null 2>&1; }

# ---------------------------------------------------------------- root ticket
# perf_event_paranoid=4 blocks unprivileged perf entirely; trace-cmd and
# bpftrace and `dmesg -w` also want root. Grab one ticket up front so the
# whole run can use it, but never make the run depend on it.
SUDO=""
if [ "$(id -u)" -ne 0 ]; then
	if sudo -v 2>/dev/null; then SUDO="sudo"; log "root ticket acquired (perf/trace/bpftrace/dmesg enabled)"
	else log "WARNING: no root ticket -> perf, trace-cmd, bpftrace and dmesg -w disabled."
	     log "         Run 'sudo -v' first for the full capture."; fi
else
	log "running as root"
fi
runc() { if [ -n "$SUDO" ]; then $SUDO "$@"; else "$@"; fi; }

# ------------------------------------------------------- 1. system snapshot
# Pulled before anything starts, so the profile is tied to the exact machine
# state (kernel, clocks, driver, session, tuned sysctls).
log "=== system snapshot -> $OUT/system.txt"
{
	echo "## $(date -Is)"
	echo "## kernel $(uname -r)  cmdline: $(cat /proc/cmdline)"
	echo "## os: $( . /etc/os-release; echo "$PRETTY_NAME")"
	echo
	echo "--- lscpu"; lscpu 2>/dev/null
	echo; echo "--- memory"; free -h 2>/dev/null
	echo; echo "--- block"; lsblk -o NAME,SIZE,TYPE,MOUNTPOINT,MODEL 2>/dev/null
	echo; echo "--- gpu"; lspci -nnk 2>/dev/null | grep -EA3 'VGA|3D|Display' || true
	echo; echo "--- drm cards / drivers"
	for c in /sys/class/drm/card[0-9]*; do
		[ -e "$c/device/driver" ] || continue
		printf '%s -> %s\n' "$c" "$(readlink -f "$c/device/driver")"
	done 2>/dev/null
	echo; echo "--- amdgpu clocks / level / mem (baseline)"
	for c in /sys/class/drm/card[0-9]*; do
		[ -e "$c/device/pp_dpm_sclk" ] || continue
		echo "  $c"
		for f in pp_sclk_od pp_mclk_od pp_dpm_sclk pp_dpm_mclk pp_dpm_pcie \
			 power_dpm_force_performance_level power_dpm_state pp_cur_state \
			 mem_info_vram_total mem_info_vram_used mem_info_gtt_total mem_info_gtt_used; do
			[ -e "$c/device/$f" ] && printf '    %-38s %s\n' "$f" "$(rd "$c/device/$f")"
		done
		for h in "$c"/device/hwmon/hwmon*/; do
			for f in temp1_input pwm1 pwm1_enable power1_cap freq1_input freq2_input; do
				[ -e "$h$f" ] && printf '    %-38s %s\n' "hwmon/$f" "$(rd "$h$f")"
			done
		done
	done 2>/dev/null
	echo; echo "--- amdgpu module"; modinfo amdgpu 2>/dev/null | grep -E '^(filename|version|srcversion|parm:)' || true
	echo; echo "--- session"; echo "XDG_SESSION_TYPE=$XDG_SESSION_TYPE DISPLAY=$DISPLAY WAYLAND_DISPLAY=$WAYLAND_DISPLAY"
	echo; echo "--- sysctl"; sysctl vm.swappiness vm.vfs_cache_pressure vm.dirty_ratio \
		vm.dirty_background_ratio vm.dirty_expire_centisecs kernel.sched_migration_cost_ns \
		kernel.perf_event_paranoid kernel.kptr_restrict 2>/dev/null || true
	echo; echo "--- io schedulers"; cat /sys/block/sd*/queue/scheduler 2>/dev/null || true
	echo; echo "--- cpu freq"; cat /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor 2>/dev/null | sort | uniq -c || true
	echo; echo "--- tool versions"
	for t in sysprof-cli sysprof mangohud perf bpftrace trace-cmd vmstat iostat; do
		printf '    %-12s ' "$t"; command -v "$t" >/dev/null 2>&1 && "$t" --version 2>&1 | head -1 || echo MISSING
	done
} > "$OUT/system.txt" 2>&1

# ------------------------------------------------------------ 2. GPU sysfs
CARD=""; DEV=""; HWMON=""; PMINFO=""
for c in /sys/class/drm/card[0-9]*; do
	[ -e "$c/device/driver" ] || continue
	case "$(readlink -f "$c/device/driver")" in
		*/amdgpu) CARD="$c"; break ;;
	esac
done
if [ -n "$CARD" ]; then
	DEV="$CARD/device"; HWMON="$(ls -d "$DEV"/hwmon/hwmon* 2>/dev/null | head -1)"
	PMINFO="/sys/kernel/debug/dri/${CARD##*/card}/amdgpu_pm_info"
fi
[ -n "$HWMON" ] || HWMON="$(ls -d /sys/class/drm/card*/device/hwmon/hwmon* 2>/dev/null | head -1)"

# ------------------------------------------------- 3. profilers (background)
PIDS=()          # background profiler pids to kill at teardown
start_bg() { local name="$1"; shift; "$@" >>"$OUT/$name.log" 2>&1 & PIDS+=("$!"); }

# --- sysprof: the centerpiece. System-wide CPU + scheduler + disk + memory +
#     network stats + perf stack traces + RAPL energy. It records until it gets
#     SIGINT, then decodes symbols and finalizes the .syscap.
SYSPID=""
if [ "$DO_SYSPROF" = 1 ]; then
	have sysprof-cli || { log "sysprof-cli missing -> sysprof disabled"; DO_SYSPROF=0; }
fi
if [ "$DO_SYSPROF" = 1 ]; then
	# --no-debuginfod matters: without it the final symbol decode blocks on
	# network debuginfod lookups (44s+ on this box, vs 3s with it).
	SPF=(sysprof-cli -f --no-debuginfod --scheduler --session-bus --rapl --speedtrack)
	[ "$MEMPROF" = 1 ] && SPF+=(--memprof)
	[ -n "$POWER_PROFILE" ] && SPF+=(--power-profile="$POWER_PROFILE")
	pgrep -x gnome-shell >/dev/null 2>&1 && SPF+=(--gnome-shell)
	"${SPF[@]}" "$OUT/sysprof.syscap" >>"$OUT/sysprof.log" 2>&1 &
	SYSPID=$!
	sleep 1
	log "sysprof: recording (pid $SYSPID) -> sysprof.syscap"
fi

# --- MangoHud: overlay + auto-started CSV log. Only possible when we launch
#     the game (LD_PRELOAD cannot be injected into a running process).
MANGO_CFG=""
if [ "$DO_MANGOHUD" = 1 ]; then
	have mangohud || { log "mangohud missing -> overlay disabled"; DO_MANGOHUD=0; }
fi
if [ "$DO_MANGOHUD" = 1 ]; then
	MANGO_DIR="$OUT/mangologs"; mkdir -p "$MANGO_DIR"
	MANGO_CFG="output_folder=$MANGO_DIR,autostart_log=1,log_interval=100,log_duration=0,full,fps,frametime,frame_timing,cpu_stats,gpu_stats,ram,vram,gpu_temp,cpu_temp,throttling_status,engine_short_names,resolution,font_size=16,position=top-left,background_alpha=0.5,toggle_hud=Shift_L+F12,toggle_logging=Shift_L+F2"
	log "mangohud: overlay + CSV -> $MANGO_DIR"
fi

# --- perf: kernel symbols + counters. Needs the root ticket (paranoid=4).
PERFPID=""
if [ "$DO_PERF" = 1 ]; then
	if [ -z "$SUDO" ]; then log "perf: skipped (no root; perf_event_paranoid=4)"; DO_PERF=0
	elif ! have perf; then log "perf: missing"; DO_PERF=0
	elif [ "$PERF_SYSTEM_WIDE" = 1 ]; then
		runc perf record -F 99 -g -a -o "$OUT/perf.data" -- sleep "$RUN_DUR" >>"$OUT/perf-record.log" 2>&1 &
		PERFPID=$!
		log "perf: record -a -> perf.data (pid $PERFPID)"
	fi
fi

# --- trace-cmd: amdgpu_bo_move ring (VRAM/GTT/system moves), proven pattern
TRACEFS=""; TRACE_EV=""; T_SAVED_ENABLE=""; T_SAVED_ON=""; T_SAVED_KB=""
TRACEPID=""
if [ "$DO_TRACE" = 1 ]; then
	if [ -z "$SUDO" ]; then log "trace-cmd: skipped (no root)"; DO_TRACE=0
	elif ! have trace-cmd; then log "trace-cmd: missing"; DO_TRACE=0
	else
		for d in /sys/kernel/tracing /sys/kernel/debug/tracing; do
			[ -w "$d/trace_marker" ] && { TRACEFS="$d"; break; }
		done
		if [ -z "$TRACEFS" ]; then log "trace-cmd: no writable tracefs -> disabled"; DO_TRACE=0
		else
			TRACE_EV="$TRACEFS/events/amdgpu/amdgpu_bo_move/enable"
			if [ ! -e "$TRACE_EV" ]; then log "trace-cmd: no amdgpu_bo_move event -> disabled"; DO_TRACE=0
			else
				T_SAVED_ENABLE="$(cat "$TRACE_EV" 2>/dev/null)"
				T_SAVED_ON="$(cat "$TRACEFS/tracing_on" 2>/dev/null)"
				T_SAVED_KB="$(awk '{ if ($0 ~ /expanded:/) { n=$NF; gsub(/[^0-9]/,"",n); print n } else print $1; exit }' "$TRACEFS/buffer_size_kb" 2>/dev/null)"
				echo 32768 > "$TRACEFS/buffer_size_kb" 2>/dev/null || true
				: > "$TRACEFS/trace" 2>/dev/null
				echo 1 > "$TRACE_EV" 2>/dev/null
				echo 1 > "$TRACEFS/tracing_on" 2>/dev/null
				log "trace-cmd: amdgpu_bo_move enabled via $TRACEFS"
			fi
		fi
	fi
fi

# --- bpftrace: scheduler runqueue latency + vmscan/writeback + amdgpu counts
BPFPID=""
if [ "$DO_BPFTRACE" = 1 ]; then
	if [ -z "$SUDO" ]; then log "bpftrace: skipped (no root)"; DO_BPFTRACE=0
	elif ! have bpftrace; then log "bpftrace: missing"; DO_BPFTRACE=0
	else
		runc bpftrace -e '
			tracepoint:sched:sched_wakeup,tracepoint:sched:sched_wakeup_new { @wake[args->pid] = nsecs; }
			tracepoint:sched:sched_switch /@wake[args->next_pid]/ { $d = nsecs - @wake[args->next_pid]; @runq_lat = hist($d); delete(@wake[args->next_pid]); }
			tracepoint:sched:sched_switch { @switches = count(); }
			kprobe:shrink_* { @[func] = count(); }
			tracepoint:writeback:writeback_dirty_page { @dirty_pages = count(); }
			tracepoint:amdgpu:amdgpu_bo_move { @bo_move = count(); }
			tracepoint:amdgpu:amdgpu_cs_ioctl { @cs_ioctl = count(); }
			END { print(@); clear(@); }' > "$OUT/bpftrace.txt" 2>&1 &
		BPFPID=$!
		log "bpftrace: runqueue latency + vmscan + amdgpu counts (pid $BPFPID)"
	fi
fi

# --- sensors / load: vmstat + iostat + gpu sample CSV + dmesg watcher
if [ "$DO_SENSORS" = 1 ]; then
	if have vmstat; then start_bg vmstat vmstat "$INTERVAL" "$RUN_DUR"; fi
	if have iostat; then start_bg iostat iostat -x "$INTERVAL" "$RUN_DUR"; fi
	if [ -n "$DEV" ]; then
		{
			echo "time,phase,od_sclk,od_mclk,level,pmi_sclk,pmi_mclk,vram_used,vis_used,gtt_used,temp"
			while kill -0 "$$" 2>/dev/null; do
				printf '%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s\n' \
					"$(date +%H:%M:%S)" "$(cat "$OUT/.phase" 2>/dev/null)" \
					"$(rd "$DEV/pp_sclk_od")" "$(rd "$DEV/pp_mclk_od")" \
					"$(timeout 5 awk '/\*/ {sub(":","",$1); print $1; f=1; exit} END {if (!f) print -1}' "$DEV/pp_dpm_sclk" 2>/dev/null)" \
					"$(timeout 5 awk -v k='(SCLK)' 'index($0,k){print $1; exit}' "$PMINFO" 2>/dev/null)" \
					"$(timeout 5 awk -v k='(MCLK)' 'index($0,k){print $1; exit}' "$PMINFO" 2>/dev/null)" \
					"$(rd "$DEV/mem_info_vram_used")" "$(rd "$DEV/mem_info_vis_vram_used")" \
					"$(rd "$DEV/mem_info_gtt_used")" "$(rd "$HWMON/temp1_input")" >> "$SAMPLES"
				sleep "$INTERVAL"
			done
		} >> "$OUT/sampler.err" 2>&1 &
		PIDS+=("$!")
	fi
	# dmesg watcher (root). New amdgpu/TTM/GPU-reset lines go to alerts.log
	if [ -n "$SUDO" ] || [ -r /dev/kmsg ]; then
		: > "$DMESG"
		( runc dmesg -w --time-format reltime > "$DMESG" 2>/dev/null ) &
		DMESG_PID=$!; PIDS+=("$DMESG_PID")
	fi
fi
DMESG_MARK=0
mark_dmesg() { [ -f "$DMESG" ] && DMESG_MARK=$(wc -l < "$DMESG") || DMESG_MARK=0; }
BAD_RE='amdgpu.*(fault|-TTM|ttm|evict|fail|Failed|ERROR|error|timeout|reset|wedged|corrupt|stalled|Retry)|TTM.*(fail|error|evict)|ring [a-z0-9_]* timeout|GPU reset|WARNING:|Call Trace|BUG:|Oops'
check_dmesg() {  # log new BAD_RE hits since last check
	local new bad
	[ -f "$DMESG" ] || return 0
	new="$(tail -n +"$((DMESG_MARK + 1))" "$DMESG" 2>/dev/null)"
	[ -n "$new" ] || return 0
	DMESG_MARK=$(wc -l < "$DMESG")
	bad="$(printf '%s\n' "$new" | grep -E "$BAD_RE" || true)"
	[ -n "$bad" ] || return 0
	printf '[%s] %s\n' "$(date +%H:%M:%S)" "$bad" >> "$ALERTS"
	log "  ALERT:"; printf '%s\n' "$bad" | head -8 | sed 's/^/     /'
}

# ---------------------------------------------------------- in-game marker
TRIGGER="$OUT/.hotkey-trigger"; : > "$TRIGGER"
HOTKEY_PID=""
hotkey_code() {
	case "${1,,}" in
		scrolllock) echo 70 ;;  pause) echo 119 ;;  numlock) echo 69 ;;
		f9) echo 67 ;; f10) echo 68 ;; f11) echo 87 ;; f12) echo 88 ;;
		insert) echo 110 ;; home) echo 102 ;; end) echo 107 ;;
		pageup) echo 104 ;; pagedown) echo 109 ;;
		kpenter) echo 96 ;; kpplus) echo 78 ;; kpminus) echo 74 ;;
		''|*[!0-9]*) return 1 ;; *) echo "$1" ;;
	esac
}
write_hotkey_listener() {
	cat > "$OUT/.hotkey.py" <<'PYEOF'
import os, re, select, struct, sys, time
code, trigger = int(sys.argv[1]), sys.argv[2]
EVENT = struct.Struct("llHHi"); EV_KEY = 1
def keyboards():
    override = os.environ.get("HOTKEY_DEVICES")
    if override: return override.split()
    devs = []
    for blk in open("/proc/bus/input/devices").read().split("\n\n"):
        h = re.search(r"^H: Handlers=(.*)$", blk, re.M)
        e = re.search(r"^B: EV=([0-9a-f]+)$", blk, re.M)
        if not h or not e or "kbd" not in h.group(1).split(): continue
        if not int(e.group(1), 16) & (1 << 20): continue
        devs += ["/dev/input/" + w for w in h.group(1).split() if w.startswith("event")]
    return devs
fds, last, rescan = {}, 0.0, 0.0
while True:
    if not fds and time.monotonic() >= rescan:
        rescan = time.monotonic() + 10
        for d in keyboards():
            try: fds[os.open(d, os.O_RDONLY | os.O_NONBLOCK)] = d
            except OSError: pass
        if not fds: print("hotkey: no keyboard device readable", file=sys.stderr, flush=True); sys.exit(3)
    ready, _, _ = select.select(list(fds), [], [], 2)
    for fd in ready:
        try: data = os.read(fd, EVENT.size * 64)
        except OSError: data = b""
        if not data: os.close(fd); del fds[fd]; continue
        for off in range(0, len(data) - EVENT.size + 1, EVENT.size):
            _, _, typ, c, val = EVENT.unpack_from(data, off)
            if typ == EV_KEY and c == code and val == 1 and time.monotonic() - last > 3:
                last = time.monotonic()
                with open(trigger, "a") as f: f.write("x\n")
PYEOF
}
hotkey_start() {
	[ "$HOTKEY" != "none" ] || return 0
	local code
	code="$(hotkey_code "$HOTKEY")" || { log "hotkey: unknown key '$HOTKEY' -> disabled"; HOTKEY=none; return 0; }
	have python3 || { log "hotkey: python3 missing -> disabled"; HOTKEY=none; return 0; }
	write_hotkey_listener
	python3 "$OUT/.hotkey.py" "$code" "$TRIGGER" 2>>"$RUNLOG" &
	HOTKEY_PID=$!
	sleep 0.5
	if kill -0 "$HOTKEY_PID" 2>/dev/null; then
		log "marker: press $HOTKEY (code $code) in-game, or Enter here"
	else
		log "marker: listener exited (see run.log) -> hotkey disabled"; HOTKEY_PID=""; HOTKEY=none
	fi
}

MARK_N=0
snapshot_now() {  # snapshot_now <file> [title]
	{
		echo "## $(date -Is)  ${2:-snapshot}"
		echo "## kernel $(uname -r)  amdgpu $(modinfo -F srcversion amdgpu 2>/dev/null)"
		for f in pp_sclk_od pp_mclk_od pp_dpm_sclk pp_dpm_mclk power_dpm_force_performance_level pp_cur_state; do
			[ -e "$DEV/$f" ] && { echo "--- $f"; rd "$DEV/$f"; }
		done
		for f in mem_info_vram_total mem_info_vram_used mem_info_vis_vram_total mem_info_vis_vram_used mem_info_gtt_total mem_info_gtt_used; do
			[ -e "$DEV/$f" ] && printf '%s: %s\n' "$f" "$(rd "$DEV/$f")"
		done
		[ -n "$HWMON" ] && for f in temp1_input pwm1 power1_cap freq1_input freq2_input; do
			[ -e "$HWMON/$f" ] && printf '%s: %s\n' "$f" "$(rd "$HWMON/$f")"
		done
		[ -r "$PMINFO" ] && { echo "--- amdgpu_pm_info"; timeout 5 sed -n '1,12p' "$PMINFO"; }
	} > "$1" 2>/dev/null
}
mark_artifact() {  # mark_artifact <how>
	MARK_N=$((MARK_N + 1))
	local n=$MARK_N ts; ts="$(date +%H:%M:%S)"
	[ -n "$TRACEFS" ] && printf 'game_profile ARTIFACT #%d (%s) %s\n' "$n" "$1" "$ts" >> "$TRACEFS/trace_marker" 2>/dev/null
	snapshot_now "$OUT/snapshot-artifact-$n.txt" "artifacts #$n via $1 at $ts"
	log "=== MARKER #$n ($1) at $ts"
	check_dmesg
}

# ------------------------------------------------------------- 4. the game
set_phase() { echo "$1" > "$OUT/.phase"; }
GAME_PID=""

launch_game() {
	log "launch: ${CMD[*]}"
	if [ "$DO_MANGOHUD" = 1 ]; then
		env MANGOHUD=1 MANGOHUD_CONFIG="$MANGO_CFG" mangohud "${CMD[@]}" >>"$OUT/game.log" 2>&1 &
	else
		"${CMD[@]}" >>"$OUT/game.log" 2>&1 &
	fi
	GAME_PID=$!
	# MangoHud execs the real binary in the same process, so GAME_PID is the game.
	sleep 1
	[ -d "/proc/$GAME_PID" ] && log "game pid $GAME_PID" || die "game exited immediately (see game.log)"
}

wait_for_game() {
	local waited=0
	log "waiting for '$WAIT_PAT' (timeout ${WAIT_TIMEOUT}s): start the game..."
	while :; do
		GAME_PID="$(pgrep -f "$WAIT_PAT" 2>/dev/null | head -1)"
		[ -n "$GAME_PID" ] && break
		if [ "$WAIT_TIMEOUT" -gt 0 ] && [ "$waited" -ge "$WAIT_TIMEOUT" ]; then
			die "game '$WAIT_PAT' never appeared after ${WAIT_TIMEOUT}s"
		fi
		sleep 1; waited=$((waited + 1))
	done
	log "found game pid $GAME_PID"
	[ "$DO_MANGOHUD" = 1 ] && log "note: attaching to a running game -> MangoHud overlay/log not available"
}

if [ -n "$PID" ]; then
	GAME_PID="$PID"; log "attached to pid $GAME_PID (no MangoHud)"
elif [ "${#CMD[@]}" -gt 0 ]; then
	launch_game
else
	wait_for_game
fi

# perf record attached to the game pid (now that we know it)
PERFSTAT_PID=""
if [ "$DO_PERF" = 1 ] && [ "$PERF_SYSTEM_WIDE" = 0 ] && [ -n "$GAME_PID" ]; then
	runc perf record -F 99 -g -p "$GAME_PID" -o "$OUT/perf.data" >>"$OUT/perf-record.log" 2>&1 &
	PERFPID=$!
	log "perf: record -p $GAME_PID -> perf.data (pid $PERFPID)"
fi
if [ "$DO_PERF" = 1 ]; then
	if [ "$PERF_SYSTEM_WIDE" = 1 ]; then
		runc perf stat -a -o "$OUT/perf-stat.txt" -- sleep "$RUN_DUR" >>"$OUT/perf-stat.log" 2>&1 &
	else
		runc perf stat -p "$GAME_PID" -o "$OUT/perf-stat.txt" -- sleep "$RUN_DUR" >>"$OUT/perf-stat.log" 2>&1 &
	fi
	PERFSTAT_PID=$!
	log "perf: stat -> perf-stat.txt (pid $PERFSTAT_PID)"
fi

# ------------------------------------------------------------- cleanup
CLEANED=0
cleanup() {
	[ "$CLEANED" = 1 ] && return 0
	CLEANED=1
	trap - EXIT INT TERM
	[ -n "${HOTKEY_PID:-}" ] && kill "$HOTKEY_PID" 2>/dev/null
	# graceful stops first (these need SIGINT to flush/decode, not SIGTERM)
	graceful_stop() {  # graceful_stop <pid> <secs>
		local pid="$1" secs="${2:-10}"
		[ -n "$pid" ] || return 0
		kill -INT "$pid" 2>/dev/null
		local i
		for i in $(seq 1 "$secs"); do kill -0 "$pid" 2>/dev/null || return 0; sleep 1; done
		kill -KILL "$pid" 2>/dev/null
		wait "$pid" 2>/dev/null || true
	}
	graceful_stop "${BPFPID:-}" 15
	graceful_stop "${PERFSTAT_PID:-}" 10
	for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
	if [ "$DO_TRACE" = 1 ] && [ -n "$TRACEFS" ]; then
		echo 0 > "$TRACE_EV" 2>/dev/null || true
		echo 0 > "$TRACEFS/tracing_on" 2>/dev/null || true
		sleep 0.5
		if [ -n "$SUDO" ]; then
			$SUDO trace-cmd report "$TRACEFS" > "$OUT/trace.txt" 2>/dev/null || true
		else
			trace-cmd report "$TRACEFS" > "$OUT/trace.txt" 2>/dev/null || true
		fi
		[ -n "$T_SAVED_ENABLE" ] && echo "$T_SAVED_ENABLE" > "$TRACE_EV" 2>/dev/null || true
		[ -n "$T_SAVED_ON" ] && echo "$T_SAVED_ON" > "$TRACEFS/tracing_on" 2>/dev/null || true
		[ -n "$T_SAVED_KB" ] && echo "$T_SAVED_KB" > "$TRACEFS/buffer_size_kb" 2>/dev/null || true
	fi
	graceful_stop "${PERFPID:-}" 10
	[ -s "$OUT/perf.data" ] && { perf report -i "$OUT/perf.data" --stdio > "$OUT/perf-report.txt" 2>/dev/null || true; }
	if [ -n "$SYSPID" ]; then
		kill -INT "$SYSPID" 2>/dev/null
		for _ in $(seq 1 120); do kill -0 "$SYSPID" 2>/dev/null || break; sleep 1; done
		if kill -0 "$SYSPID" 2>/dev/null; then
			kill -INT "$SYSPID" 2>/dev/null          # "press twice more to force exit"
			for _ in $(seq 1 15); do kill -0 "$SYSPID" 2>/dev/null || break; sleep 1; done
			kill -KILL "$SYSPID" 2>/dev/null
		fi
		wait "$SYSPID" 2>/dev/null || true
	fi
	for p in "${PIDS[@]}"; do kill "$p" 2>/dev/null; done
	return 0
}
trap cleanup EXIT
trap 'exit 130' INT TERM

# ------------------------------------------------------------- 5. main loop
set_phase "playing"
hotkey_start
mark_dmesg
START=$(date +%s)
log "=== profiling: play now. Enter marks a sighting; Ctrl-C stops."
while :; do
	[ -d "/proc/$GAME_PID" ] || { log "game exited"; break; }
	if [ "$DUR" -gt 0 ] && [ $(( $(date +%s) - START )) -ge "$DUR" ]; then log "duration ${DUR}s reached"; break; fi
	if [ -s "$TRIGGER" ]; then : > "$TRIGGER"; mark_artifact key; continue; fi
	if [ -t 0 ]; then read -r -t 1 _l && { mark_artifact enter; continue; }; fi
	check_dmesg
	sleep "$INTERVAL"
done
set_phase "teardown"

# --------------------------------------------------------------- 6. teardown
log "=== teardown"
cleanup
[ "$DO_TRACE" = 1 ] && [ -n "$TRACEFS" ] && log "trace-cmd: dumped -> trace.txt"
[ -n "$SYSPID" ] && log "sysprof: stopped -> sysprof.syscap"
snapshot_now "$OUT/snapshot-end.txt" "end"
check_dmesg

# --------------------------------------------------------------- 7. summary
log "=== SUMMARY"
{
	echo "# game_profile run $(date -Is)"
	echo "out_dir: $OUT"
	echo "game_pid: ${GAME_PID:-none}  duration: ${DUR}s  markers: $MARK_N"
	echo "tools: sysprof=$DO_SYSPROF mangohud=$DO_MANGOHUD perf=$DO_PERF trace=$DO_TRACE bpftrace=$DO_BPFTRACE sensors=$DO_SENSORS"
	echo
	echo "## files"
	ls -lh "$OUT" | tail -n +2
	echo
	[ -s "$ALERTS" ] && { echo "## dmesg alerts ($(wc -l < "$ALERTS") lines)"; head -20 "$ALERTS"; } || echo "## no dmesg alerts"
	echo
	[ -s "$OUT/perf-stat.txt" ] && { echo "## perf stat"; cat "$OUT/perf-stat.txt"; }
	echo
	[ -s "$OUT/bpftrace.txt" ] && { echo "## bpftrace"; cat "$OUT/bpftrace.txt"; }
} > "$OUT/SUMMARY.txt" 2>&1
tail -n 40 "$OUT/SUMMARY.txt" | sed 's/^/  /'
log "logs: $OUT"
