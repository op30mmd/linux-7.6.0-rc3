#!/usr/bin/env bash
#
# vram_artifact_watch.sh: reproduce the GTA IV + Firefox + Telegram VRAM
# artifact state and capture the evidence for it, then optionally re-test
# the same load at stock clocks - all in one run, no reboot anywhere.
#
# Run ON THE TARGET BOX (needs to write pp_sclk_od/pp_mclk_od for the
# stock phase, everything else is read-only):
#   sudo ./vram_artifact_watch.sh [--wait-timeout SECS] [--interval SECS]
#                                 [--no-stock-retest] [--user NAME]
#                                 [--no-trace] [--trace-kb KB] [--trace-lines N]
#                                 [--hotkey KEY | --no-hotkey]
#
# Flow:
#   1. baseline snapshot (OD, clocks, VRAM/VIS/GTT, temps) + dmesg capture
#   2. waits for GTAIV.exe to spawn (start the game yourself); notes whether
#      firefox/telegram are up too (the trio is the trigger, but only the
#      game gates the start)
#   3. monitors VRAM/VIS/GTT + temps + clocks at --interval while you play;
#      every new dmesg line matching amdgpu/TTM/fault/ring/reset is logged
#      as an ALERT with a timestamp
#   4. each time artifacts appear, press the hotkey IN THE GAME (default
#      Scroll Lock, see --hotkey) -> timestamped marker + trace dump + full
#      snapshot + dmesg slice, numbered (-1, -2, ...), as many times as you
#      like; a short sound or desktop notification confirms each one (best
#      effort). Enter in the terminal ends the phase (and marks one itself if
#      you never used the hotkey). Then it offers the stock retest:
#      OD 0/0 (saved values restored at exit no matter what) and monitoring
#      continues under the identical load, with the same hotkey marking
#
#      The hotkey is read straight from the keyboard's /dev/input/event*
#      node, so it works in a fullscreen Wine game or on Wayland no matter
#      what has focus. It reacts to that one key only (presses, not repeats),
#      keeps nothing else, and does not grab the device, so the key still
#      reaches the game. --hotkey takes a name (scrolllock, pause, numlock,
#      f9-f12, insert, home, end, pageup, pagedown, kpenter, kpplus,
#      kpminus) or a numeric input code; --no-hotkey keeps Enter only.
#   5. Ctrl-C ends it: OD restored, sampler/dmesg stopped, SUMMARY printed
#
# BO move tracing: the amdgpu_bo_move trace event (every time the kernel
# moves a buffer between VRAM, GTT and system memory, or places/frees
# one) is enabled for the whole run into a per-CPU ring (--trace-kb,
# default 32768 KB per CPU), and a wall-clock marker is written into the
# same trace every sample. At each mark (hotkey or Enter) an ARTIFACT
# marker goes in FIRST, then the last --trace-lines (default 50000) lines
# of the ring are saved as trace-artifact-<oc|stock>-<n>.txt with a summary
# (moves per direction, the moves in the 10 s before the marker, the
# largest moves with their task and timestamp, the markers with their
# trace timestamps) as trace-artifact-*-summary.txt. Placements: none = new or freed buffer,
# SYSTEM, GTT, VRAM. The ring only keeps the most recent events, so the
# dump holds the window leading up to the marker. tracefs settings (event
# enable, tracing_on, buffer size) are restored at exit.
#
# Every snapshot also carries per-app VRAM/GTT attribution (summed
# drm-memory lines from each matching process's fdinfo: GTAIV.exe, firefox,
# telegram, compositor) plus a best-effort screenshot at baseline and at
# each artifact mark (manual PrintScreen still recommended - a Wayland
# portal may refuse the scripted one).
#
# Output: ./vram-watch-<timestamp>/ with run.log, samples.csv, dmesg.log,
# alerts.log, snapshot-before.txt, snapshot-artifact-*.txt, sysfs-end.txt,
# trace-artifact-*.txt + -summary.txt, trace-end.txt, shot-*.png (when the
# screenshot tool cooperates).
#
# Test hooks (off-box self test, no root needed with either set):
#   VRAMWATCH_FAKE_DEV=<dir>  mock sysfs tree (card0/device/..., hwmon0,
#                             amdgpu_pm_info, dynamic_debug_control unused)
#   VRAMWATCH_NO_DMESG=1      skip dmesg -w capture
#   VRAMWATCH_FAKE_TRACEFS=<dir>  mock tracefs (trace, trace_marker,
#                             tracing_on, buffer_size_kb,
#                             events/amdgpu/amdgpu_bo_move/enable)
#
set -u

WAIT_TIMEOUT=300
INTERVAL=2
STOCK_RETEST=1
LOAD_USER=""
TRACE=1
TRACE_KB=32768
TRACE_DUMP_LINES=50000
HOTKEY=scrolllock

usage() { sed -n '2,/^set -u$/p' "$0" | head -n -1; exit "${1:-0}"; }

while [ $# -gt 0 ]; do
	case "$1" in
		--wait-timeout) WAIT_TIMEOUT="$2"; shift 2 ;;
		--wait-timeout*) WAIT_TIMEOUT="${1#--wait-timeout}"; shift ;;
		--interval) INTERVAL="$2"; shift 2 ;;
		--no-stock-retest) STOCK_RETEST=0; shift ;;
		--user) LOAD_USER="$2"; shift 2 ;;
		--hotkey) HOTKEY="$2"; shift 2 ;;
		--no-hotkey) HOTKEY=none; shift ;;
		--no-trace) TRACE=0; shift ;;
		--trace-kb) TRACE_KB="$2"; shift 2 ;;
		--trace-lines) TRACE_DUMP_LINES="$2"; shift 2 ;;
		-h|--help) usage 0 ;;
		*) echo "unknown option: $1 (see --help)" >&2; exit 1 ;;
	esac
done

FAKE="${VRAMWATCH_FAKE_DEV:-}"
if [ -z "$FAKE" ] && [ "$(id -u)" -ne 0 ]; then
	echo "run as root (sudo $0 ...)" >&2; exit 1
fi

LOGDIR="$(pwd)/vram-watch-$(date +%Y%m%d-%H%M%S)"
mkdir -p "$LOGDIR"
RUNLOG="$LOGDIR/run.log"
SAMPLES="$LOGDIR/samples.csv"
DMESG="$LOGDIR/dmesg.log"
ALERTS="$LOGDIR/alerts.log"
: > "$ALERTS"

log() { local l; l="$(date +%H:%M:%S) $*"; printf '%s\n' "$l" >> "$RUNLOG"; printf '%s\n' "$l" 2>/dev/null || true; }
kmsg() { echo "vram_watch: $*" > /dev/kmsg 2>/dev/null || true; }
die() { log "FATAL: $*"; exit 1; }
rd() { timeout 5 cat "$1" 2>/dev/null || echo "-"; }

# ------------------------------------------------------------ device setup

if [ -n "$FAKE" ]; then
	CARD="$FAKE/card0"
	DEV="$CARD/device"
	HWMON="$DEV/hwmon/hwmon0"
	PMINFO="$FAKE/amdgpu_pm_info"
else
	CARD=""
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
fi
[ -n "$HWMON" ] || die "no hwmon under $DEV"

pminfo_field() {
	[ -r "$PMINFO" ] || { echo "-"; return; }
	timeout 5 awk -v k="$1" 'index($0, k) {print $1; exit}' "$PMINFO" 2>/dev/null || echo "-"
}
cur_level() {
	timeout 5 awk '/\*/ {sub(":", "", $1); print $1; f=1; exit} END {if (!f) print -1}' "$DEV/pp_dpm_sclk" 2>/dev/null || echo -1
}

# per-app VRAM/GTT attribution from fdinfo (needs root or same uid; the
# script runs as root on target). All matching pids are aggregated per
# pattern: earlier head -5 sampling demonstrably missed the pid actually
# holding the DRM fds (Wine spawns several lookalikes), so no truncation.
app_mem_table() {
	local pat pid f pair v g
	for pat in 'GTAIV\.exe' 'firefox' 'telegram' '(gnome-shell|Xwayland|mutter)'; do
		for pid in $(pgrep -f "$pat" 2>/dev/null); do
			v=0; g=0
			for f in /proc/$pid/fdinfo/*; do
				[ -r "$f" ] || continue
				pair=$(awk '$1=="drm-memory-vram:"{v+=$2} $1=="drm-memory-gtt:"{g+=$2} END{print v+0, g+0}' "$f" 2>/dev/null) || continue
				v=$((v + ${pair%% *}))
				g=$((g + ${pair##* }))
			done
			[ "$v" -gt 0 ] || [ "$g" -gt 0 ] || continue
			printf '%-24s %-7s vram=%-12s gtt=%s\n' "$pat" "$pid" "${v}KiB" "${g}KiB"
		done
	done
}

# desktop user for best-effort screenshots (cached).
SESSION_USER=""
session_user() {
	[ -n "$SESSION_USER" ] && return 0
	local u="${SUDO_USER:-}"
	[ -n "$u" ] || u="$(loginctl list-sessions --no-legend 2>/dev/null | awk '$3 != "root" && $3 != "gdm" {print $3; exit}')"
	[ -n "$u" ] || u="$(logname 2>/dev/null)"
	[ -n "$u" ] && id "$u" >/dev/null 2>&1 || return 1
	SESSION_USER="$u"
}

# session_env_run CMD...: run as the desktop user with display env lifted
# from one of their compositor processes. Best effort, never fatal.
session_env_run() {
	local pid v var envs
	session_user || return 1
	for pid in $(pgrep -u "$SESSION_USER" -x '(gnome-shell|mutter|Xwayland|Xorg|kwin_wayland)' 2>/dev/null) \
		   $(pgrep -u "$SESSION_USER" 2>/dev/null); do
		[ -r "/proc/$pid/environ" ] || continue
		tr '\0' '\n' < "/proc/$pid/environ" 2>/dev/null | grep -qE '^(DISPLAY|WAYLAND_DISPLAY)=' || continue
		envs=()
		for var in DISPLAY WAYLAND_DISPLAY XAUTHORITY XDG_RUNTIME_DIR; do
			v="$(tr '\0' '\n' < "/proc/$pid/environ" 2>/dev/null | sed -n "s/^$var=//p" | head -1)"
			[ -n "$v" ] && envs+=("$var=$v")
		done
		if command -v runuser >/dev/null; then
			runuser -u "$SESSION_USER" -- env "${envs[@]}" "$@" && return 0 || return 1
		else
			sudo -u "$SESSION_USER" env "${envs[@]}" "$@" && return 0 || return 1
		fi
	done
	return 1
}

take_shot() {  # take_shot <basename>: best-effort screenshot, never fails
	session_env_run gnome-screenshot -f "$LOGDIR/$1.png" 2>>"$RUNLOG" \
		&& { log "  shot: saved $1.png"; return 0; }
	session_env_run grim "$LOGDIR/$1.png" 2>>"$RUNLOG" \
		&& { log "  shot: saved $1.png (grim)"; return 0; }
	log "  shot: no screenshot tool worked (hit PrintScreen manually)"
	return 0
}

snapshot() {  # snapshot <file> [title]
	{
		echo "## $(date)  ${2:-snapshot}"
		echo "## kernel $(uname -r)  module $(modinfo -F srcversion amdgpu 2>/dev/null)"
		for f in pp_sclk_od pp_mclk_od pp_dpm_sclk pp_dpm_mclk power_dpm_force_performance_level pp_cur_state; do
			[ -e "$DEV/$f" ] && { echo "--- $f"; timeout 5 cat "$DEV/$f" 2>&1; }
		done
		for f in mem_info_vram_total mem_info_vram_used mem_info_vis_vram_total mem_info_vis_vram_used mem_info_gtt_total mem_info_gtt_used; do
			[ -e "$DEV/$f" ] && printf '%s: %s\n' "$f" "$(timeout 5 cat "$DEV/$f" 2>&1)"
		done
		echo "--- per-app VRAM/GTT (fdinfo drm-memory, KiB)"
		app_mem_table 2>/dev/null || echo "(unavailable)"
		for cf in /sys/kernel/debug/dri/*/clients; do
			[ -r "$cf" ] || continue
			echo "--- $cf"; timeout 5 head -20 "$cf" 2>&1
		done
		echo "--- hwmon ($HWMON)"
		for f in "$HWMON"/{temp1_input,pwm1,pwm1_enable,power1_cap,freq1_input,freq2_input}; do
			[ -e "$f" ] && printf '%s: %s\n' "${f##*/}" "$(timeout 5 cat "$f" 2>&1)"
		done
		[ -r "$PMINFO" ] && { echo "--- amdgpu_pm_info"; timeout 5 sed -n '1,12p' "$PMINFO"; }
	} > "$1" 2>/dev/null
}

# ------------------------------------------------------------ BO move tracing

TRACEFS=""
TRACE_EV=""
T_SAVED_ENABLE=""; T_SAVED_ON=""; T_SAVED_KB=""

find_tracefs() {
	local d
	for d in "${VRAMWATCH_FAKE_TRACEFS:-}" /sys/kernel/tracing /sys/kernel/debug/tracing; do
		[ -n "$d" ] && [ -w "$d/trace_marker" ] && { TRACEFS="$d"; return 0; }
	done
	return 1
}

# Writes a line into the trace stream (same clock as the events). No-op
# unless tracing was started.
trace_mark() {
	[ "$TRACE" = 1 ] && [ -n "$TRACEFS" ] || return 0
	printf '%s\n' "$*" >> "$TRACEFS/trace_marker" 2>/dev/null || true
}

trace_start() {
	[ "$TRACE" = 1 ] || return 0
	if ! find_tracefs; then
		log "tracing: no writable tracefs (mount -t tracefs nodev /sys/kernel/tracing); bo_move trace disabled"
		TRACE=0; return 0
	fi
	TRACE_EV="$TRACEFS/events/amdgpu/amdgpu_bo_move/enable"
	if [ ! -e "$TRACE_EV" ]; then
		log "tracing: no amdgpu_bo_move event under $TRACEFS (kernel without it?); disabled"
		TRACE=0; TRACEFS=""; return 0
	fi
	T_SAVED_ENABLE="$(cat "$TRACE_EV" 2>/dev/null)"
	T_SAVED_ON="$(cat "$TRACEFS/tracing_on" 2>/dev/null)"
	# "7 (expanded: 1408)" before the first use: restore the expanded size,
	# 7 KB per CPU would leave the ring unusable for everything else
	T_SAVED_KB="$(awk '{ if ($0 ~ /expanded:/) { n = $NF; gsub(/[^0-9]/, "", n); print n } else print $1; exit }' "$TRACEFS/buffer_size_kb" 2>/dev/null)"
	echo "$TRACE_KB" > "$TRACEFS/buffer_size_kb" 2>/dev/null \
		|| log "tracing: could not set buffer_size_kb=$TRACE_KB (keeping the current size)"
	: > "$TRACEFS/trace" 2>/dev/null
	echo 1 > "$TRACE_EV" 2>/dev/null || { log "tracing: could not enable amdgpu_bo_move; disabled"; TRACE=0; TRACEFS=""; return 0; }
	echo 1 > "$TRACEFS/tracing_on" 2>/dev/null
	trace_mark "vram_watch START $(date +%H:%M:%S)"
	log "tracing: amdgpu_bo_move enabled via $TRACEFS (${TRACE_KB} KB per CPU), dumped at each artifact mark"
}

# Moves per direction, the largest moves, and the markers of a trace dump.
# from/to are TTM memory types: none = new or freed buffer, SYSTEM, GTT, VRAM.
trace_summary() {  # trace_summary <dump file>
	awk '
	function pl(p) { return p == -1 ? "none" : p == 0 ? "SYSTEM" : p == 1 ? "GTT" : p == 2 ? "VRAM" : "pl" p }
	# trace timestamp (seconds) of the current line, "" if none
	function stamp(   s) {
		if (!match($0, /[0-9]+\.[0-9]+: (amdgpu_bo_move|tracing_mark_write):/)) return ""
		s = substr($0, RSTART, RLENGTH); sub(/:.*$/, "", s); return s
	}
	# "comm-pid" of the current line (comm may contain spaces)
	function task(   t) {
		if (!match($0, / \[[0-9]+\] /)) return $1
		t = substr($0, 1, RSTART - 1); sub(/^ +/, "", t); sub(/ +$/, "", t); return t
	}
	/tracing_mark_write:/ {
		m = $0; sub(/^.*tracing_mark_write: /, "", m)
		mk[++nmk] = stamp() "  " m; mkts[nmk] = stamp() + 0; mktext[nmk] = m
		next
	}
	/amdgpu_bo_move:/ {
		if (!match($0, /from=-?[0-9]+, to=-?[0-9]+, size=[0-9]+/)) next
		split(substr($0, RSTART, RLENGTH), a, /[=,] ?/)
		key = pl(a[2]) " -> " pl(a[4]); sz = a[6] + 0
		cnt[key]++; bytes[key] += sz; total++
		ev_ts[++nb] = stamp() + 0; ev_sz[nb] = sz; ev_key[nb] = key
		big[nb] = sz "\t" stamp() "\t" task() "\t" key
	}
	END {
		printf "amdgpu_bo_move events in this dump: %d\n\n", total
		print "moves by direction (count, total size):"
		for (k in cnt) printf "  %-18s %7d moves  %10.1f MB\n", k, cnt[k], bytes[k] / 1048576

		for (j = 1; j <= nmk; j++) {
			if (mktext[j] !~ /ARTIFACT/) continue
			delete wc; delete wb; nw = 0
			for (i = 1; i <= nb; i++)
				if (ev_ts[i] >= mkts[j] - 10 && ev_ts[i] <= mkts[j]) {
					wc[ev_key[i]]++; wb[ev_key[i]] += ev_sz[i]; nw++
				}
			printf "\nin the 10 s before \"%s\" (trace time %.6f): %d moves\n", mktext[j], mkts[j], nw
			for (k in wc) printf "  %-18s %7d moves  %10.1f MB\n", k, wc[k], wb[k] / 1048576
		}

		print "\nlargest moves (bytes, trace timestamp, task, direction):"
		for (i = 1; i <= nb; i++) print big[i] | "sort -rn | head -12"
		close("sort -rn | head -12")
		print "\nmarkers in this dump (trace timestamp, text; ticks tie trace time to wall clock):"
		for (i = 1; i <= nmk; i++) print "  " mk[i]
	}' "$1"
}

# Saves the tail of the ring (non-consuming read; recording pauses while
# the file is open) and its summary as <name>.txt / <name>-summary.txt.
trace_dump() {  # trace_dump <name>
	[ "$TRACE" = 1 ] && [ -n "$TRACEFS" ] || return 0
	local out="$LOGDIR/$1.txt"
	tail -n "$TRACE_DUMP_LINES" "$TRACEFS/trace" > "$out" 2>/dev/null
	trace_summary "$out" > "$LOGDIR/$1-summary.txt" 2>/dev/null
	log "  trace: $(wc -l < "$out") lines -> $1.txt (summary: $1-summary.txt)"
}

trace_stop() {
	[ "$TRACE" = 1 ] && [ -n "$TRACEFS" ] || return 0
	trace_mark "vram_watch END $(date +%H:%M:%S)"
	trace_dump trace-end
	[ -n "$T_SAVED_ENABLE" ] && echo "$T_SAVED_ENABLE" > "$TRACE_EV" 2>/dev/null
	[ -n "$T_SAVED_ON" ] && echo "$T_SAVED_ON" > "$TRACEFS/tracing_on" 2>/dev/null
	[ -n "$T_SAVED_KB" ] && echo "$T_SAVED_KB" > "$TRACEFS/buffer_size_kb" 2>/dev/null
	log "tracing: amdgpu_bo_move restored to enable=$T_SAVED_ENABLE tracing_on=$T_SAVED_ON buffer=${T_SAVED_KB}KB"
}

# ------------------------------------------------------------ background jobs

DMESG_PID=""
SAMPLER_PID=""
CUR_PHASE="setup"
MAINPID=$$

start_dmesg() {
	[ -n "${VRAMWATCH_NO_DMESG:-}" ] && { log "dmesg capture disabled (VRAMWATCH_NO_DMESG)"; DMESG_MARK=0; return; }
	: > "$DMESG"
	dmesg -w --time-format reltime > "$DMESG" 2>/dev/null &
	DMESG_PID=$!
	sleep 0.5
}
DMESG_MARK=0
mark_dmesg() { [ -f "$DMESG" ] && DMESG_MARK=$(wc -l < "$DMESG") || DMESG_MARK=0; }

start_sampler() {
	echo "time,phase,od_sclk,od_mclk,cur_level,pmi_sclk,pmi_mclk,vram_used,vis_used,gtt_used,temp" > "$SAMPLES"
	(
		while kill -0 "$MAINPID" 2>/dev/null; do
			# wall-clock marker in the trace: ties trace timestamps to samples.csv
			trace_mark "vram_watch tick $(date +%H:%M:%S) phase=$(cat "$LOGDIR/.phase" 2>/dev/null)"
			printf '%s,%s,%s,%s,%s,%s,%s,%s,%s,%s,%s\n' \
				"$(date +%H:%M:%S)" "$(cat "$LOGDIR/.phase" 2>/dev/null)" \
				"$(rd "$DEV/pp_sclk_od")" "$(rd "$DEV/pp_mclk_od")" "$(cur_level)" \
				"$(pminfo_field '(SCLK)')" "$(pminfo_field '(MCLK)')" \
				"$(rd "$DEV/mem_info_vram_used")" "$(rd "$DEV/mem_info_vis_vram_used")" "$(rd "$DEV/mem_info_gtt_used")" \
				"$(rd "$HWMON/temp1_input")" >> "$SAMPLES"
			sleep "$INTERVAL"
		done
	) &
	SAMPLER_PID=$!
}
set_phase() { echo "$1" > "$LOGDIR/.phase"; }

# dmesg lines since the last check that smell like GPU/memory trouble.
# (USB/ACPI/apparmor noise on this box is deliberately NOT matched.)
BAD_RE='amdgpu.*(fault|-TTM|ttm|evict|fail|Failed|ERROR|error|timeout|reset|wedged|corrupt|stalled|Gamma|Retry)|TTM.*(fail|error|evict)|ring [a-z0-9_]* timeout|GPU reset|WARNING:|Call Trace|BUG:|Oops'
check_dmesg() {  # check_dmesg <phase>: log new BAD_RE hits to alerts.log
	local name="$1" new bad
	[ -f "$DMESG" ] || return 0
	new="$(tail -n +"$((DMESG_MARK + 1))" "$DMESG")"
	[ -n "$new" ] || return 0
	DMESG_MARK=$(wc -l < "$DMESG")
	bad="$(printf '%s\n' "$new" | grep -E "$BAD_RE" || true)"
	[ -n "$bad" ] || return 0
	printf '[%s] %s\n' "$(date +%H:%M:%S)" "$bad" >> "$ALERTS"
	log "  ALERT during '$name':"
	printf '%s\n' "$bad" | head -10 | sed 's/^/     /' >> "$RUNLOG"
	printf '%s\n' "$bad" | head -10 | sed 's/^/     /' 2>/dev/null || true
}

# ------------------------------------------------------------ teardown

SAVED_SCLK_OD=""; SAVED_MCLK_OD=""

cleanup() {
	trap - EXIT INT TERM
	set_phase "teardown"
	log "=== teardown"
	if [ -n "$SAVED_SCLK_OD" ] && [ "$SAVED_SCLK_OD" != "-" ] && [ -e "$DEV/pp_sclk_od" ]; then
		echo "$SAVED_SCLK_OD" > "$DEV/pp_sclk_od" 2>/dev/null
		echo "$SAVED_MCLK_OD" > "$DEV/pp_mclk_od" 2>/dev/null
		log "clocks: OverDrive restored (pp_sclk_od=$SAVED_SCLK_OD pp_mclk_od=$SAVED_MCLK_OD)"
	fi
	[ -n "$SAMPLER_PID" ] && kill "$SAMPLER_PID" 2>/dev/null
	[ -n "$HOTKEY_PID" ] && kill "$HOTKEY_PID" 2>/dev/null
	trace_stop
	snapshot "$LOGDIR/sysfs-end.txt" "teardown"
	[ -n "$DMESG_PID" ] && kill "$DMESG_PID" 2>/dev/null
	kmsg "END"
	sleep 1
	[ -n "$DMESG_PID" ] && kill "$DMESG_PID" 2>/dev/null
	log ""
	if [ -s "$ALERTS" ]; then
		log "=== ALERTS ($(wc -l < "$ALERTS") lines, see alerts.log):"
		head -20 "$ALERTS" | sed 's/^/  /' >> "$RUNLOG"
	else
		log "=== no dmesg alerts"
	fi
	log "logs: $LOGDIR"
}
trap cleanup EXIT
trap 'log "interrupted"; exit 130' INT TERM
trap '' HUP PIPE

# ------------------------------------------------------------ in-game hotkey

HOTKEY_PID=""
TRIGGER="$LOGDIR/.hotkey-trigger"

# Linux input key codes (linux/input-event-codes.h) for --hotkey NAME.
hotkey_code() {
	case "${1,,}" in
		scrolllock) echo 70 ;;  pause) echo 119 ;;  numlock) echo 69 ;;
		f9) echo 67 ;;  f10) echo 68 ;;  f11) echo 87 ;;  f12) echo 88 ;;
		insert) echo 110 ;;  home) echo 102 ;;  end) echo 107 ;;
		pageup) echo 104 ;;  pagedown) echo 109 ;;
		kpenter) echo 96 ;;  kpplus) echo 78 ;;  kpminus) echo 74 ;;
		''|*[!0-9]*) return 1 ;;
		*) echo "$1" ;;
	esac
}

# Background listener: reads raw key events straight from the keyboard's
# /dev/input/event* node, so it works whatever window has focus (a fullscreen
# Wine game, Wayland) without the key having to reach a terminal. It only
# reacts to the one configured key code (press, not repeat or release), never
# stores other keys, and does not grab the device, so the key still reaches
# the game. A press appends a line to the trigger file, debounced to 3 s.
write_hotkey_listener() {
	cat > "$LOGDIR/.hotkey.py" <<'PYEOF'
import os, re, select, struct, sys, time

code, trigger = int(sys.argv[1]), sys.argv[2]
EVENT = struct.Struct("llHHi")      # struct input_event, 24 bytes on x86_64
EV_KEY = 1

def keyboards():
    override = os.environ.get("VRAMWATCH_HOTKEY_DEVICES")
    if override:
        return override.split()
    devs = []
    for blk in open("/proc/bus/input/devices").read().split("\n\n"):
        h = re.search(r"^H: Handlers=(.*)$", blk, re.M)
        e = re.search(r"^B: EV=([0-9a-f]+)$", blk, re.M)
        if not h or not e or "kbd" not in h.group(1).split():
            continue
        if not int(e.group(1), 16) & (1 << 20):     # EV_REP: real keyboards
            continue
        devs += ["/dev/input/" + w for w in h.group(1).split() if w.startswith("event")]
    return devs

fds, last, rescan, started = {}, 0.0, 0.0, False
while True:
    if not fds and time.monotonic() >= rescan:
        rescan = time.monotonic() + 10
        for d in keyboards():
            try:
                fds[os.open(d, os.O_RDONLY | os.O_NONBLOCK)] = d
            except OSError:
                pass
        if not fds:
            print("hotkey: no keyboard device readable", file=sys.stderr, flush=True)
            if not started:         # nothing to listen on at startup: fail loudly
                sys.exit(3)
    if fds:
        started = True
    if not fds:
        time.sleep(1)
        continue
    ready, _, _ = select.select(list(fds), [], [], 2)
    for fd in ready:
        try:
            data = os.read(fd, EVENT.size * 64)
        except OSError:
            data = b""
        if not data:                # device went away
            os.close(fd); del fds[fd]
            continue
        for off in range(0, len(data) - EVENT.size + 1, EVENT.size):
            _, _, typ, c, val = EVENT.unpack_from(data, off)
            if typ == EV_KEY and c == code and val == 1 and time.monotonic() - last > 3:
                last = time.monotonic()
                with open(trigger, "a") as f:
                    f.write("x\n")
PYEOF
}

hotkey_start() {
	[ "$HOTKEY" != "none" ] || return 0
	local code
	code="$(hotkey_code "$HOTKEY")" || { log "hotkey: unknown key '$HOTKEY' (use a name like scrolllock/pause/f9/kpenter or a numeric input code); hotkey disabled"; HOTKEY=none; return 0; }
	command -v python3 >/dev/null || { log "hotkey: python3 not found; in-game hotkey disabled (Enter still works)"; HOTKEY=none; return 0; }
	: > "$TRIGGER"
	write_hotkey_listener
	python3 "$LOGDIR/.hotkey.py" "$code" "$TRIGGER" 2>> "$RUNLOG" &
	HOTKEY_PID=$!
	sleep 0.5
	if kill -0 "$HOTKEY_PID" 2>/dev/null; then
		log "hotkey: press $HOTKEY (input code $code) inside the game to mark artifacts; Enter here still works"
	else
		log "hotkey: listener exited immediately (see run.log); in-game hotkey disabled"
		HOTKEY_PID=""; HOTKEY=none
	fi
}

# Best-effort in-game feedback that a hotkey press registered: a short sound
# as the desktop user, then a desktop notification. Never fatal.
ack_beep() {
	local snd
	for snd in /usr/share/sounds/freedesktop/stereo/message.oga \
		   /usr/share/sounds/freedesktop/stereo/bell.oga \
		   /usr/share/sounds/freedesktop/stereo/complete.oga; do
		[ -r "$snd" ] || continue
		session_env_run paplay "$snd" >/dev/null 2>&1 && return 0
	done
	session_env_run notify-send -t 2000 "vram_artifact_watch" "artifact mark saved" >/dev/null 2>&1
	return 0
}

# wait_mark <prompt>: blocks until Enter (0), the hotkey (2) or EOF on stdin (1).
wait_mark() {
	local _l rc
	[ -t 0 ] && printf '%s' "$1" >&2
	while :; do
		if [ -s "$TRIGGER" ]; then : > "$TRIGGER"; [ -t 0 ] && printf '\n' >&2; return 2; fi
		read -r -t 1 _l; rc=$?
		[ "$rc" -eq 0 ] && return 0
		[ "$rc" -gt 128 ] && continue
		return 1
	done
}

MARK_N=0
ARTIFACT_TS=""

# mark_artifact <oc|stock> <enter|key>: evidence for one artifact sighting.
# The trace marker and dump come first (time-critical, the ring keeps
# overwriting), then the slower snapshot. The screenshot is skipped for
# hotkey marks: the game has focus and the sighting is what matters.
mark_artifact() {
	local which="$1" how="$2" n
	ARTIFACT_TS="$(date +%H:%M:%S)"
	MARK_N=$((MARK_N + 1)); n=$MARK_N
	trace_mark "vram_watch ARTIFACT $which #$n ($how) $ARTIFACT_TS"
	trace_dump "trace-artifact-$which-$n"
	[ "$which" = oc ] && set_phase "artifact-marked"
	log "=== ARTIFACTS marked ($which #$n via $how) at $ARTIFACT_TS"
	kmsg "ARTIFACTS-${which^^} #$n at $ARTIFACT_TS"
	snapshot "$LOGDIR/snapshot-artifact-$which-$n.txt" "artifacts at $which #$n ($ARTIFACT_TS)"
	[ "$how" = enter ] && take_shot "shot-artifact-$which-$n"
	check_dmesg "$which-load"
	if [ -f "$DMESG" ]; then
		{ echo "## dmesg around $ARTIFACT_TS (last 20 matching lines + tail)"; grep -E "$BAD_RE" "$DMESG" | tail -20; echo "## tail:"; tail -5 "$DMESG"; } > "$LOGDIR/dmesg-artifact-$which-$n.txt"
	fi
}

# wait_artifacts <oc|stock> <prompt>: each hotkey press marks a sighting and
# keeps waiting; Enter ends the phase (marking one only if the hotkey has not
# already). Returns 1 on EOF without a mark.
wait_artifacts() {
	local which="$1" prompt="$2" rc marked=0
	while :; do
		wait_mark "$prompt"; rc=$?
		case "$rc" in
			2) ack_beep >/dev/null 2>&1 &
			   mark_artifact "$which" key; marked=$((marked + 1)) ;;
			0) [ "$marked" -gt 0 ] || mark_artifact "$which" enter
			   return 0 ;;
			*) return 1 ;;
		esac
	done
}

# ------------------------------------------------------------ wait for the trio

wait_for_game() {
	local waited=0 found=""
	log "waiting for GTAIV.exe (timeout ${WAIT_TIMEOUT}s): start GTA IV + Firefox + Telegram..."
	kmsg "WAIT GTAIV.exe"
	while :; do
		found="$(pgrep -f 'GTAIV\.exe' 2>/dev/null | head -3)"
		if [ -n "$found" ]; then
			log "found GTAIV.exe: $(echo "$found" | tr '\n' ' ')"
			kmsg "FOUND GTAIV.exe"
			break
		fi
		if [ "$WAIT_TIMEOUT" -gt 0 ] && [ "$waited" -ge "$WAIT_TIMEOUT" ]; then
			die "GTAIV.exe never spawned after ${WAIT_TIMEOUT}s"
		fi
		sleep 1; waited=$((waited + 1))
		[ $((waited % 15)) -eq 0 ] && log "  still waiting (${waited}s)..."
	done
	for app in 'firefox' 'telegram'; do
		found="$(pgrep -fi "$app" 2>/dev/null | head -3)"
		if [ -n "$found" ]; then
			log "  $app up: $(echo "$found" | tr '\n' ' ')"
		else
			log "  WARNING: no '$app' process seen (the trigger is the trio)"
		fi
	done
}

# ------------------------------------------------------------ run

log "VRAM artifact watch on $CARD, logs in $LOGDIR"
log "kernel $(uname -r), amdgpu srcversion $(modinfo -F srcversion amdgpu 2>/dev/null)"
start_dmesg
kmsg "START $(date)"
snapshot "$LOGDIR/snapshot-before.txt" "baseline"
trace_start
hotkey_start
start_sampler
take_shot shot-baseline

if [ -e "$DEV/pp_sclk_od" ]; then
	SAVED_SCLK_OD="$(rd "$DEV/pp_sclk_od")"; SAVED_MCLK_OD="$(rd "$DEV/pp_mclk_od")"
	log "OverDrive now pp_sclk_od=$SAVED_SCLK_OD pp_mclk_od=$SAVED_MCLK_OD (restored at exit)"
else
	log "no pp_sclk_od sysfs (legacy backend?): OD save/restore skipped"
fi

set_phase "wait-game"
wait_for_game

# --- phase 1: current (OC) clocks ------------------------------------------------
set_phase "oc-load"
mark_dmesg
if [ "$HOTKEY" != none ]; then
	log "=== PHASE oc-load: play the trio; press $HOTKEY in the game each time artifacts appear (Enter here ends the phase)"
else
	log "=== PHASE oc-load: play the trio; press Enter the moment artifacts appear"
fi
kmsg "PHASE oc-load"
wait_artifacts oc ">>> Press Enter when artifacts appear, or the hotkey in the game (Ctrl-C to stop): " \
	|| log "EOF on stdin, skipping artifact mark"

# --- phase 2: stock retest, same load -------------------------------------------
if [ "$STOCK_RETEST" = 1 ] && [ -e "$DEV/pp_sclk_od" ]; then
	answ=y
	read -r -p ">>> Drop to stock clocks (0/0) and keep watching the same scene? [Y/n] " answ || answ=n
	case "$answ" in
		n|N|no|NO) log "stock retest declined" ;;
		*)
			set_phase "stock-load"
			mark_dmesg
			echo 0 > "$DEV/pp_sclk_od" 2>>"$RUNLOG" || log "  pp_sclk_od <- 0 rejected"
			echo 0 > "$DEV/pp_mclk_od" 2>>"$RUNLOG" || log "  pp_mclk_od <- 0 rejected"
			sleep 2
			log "=== PHASE stock-load: clocks now pp_sclk_od=$(rd "$DEV/pp_sclk_od") pp_mclk_od=$(rd "$DEV/pp_mclk_od"), level $(cur_level)"
			kmsg "PHASE stock-load"
			wait_artifacts stock ">>> Press Enter if artifacts appear at stock, or the hotkey in the game (Ctrl-C to stop): " \
				|| log "EOF on stdin, skipping stock mark"
			check_dmesg "stock-load"
			;;
	esac
else
	[ "$STOCK_RETEST" = 1 ] || log "stock retest disabled (--no-stock-retest)"
fi

log "done (OD restored at exit)"
exit 0
