#!/bin/bash
# BACO runtime-PM idle test for the Oland (SI family) PowerPlay port, v4.
#
# If scripts/baco-boot-trace.service is enabled, the rpm tracepoints are
# already running from boot and we must NOT clear the buffer - the refill
# we need (who took the persistent runtime refs) is in there.
#
# v3: no-SSH edition, self-recovering. Run it from a TTY (Ctrl+Alt+F2):
#
#   sudo bash baco/baco_test.sh
#
# It stops the graphical session, blanks the console, polls, wakes, dumps.
# If the runtime-suspend wedges (the bug we are hunting), no shell survives -
# the console is gone too. So a watchdog (armed right before the blank)
# takes over after BACO_TEST_WD_SECS seconds:
#
#   1. snapshot the rpm trace to this script's logs dir (/tmp dies on
#      reboot, the ftrace buffer dies with it),
#   2. sysrq task dump into the journal,
#   3. emergency sync, then kernel reboot (echo b).
#
# Sysrq mask is widened to full at start (defaults here exclude task dumps).
#
# Exports:
#   BACO_TEST_DEV=...          amdgpu sysfs device (default 0000:01:00.0)
#   BACO_TEST_KEEP_CONSOLE=1   do not re-enter graphical.target at the end
#   BACO_TEST_WD_SECS=...      watchdog deadline after blank (default 300)
#
# v4 additions (for the 2026-10-23 hard-freeze run that left zero logs):
#   - every script milestone is ALSO written to /dev/kmsg, and all kernel
#     lines of interest are mirrored to a live file with fsync per line.
#     A full machine freeze (CPU lockup - no watchdog, no journal, no
#     sync) still leaves the last synced kernel lines + markers on disk.
#   - wake opens with power/runtime_status=on before the fbcon unblank.

set -u
umask 022

DEV=${BACO_TEST_DEV:-/sys/bus/pci/devices/0000:01:00.0}
FB=${BACO_TEST_FB:-/sys/class/graphics/fb0/blank}
TRACE=/sys/kernel/debug/tracing
DMESG_LINES=${BACO_TEST_DMESG_LINES:-30}
CURSOR_BLINK=/sys/class/graphics/fbcon/cursor_blink
WD_SECS=${BACO_TEST_WD_SECS:-240}

die() { echo "E: $*" >&2; exit 1; }
step() { printf '\n=== %s ===\n' "$*"; }
show_pm() {
	if [ $# -gt 0 ]; then printf '%-28s' "$1"; fi
	printf 'status: %s  usage: %s  kids: %s  susp: %sms  delay: %sms\n' \
		"$(cat "$DEV/power/runtime_status")" \
		"$(cat "$DEV/power/runtime_usage")" \
		"$(cat "$DEV/power/runtime_active_kids" 2>/dev/null || echo '?')" \
		"$(cat "$DEV/power/runtime_suspended_time" 2>/dev/null || echo '?')" \
		"$(cat "$DEV/power/autosuspend_delay_ms" 2>/dev/null || echo '?')"
}
poll() { n=${2:-6}; for _ in $(seq 1 "$n"); do show_pm "$1"; mark "pm: $(cat "$DEV/power/runtime_status") u=$(cat "$DEV/power/runtime_usage") susp=$(cat "$DEV/power/runtime_suspended_time" 2>/dev/null || echo '?')ms"; sleep 2; done; }

[ -e "$DEV/power/runtime_status" ] || die "amdgpu node $DEV not found (override with BACO_TEST_DEV=...)"
[ -e "$FB" ] || die "fb0 blank control not found"
[ "$(id -u)" -eq 0 ] || die "run me as root: sudo bash baco/baco_test.sh"

# Save our own log next to this script, so the user does not have to tee.
LOG_DIR="$(dirname "$(readlink -f "$0")")/logs"
mkdir -p "$LOG_DIR" || die "can't create $LOG_DIR"
LOG="$LOG_DIR/baco-test-$(date +%s).log"
TRACE_OUT="$LOG_DIR/rpm-trace-$(date +%s).txt"
KLOG="$LOG_DIR/kmsg-live-$(date +%s).txt"
# v5: tee to the LOG FILE ONLY - the console gets milestone lines via
# /dev/tty. Every stdout line is an fbcon redraw, and each redraw runs a
# dirtyfb commit -> pm_runtime_get (that is the usage ping-pong that
# bounced the runtime suspend 24 ms into BACO and then hit the fragile
# post-resume reinit). Silence is test hygiene here.
exec > >(tee "$LOG" >/dev/null) 2>&1
tty_line() { [ -t 1 ] || echo "$*" > /dev/tty 2>/dev/null; }
tty_line "logging to: $LOG (console stays quiet; full output in the log)"
tty_line "kmsg mirror (fsync per line): $KLOG"

# Script milestone onto the kernel wire so the fsynced kmsg mirror pins
# our shell-side stage markers in order between the kernel breadcrumbs.
mark() { echo "<6>baconotice: $*" > /dev/kmsg 2>/dev/null || echo "baconotice(fail): $*" >> "$KLOG"; }

# Mirror the kernel lines that matter and fsync each write. Stops losing
# the last second's breadcrumbs to a hard CPU freeze (the failure mode
# that ate the 2026-10-23 18:53 run: no journal, no trace, no dmesg -w).
(
	[ -e /dev/kmsg ] || exit 0
	: > "$KLOG" && sync -f "$KLOG" 2>/dev/null
	while IFS= read -r ln; do
		case "$ln" in
			*0000:01:00.0*|*0000:01:00.1*|*baconotice*|*amdgpu*|*smc*|*SMC*|*BACO*|*hung*task*|*Oops*|*BUG:*|*Call\ Trace*|*panic*|*PCIe*|*NMI*)
				: ;;
			*)	continue ;;
		esac
		printf '%s\n' "$ln" >> "$KLOG"
		sync -f "$KLOG" 2>/dev/null || sync
	done < /dev/kmsg
) &
KMSG_TAILER_PID=$!
trap 'kill "$KMSG_TAILER_PID" 2>/dev/null' EXIT

step "baseline power state"
show_pm baseline
mark "stage: baseline"

step "put sysrq on full* (default mask here cannot task-dump)"
if [ -w /proc/sys/kernel/sysrq ]; then
	echo 1 > /proc/sys/kernel/sysrq
	echo "sysrq=$(cat /proc/sys/kernel/sysrq)"
else
	echo "(sysrq not writable)"
fi

step "arm the rpm tracepoints"
if [ "$(cat "$TRACE/tracing_on")" = "1" ] && grep -q 1 "$TRACE/events/rpm/enable"; then
	echo "boot tracer active - keeping the existing buffer"
	KEEP_BOOT_BUFFER=1
else
	KEEP_BOOT_BUFFER=0
	: > "$TRACE/trace"
fi
echo 0 > "$TRACE/tracing_on"
echo nop > "$TRACE/current_tracer"
echo 1 > "$TRACE/events/rpm/enable"
echo 1 > "$TRACE/tracing_on"
echo "KEEP_BOOT_BUFFER=$KEEP_BOOT_BUFFER"

stop_desktop_done=0
step "stop the desktop session (compositor holds the GPU awake)"
mark "stage: stopping desktop"
systemctl isolate multi-user.target
stop_desktop_done=1
sleep 5

# cursor blink redraws every ~0.5 s; disable it before ANY poll so the
# damage worker never runs during the quiet phases
ORIG_CURSOR_BLINK=$(cat "$CURSOR_BLINK" 2>/dev/null || echo 1)
[ -w "$CURSOR_BLINK" ] && echo 0 > "$CURSOR_BLINK"

WD_GATE=$(mktemp /tmp/baco-wd-gate.XXXXXX)
# Watchdog: if the script never disarms us (rm -f of the gate on every exit
# path below), the suspend wedged with the whole console. Dumps what the
# next reboot would otherwise erase, then reboots from inside the kernel.
(
	sleep "$WD_SECS"
	if [ -e "$WD_GATE" ]; then
		{
			echo
			echo "=== WATCHDOG $(date +%F' '%T): script did not finish in ${WD_SECS}s - the SUSPEND WEDGED ==="
		} >> "$LOG"
		# ftrace buffer dies with the machine; /tmp too. Both first.
		echo 0 > "$TRACE/tracing_on" 2>/dev/null
		echo 0 > "$TRACE/events/rpm/enable" 2>/dev/null
		grep "0000:01:00.0" "$TRACE/trace" > "$TRACE_OUT" 2>/dev/null
		chmod 644 "$TRACE_OUT"
		echo "watchdog: rpm trace snapshot: $TRACE_OUT" >> "$LOG"
		# 'w' = stacks of the BLOCKED tasks only. The full 't' flood was
		# truncated/interleaved by journald rate limiting; 'w' is tiny.
		echo w > /proc/sysrq-trigger 2>/dev/null
		echo "watchdog: sysrq 'w' (blocked tasks) issued" >> "$LOG"
		# khungtaskd prints its "blocked for more than 120 s" INFO + blocker
		# report at ~120 s after the wedge; give it one extra wake window
		sleep 15 && echo w > /proc/sysrq-trigger 2>/dev/null
		echo "watchdog: 2nd 'w'; copying the kernel journal so the flood can't lose it" >> "$LOG"
		sleep 3
		journalctl -k > "${LOG_DIR}/kernel-journal-$(date +%s).txt" 2>/dev/null
		sync 2>/dev/null
		# then reboot without involving the wedged runtime pm
		echo "watchdog: rebooting" >> "$LOG"
		echo b > /proc/sysrq-trigger 2>/dev/null
		sleep 300
	fi
) &
disarm_wd() {
	rm -f "$WD_GATE"
	kill "$wd_pid" 2>/dev/null
	kill "$KMSG_TAILER_PID" 2>/dev/null
}
trap disarm_wd EXIT
wd_pid=$!

step "who still has the DRM device open"
if command -v lsof >/dev/null 2>&1; then
	lsof /dev/dri/card* /dev/dri/render* 2>/dev/null || echo "(no drm opens)"
	lsof /dev/snd/* 2>/dev/null || echo "(no snd opens)"
else
	echo "(lsof not installed)"
fi

show_pm "usage at rest"
poll "usage at rest, steady?" 3

step "blank the console (DPMS off) - the Windows BacoSGpu idle condition"
ORIG_DELAY=$(cat "$DEV/power/autosuspend_delay_ms" 2>/dev/null || echo 5000)
echo 1000 > "$DEV/power/autosuspend_delay_ms"
mark "stage: blanking console (DPMS off), delay=1000ms"
echo 1 > "$FB"

step "poll after blank (silent, 30 polls - BACO hold)"
poll "memory: usage must reach 0 for autosuspend" 30

step "BACO entry check"
if dmesg | grep -q "si: BACO entered"; then
	echo "PASS: si: BACO entered"
else
	echo "FAIL: si: BACO entered not found"
fi
echo "-- amdgpu markers since blank --"
dmesg | grep -E "0000:01:00.0|BACO" | tail -n 40

step "wake it up again"
echo "$ORIG_DELAY" > "$DEV/power/autosuspend_delay_ms"
mark "stage: waking (control=on first, then unblank)"
tty_line "waking..."
# every write below can block forever in the wedged pm core - bound them
if ! timeout 30 sh -c "echo on > '$DEV/power/control'"; then
	echo "E: control=on write blocked"
fi
mark "stage: unblanking (control=on returned)"
if ! timeout 30 sh -c "echo 0 > '$FB'"; then
	echo "FAIL: unblank write BLOCKED (the suspect itself)"
fi
[ -w "$CURSOR_BLINK" ] && timeout 10 sh -c "echo '$ORIG_CURSOR_BLINK' > '$CURSOR_BLINK'"
echo "quiet for 8 s: the post-resume reinit is where the 2026-10-24 17:05 run hard-froze; stay off the console"
sleep 8

step "poll after wake"
poll "memory: BACO exit dmesg should be there"
if dmesg | grep -q "si: BACO exited"; then
	echo "PASS: si: BACO exited"
else
	echo "FAIL: si: BACO exited not found"
fi

step "final state after wake"
show_pm final
echo "-- latest dmesg --"
dmesg | tail -n "$DMESG_LINES"

step "rpm trace snapshot"
echo 0 > "$TRACE/tracing_on"
echo 0 > "$TRACE/events/rpm/enable"
grep "0000:01:00.0" "$TRACE/trace" > "$TRACE_OUT" || echo "(no 0000:01:00.0 rpm events captured)"
if [ "$KEEP_BOOT_BUFFER" = "1" ]; then
	echo 1 > "$TRACE/tracing_on"
	echo 1 > "$TRACE/events/rpm/enable"
fi
chmod 644 "$TRACE_OUT"
echo "events captured: $(wc -l < "$TRACE_OUT")  full trace: $TRACE_OUT"
grep -B1 -A1 "rpm_suspend\|rpm_return_int: rpm_suspend\|cnt-0\b" "$TRACE_OUT" | head -60
echo "-- last 20 events --"
tail -n 20 "$TRACE_OUT"

echo auto > "$DEV/power/control" 2>/dev/null

echo
disarm_wd
trap - EXIT
kill "$KMSG_TAILER_PID" 2>/dev/null
mark "stage: test complete"
echo "timestamped $(date +%T); trace: $TRACE_OUT; log: $LOG; kmsg mirror: $KLOG"
echo "buffers snapshot copied; the boot tracer (if enabled) keeps running"

if [ "${BACO_TEST_KEEP_CONSOLE:-0}" != "1" ]; then
	step "restore graphical session"
	systemctl isolate graphical.target
	stop_desktop_done=0
else
	step "console kept: restore with 'systemctl isolate graphical.target'"
fi
echo "done"
