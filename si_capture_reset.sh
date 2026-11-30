#!/usr/bin/env bash
#
# Capture the evidence a GPU reset leaves behind, before it expires.
#
# A devcoredump is deleted by the kernel ~5 minutes after it appears, and
# the DPM history that led to the hang is only in dmesg if dynamic debug
# was on. This installs a udev rule that runs on devcoredump creation and
# saves, into /var/log/amdgpu-reset/<timestamp>/:
#   coredump.txt   the devcoredump (IP state at the hang)
#   dmesg.log      the whole ring buffer, including the DPM transitions
#   sysfs.txt      clocks, levels, temperature, power cap, OD values
#
#   sudo ./si_capture_reset.sh install     install the rule and enable
#                                          persistent DPM debug logging
#   sudo ./si_capture_reset.sh uninstall   remove both
#   sudo ./si_capture_reset.sh capture     capture now (what udev runs)
#
set -u

RULE=/etc/udev/rules.d/99-amdgpu-reset-capture.rules
HELPER=/usr/local/sbin/amdgpu-reset-capture
DYNDBG=/etc/modprobe.d/amdgpu-si-debug.conf
OUTBASE=/var/log/amdgpu-reset

case "${1:-}" in
install)
	[ "$(id -u)" -eq 0 ] || { echo "run as root" >&2; exit 1; }
	install -m 0755 "$0" "$HELPER"
	cat > "$RULE" <<-EOF
	# amdgpu GPU reset: save the devcoredump and dmesg before they expire
	SUBSYSTEM=="devcoredump", ACTION=="add", RUN+="$HELPER capture"
	EOF
	# the SI DPM transitions, so a hang has a history in front of it.
	# One state adjust prints a handful of lines and only happens on a
	# state change, not per frame, so this is not a busy log.
	cat > "$DYNDBG" <<-EOF
	options amdgpu dyndbg="file *si_hwmgr.c +p; file *si_smumgr.c +p"
	EOF
	udevadm control --reload-rules
	mkdir -p "$OUTBASE"
	echo "installed: $RULE, $HELPER, $DYNDBG"
	echo "run 'update-initramfs -u' and reboot for the DPM logging to take effect"
	;;
uninstall)
	[ "$(id -u)" -eq 0 ] || { echo "run as root" >&2; exit 1; }
	rm -f "$RULE" "$HELPER" "$DYNDBG"
	udevadm control --reload-rules
	echo "removed (captures under $OUTBASE are kept)"
	;;
capture)
	out="$OUTBASE/$(date +%Y%m%d-%H%M%S)"
	mkdir -p "$out" || exit 0
	dmesg > "$out/dmesg.log" 2>/dev/null
	for d in /sys/class/devcoredump/devcd*; do
		[ -r "$d/data" ] || continue
		cat "$d/data" > "$out/coredump.txt" 2>/dev/null && break
	done
	for c in /sys/class/drm/card[0-9]*; do
		[ -e "$c/device/pp_dpm_sclk" ] || continue
		{
			echo "## $(date)  $c"
			for f in pp_dpm_sclk pp_dpm_mclk pp_dpm_pcie \
				 power_dpm_force_performance_level power_dpm_state \
				 pp_cur_state pp_sclk_od pp_mclk_od pp_od_clk_voltage; do
				[ -e "$c/device/$f" ] && { echo "--- $f"; cat "$c/device/$f"; }
			done
			for h in "$c"/device/hwmon/hwmon*/; do
				for f in temp1_input pwm1 pwm1_enable power1_cap freq1_input freq2_input; do
					[ -e "$h$f" ] && printf '%s: %s\n' "$f" "$(cat "$h$f")"
				done
			done
		} >> "$out/sysfs.txt" 2>/dev/null
	done
	logger -t amdgpu-reset-capture "saved GPU reset evidence to $out"
	;;
*)
	sed -n '2,20p' "$0"
	exit 1
	;;
esac
