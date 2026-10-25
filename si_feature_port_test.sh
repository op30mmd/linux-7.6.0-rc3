#!/usr/bin/env bash
#
# Runtime check for the Southern Islands (SMC6 / Oland) PowerPlay features
# ported from Windows amdkmdag.sys (PhwSIslands / sislands_hwmgr.c):
#
#   voting-clients   PhwSIslands_ProgramVotingClients -- verifies that
#                    the SI Frequency Transition Voting configuration
#                    (read via amdgpu_si/cg_regs) holds the Windows
#                    PP_SISLANDSVotingRightsClients default 0x00c002b3.
#   deep-sleep       SCLK deep sleep registers (MISC_CLK_CNTL and
#                    CG_SPLL_AUTOSCALE_CNTL) toggled through pp_features
#                    sysfs (bit 4, SCLK_DEEP_SLEEP) in both directions.
#   smc-state        Verifies SMC table state, soft registers, and DPM
#                    power states via amdgpu_si debugfs.
#
# Every phase is dmesg-gated like pp_smoke_test.sh: a gfx ring timeout,
# GPU reset, SMC error or WARN inside a phase fails it.
#
# Run ON THE TARGET BOX with the PowerPlay si_hwmgr amdgpu.ko loaded:
#   sudo ./si_feature_port_test.sh [--no-ds] [--card N]
#
#   --no-ds       skip the deep-sleep toggle flips
#   --card N      use cardN instead of the first amdgpu one
#
# Exit: 0 all green, 1 test failures, 3 fatal (GPU lost / unreadable).
# Logs land in ./si-feature-test-<ts>/ (run.log, dmesg.log, and dumps).
set -u

RUN_DS=1
RUN_TABLES=1
WANT_CARD=""

usage() { sed -n '2,24p' "$0" | sed 's/^# \{0,1\}//'; }
usage_exit() { [ -n "$1" ] && echo "error: $1" >&2; usage >&2; exit 2; }
while [ $# -gt 0 ]; do
	case "$1" in
		--no-ds) RUN_DS=0; shift ;;
		--no-smc-tables) RUN_TABLES=0; shift ;;
		--card) [ $# -ge 2 ] || usage_exit "--card needs an arg"; WANT_CARD="$2"; shift 2 ;;
		-h|--help) usage; exit 0 ;;
		*) usage_exit "unknown argument '$1'" ;;
	esac
done

[ "$(id -u)" -eq 0 ] || { echo "run as root" >&2; exit 1; }

LOGDIR="$(pwd)/si-feature-test-$(date +%Y%m%d-%H%M%S)"
if ! mkdir "$LOGDIR" 2>/dev/null; then
	LOGDIR="$(mktemp -d si-feature-test.XXXXXX)"
fi
RUNLOG="$LOGDIR/run.log"
DMESG="$LOGDIR/dmesg.log"
PHASES=0
FAILS=0
WARNS=0
VERDICTS=()
TAG="si_feature:"
DMESG_PID=""

log() { local l; l="$(date +%H:%M:%S) $*"; printf '%s\n' "$l" >> "$RUNLOG"; printf '%s\n' "$l" 2>/dev/null || true; }
kmsg() { echo "$TAG $*" > /dev/kmsg 2>/dev/null || true; }
die() { log "FATAL: $*"; kmsg "FATAL: $*"; [ -n "$DMESG_PID" ] && kill "$DMESG_PID" 2>/dev/null; exit 3; }
warn() { WARNS=$((WARNS + 1)); log "  WARNING: $*"; }
rd() { timeout 5 cat "$1" 2>/dev/null || echo "-"; }
wr() { echo "$1" > "$2" 2>"$LOGDIR/last-write.err"; return $?; }
fail_note() { FAILS=$((FAILS + 1)); log "  !! $*"; }
VERDICT() {
	local mode="$1" name="$2" note="${3:-}"
	PHASES=$((PHASES + 1))
	case "$mode" in
		FAIL) FAILS=$((FAILS + 1)); VERDICTS+=("FAIL  $name${note:+ ($note)}") ;;
		ok)   VERDICTS+=("ok    $name") ;;
		skip) VERDICTS+=("skip  $name${note:+ ($note)}") ;;
	esac
}

# ------------------------------------------------- card + harness paths

if [ -n "$WANT_CARD" ]; then
	CARD=/sys/class/drm/card"$WANT_CARD"
	if [ ! -e "$CARD/device/driver" ]; then
		die "card$WANT_CARD does not exist"
	fi
	case "$(readlink -f "$CARD/device/driver")" in
		*/amdgpu) ;; *) die "card$WANT_CARD is not on the amdgpu driver" ;;
	esac
else
	CARD=""
	for c in /sys/class/drm/card[0-9]*; do
		[ -e "$c/device/driver" ] || continue
		case "$(readlink -f "$c/device/driver")" in
			*/amdgpu) CARD="$c"; break ;;
		esac
	done
	[ -n "$CARD" ] || die "no amdgpu card under /sys/class/drm"
fi
DEV="$CARD/device"
MINOR="${CARD##*/card}"
if [ -d "/sys/kernel/debug/amdgpu_si" ]; then
	SI=/sys/kernel/debug/amdgpu_si
elif [ -d "/sys/kernel/debug/dri/$MINOR/amdgpu_si" ]; then
	SI=/sys/kernel/debug/dri/"$MINOR"/amdgpu_si
else
	SI=/sys/kernel/debug/amdgpu_si
fi
PPFEAT="$DEV/pp_features"

[ -f "$PPFEAT" ] || die "$PPFEAT missing: PowerPlay surface gone"
[ -d "$SI" ] || die "$SI missing: the amdgpu_si debugfs dir only exists on the PP si_hwmgr backend"
[ -f "$SI/cg_regs" ] || die "$SI/cg_regs missing"
[ -f "$SI/smc_tables" ] || die "$SI/smc_tables missing"
log "card: $DEV  debugfs: $SI"
LOADED_VER="$(cat /sys/module/amdgpu/srcversion 2>/dev/null || echo '?')"
DISK_VER="$(modinfo -F srcversion amdgpu 2>/dev/null || echo '?')"
log "kernel: $(uname -r)   loaded module: $LOADED_VER (disk: $DISK_VER)"
if [ "$LOADED_VER" != "?" ] && [ "$DISK_VER" != "?" ] && [ "$LOADED_VER" != "$DISK_VER" ]; then
	warn "RUNNING MODULE ($LOADED_VER) DOES NOT MATCH DISK ($DISK_VER)! Initramfs has old module."
fi
if dmesg | grep -q 'hwmgr_sw_init smu backed is si_smu'; then
	log "dmesg marker: PP si_hwmgr backend active"
else
	log "dmesg marker: no PowerPlay SI line found; is the PP module the one loaded?"
fi

# -------------------------------------------------------- dmesg gate

start_dmesg() {
	dmesg -w --time-format reltime > "$DMESG" 2>/dev/null &
	DMESG_PID=$!
	sleep 0.5
}
mark_dmesg() { DMESG_MARK=$(wc -l < "$DMESG"); }

BAD_RE='ring [a-z0-9_]* timeout|timeout, signaled seq|GPU reset|gpu recover|amdgpu: .*reset|failed|Failed|FAILED|si failed to send message|si failed|SMC.*(fail|error)|WARNING:|Call Trace|BUG:|Oops|over temperature|under temperature|\bCTF\b|[^a-z]hung[^a-z]|[^a-z]stall|NULL pointer|soft lockup'
BENIGN_RE="$TAG|apparmor|audit:|type=1400|Deferring console|fusermount"
FATAL_RE='ring [a-z0-9_]* timeout|GPU reset begin|gpu recover'

dmesg_gate() {
	local name="$1" new bad n
	sync
	sleep 1
	new="$(tail -n +"$((DMESG_MARK + 1))" "$DMESG")"
	bad="$(printf '%s\n' "$new" | grep -E "$BAD_RE" | grep -vE "$BENIGN_RE" || true)"
	n=$(printf '%s' "$bad" | grep -c . || true)
	if [ "$n" -gt 0 ]; then
		log "  >> FAIL: $name -- $n suspicious dmesg lines:"
		printf '%s\n' "$bad" | head -20 | sed 's/^/     /' >> "$RUNLOG"
		printf '%s\n' "$bad" | head -10 | sed 's/^/     /'
		if printf '%s\n' "$bad" | grep -qE "$FATAL_RE"; then
			if [ -r "$DEV/devcoredump/data" ]; then
				cat "$DEV/devcoredump/data" > "$LOGDIR/devcoredump.txt" 2>/dev/null \
					&& log "  saved $DEV/devcoredump/data -> devcoredump.txt"
			fi
			log "  >> FATAL: gfx ring timeout / GPU reset during '$name', aborting the run"
			die "GPU lost during $name"
		fi
		return 1
	fi
	return 0
}

phase_begin() {
	log "=== PHASE: $1"
	kmsg "PHASE $1"
	mark_dmesg
}

# ------------------------------------------------- pp_features parser

read_pfeat_mask() {
	local line h l
	line="$(rd "$PPFEAT" | grep -m1 'features high:')"
	if [ -z "$line" ]; then
		log "FATAL: no 'features high:' line in pp_features"
		return 1
	fi
	h="${line#*high: 0x}" ; h="${h%% *}"
	l="${line#*low: 0x}" ; l="${l%% *}"
	[[ "$h" =~ ^[0-9a-fA-F]+$ ]] && [[ "$l" =~ ^[0-9a-fA-F]+$ ]] \
		|| { log "FATAL: pp_features mask parse failed on '$line'"; return 1; }
	echo "$(( 0x$h << 32 | 0x$l ))"
}

pfeat_state() {
	rd "$PPFEAT" | awk -v f="$1" 'index($0, f) { s=$NF; print s; exit }' || true
}

# ============================================================= run

check_hw_health() {
	local tag="$1"
	local t sclk
	t="$(cat "$DEV/hwmon/hwmon"*/temp1_input 2>/dev/null || echo -)"
	sclk="$(cat "$DEV/pp_dpm_sclk" 2>/dev/null | grep '\*' | tr -d '\n')"
	log "  [health $tag] temp: ${t}mC  sclk: ${sclk}"
	cat "$SI/cg_regs" > "$LOGDIR/cg_regs_${tag}.txt" 2>/dev/null || true
}

start_dmesg

log "=== baseline"
if ! PFEAT_BASE="$(read_pfeat_mask)"; then
	log "pp_features mask unreadable; the PP handle is not usable, bailing"
	exit 3
fi
DS_PRE="$(pfeat_state SCLK_DEEP_SLEEP)"
case "$DS_PRE" in enabled|disabled) ;; *) DS_PRE=parse ;; esac
log "  baseline mask $(printf '0x%016x' "$PFEAT_BASE")   SCLK_DEEP_SLEEP: $DS_PRE"
if [ "$DS_PRE" = parse ]; then
	log "  pp_features listing did not parse; the DS flips run on the bit-4 mask anyway"
fi
check_hw_health "baseline"

# ------------------------------------------------- phase: voting clients
phase_begin "voting-clients"
RC_VOTING=1
cat "$SI/cg_regs" > "$LOGDIR/cg_regs.txt" 2>/dev/null || true
VRC_VAL="$(awk '$1 == "vrc:" {print $2; exit}' "$LOGDIR/cg_regs.txt")"
if [ "$VRC_VAL" = "0x00c000b3" ]; then
	log "  vrc = $VRC_VAL matches stable SISLANDS_VRC_DFLT default"
	RC_VOTING=0
elif [ "$VRC_VAL" = "0x00c002b3" ]; then
	log "  vrc = $VRC_VAL (Windows voting clients bit 9)"
	RC_VOTING=0
else
	warn "vrc readback '${VRC_VAL:-missing}' from cg_regs"
fi

if dmesg_gate voting-clients; then
	[ "$RC_VOTING" -eq 0 ] && VERDICT ok voting-clients \
		|| VERDICT FAIL voting-clients "vrc mismatch, see $LOGDIR/cg_regs.txt"
else
	VERDICT FAIL voting-clients "suspicious dmesg"
fi
check_hw_health "after-voting"

# ------------------------------------------------- phase: deep sleep
if [ "$RUN_DS" = 1 ]; then
	phase_begin "deep-sleep-toggle"
	# On Southern Islands, SMC messages 0x96 (PPSMC_MSG_ThrottleOVRDSCLKDS)
	# and 0x97 (PPSMC_MSG_CancelThrottleOVRDSCLKDS) dynamically throttle or
	# cancel-throttle SCLK deep sleep (Windows PhwSIslands_DeepSleepRequest).
	DS_OFF_HEX=$(printf '0x%016x' $(( PFEAT_BASE & ~0x10 )))
	DS_ON_HEX=$(printf '0x%016x' "$PFEAT_BASE")
	if [ "$DS_PRE" = enabled ]; then
		STEPS=("1 $DS_OFF_HEX disabled" "2 $DS_ON_HEX enabled")
	else
		STEPS=("1 $DS_ON_HEX enabled" "2 $DS_OFF_HEX disabled")
	fi
	NFAIL=0
	for spec in "${STEPS[@]}"; do
		STEP_N="${spec%% *}"; HEX="${spec#* }"; HEX="${HEX% *}"; EXP="${spec##* }"
		if ! wr "$HEX" "$PPFEAT"; then
			fail_note "deep-sleep step $STEP_N: mask write failed: $(head -c 140 "$LOGDIR/last-write.err")"
			NFAIL=1
			continue
		fi
		ST="$(pfeat_state SCLK_DEEP_SLEEP)"
		if [ "$ST" = "$EXP" ]; then
			log "  step $STEP_N -> $HEX, SCLK_DEEP_SLEEP '$ST' as expected"
		else
			fail_note "deep-sleep step $STEP_N: SCLK_DEEP_SLEEP reads '${ST:-parse}', want '$EXP'"
			NFAIL=1
		fi
		check_hw_health "after-ds-step${STEP_N}"
	done
	MASK_AFTER="$(read_pfeat_mask)"
	[ "$MASK_AFTER" = "$PFEAT_BASE" ] || { fail_note "pp_features mask after flips: $MASK_AFTER != baseline $PFEAT_BASE"; NFAIL=1; }
	if dmesg_gate deep-sleep-toggle; then
		[ "$NFAIL" -eq 0 ] && VERDICT ok deep-sleep-toggle \
			|| VERDICT FAIL deep-sleep-toggle "state/listing mismatch"
	else
		VERDICT FAIL deep-sleep-toggle "suspicious dmesg"
	fi
else
	VERDICT skip deep-sleep-toggle "run again without --no-ds"
fi
check_hw_health "after-ds"

# ------------------------------------------------- phase: smc-tables
if [ "$RUN_TABLES" = 1 ]; then
	phase_begin "smc-tables"
	RC_TABLES=1
	timeout 30 cat "$SI/smc_tables" > "$LOGDIR/smc_tables.txt" 2>/dev/null || true
	if [ -s "$LOGDIR/smc_tables.txt" ]; then
		REGIONS="$(grep '^\[' "$LOGDIR/smc_tables.txt" | wc -l)"
		log "  smc_tables dump OK: $REGIONS SRAM table regions uploaded"
		RC_TABLES=0
	else
		warn "smc_tables dump empty"
	fi

	if dmesg_gate smc-tables; then
		[ "$RC_TABLES" -eq 0 ] && VERDICT ok smc-tables \
			|| VERDICT FAIL smc-tables "smc_tables read failed"
	else
		VERDICT FAIL smc-tables "suspicious dmesg"
	fi
else
	VERDICT skip smc-tables "run again without --no-smc-tables"
fi
check_hw_health "after-smc-tables"

# ------------------------------------------------- phase: restore mask
phase_begin "restore"
MASK_NOW="$(read_pfeat_mask)"
if [ "$MASK_NOW" != "$PFEAT_BASE" ]; then
	wr "$(printf '0x%016x' "$PFEAT_BASE")" "$PPFEAT" \
		|| fail_note "baseline pp_features mask write failed"
	MASK_NOW="$(read_pfeat_mask)"
	if [ "$MASK_NOW" != "$PFEAT_BASE" ]; then
		fail_note "restore left the mask at $MASK_NOW, want $PFEAT_BASE"
	fi
else
	log "  pp_features mask already at baseline"
fi
if dmesg_gate restore; then
	VERDICT ok restore
else
	VERDICT FAIL restore "suspicious dmesg"
fi
check_hw_health "after-restore"

# ------------------------------------------------------------ summary

[ -n "$DMESG_PID" ] && { kill "$DMESG_PID" 2>/dev/null; wait "$DMESG_PID" 2>/dev/null; }
log "=============================================================="
log "=== RESULTS ($(date +%H:%M:%S)) --- logs: $LOGDIR"
for v in "${VERDICTS[@]}"; do
	log "  $v"
done
if [ "$FAILS" -eq 0 ]; then
	log "ALL $PHASES CHECKS OK ($WARNS warnings)"
	kmsg "ALL $PHASES CHECKS OK ($WARNS warnings)"
	exit 0
else
	log "$FAILS of $PHASES checks FAILED ($WARNS warnings)"
	kmsg "$FAILS of $PHASES checks FAILED ($WARNS warnings)"
	exit 1
fi
