#!/bin/bash
# Kernel profiler for HP ProDesk 600 G1 (i5-4590 Haswell 4C, 16GB, SSD+HDD)
# Uses: perf, trace-cmd/ftrace, bpftrace (all present on this box)
# Usage: ./kprofile.sh [--quick|--full] [--dur SECS] [--out DIR] [command...]
set -euo pipefail

DUR=10
MODE="quick"
OUT="/tmp/kprofile-$(date +%Y%m%d-%H%M%S)"
CMD=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --quick|--full) MODE="${1#--}"; shift ;;
    --dur) DUR="$2"; shift 2 ;;
    --out) OUT="$2"; shift 2 ;;
    -h|--help) sed -n '2,8p' "$0"; exit 0 ;;
    --) shift; CMD+=("$@"); break ;;
    *) CMD+=("$1"); shift ;;
  esac
done

mkdir -p "$OUT"
echo "[*] mode=$MODE dur=${DUR}s out=$OUT"

# System snapshot (ties profile to your tuned knobs)
{
  uname -a; lscpu | head -20; free -h
  sysctl vm.swappiness vm.vfs_cache_pressure vm.dirty_ratio \
    vm.dirty_background_ratio vm.dirty_expire_centisecs \
    kernel.sched_migration_cost_ns 2>/dev/null || true
  cat /sys/block/sd*/queue/scheduler 2>/dev/null || true
} | tee "$OUT/system.txt" >/dev/null

# sudo or fallback (perf_event_paranoid=4 blocks unprivileged -a)
if sudo -n true 2>/dev/null; then SUDO="sudo"; PERF_A="-a";
else SUDO=""; PERF_A="";
  echo "[!] no passwordless sudo: system-wide (-a) disabled."
  echo "    For full kernel profile run: sudo -v, or"
  echo "    sudo sysctl -w kernel.perf_event_paranoid=1"
fi

# 1. perf stat — always
echo "[*] perf stat..."
$SUDO perf stat $PERF_A -- sleep "$DUR" 2>&1 | tee "$OUT/perf-stat.txt" >/dev/null || true

# 2. perf record — call-graph, Haswell-friendly freq
echo "[*] perf record..."
if [[ ${#CMD[@]} -gt 0 ]]; then
  $SUDO perf record -F 99 $PERF_A -g -o "$OUT/perf.data" -- "${CMD[@]}" 2>&1 | tee "$OUT/perf-record.log" >/dev/null || true
else
  $SUDO perf record -F 99 $PERF_A -g -o "$OUT/perf.data" -- sleep "$DUR" 2>&1 | tee "$OUT/perf-record.log" >/dev/null || true
fi
perf report -i "$OUT/perf.data" --stdio > "$OUT/perf-report.txt" 2>/dev/null || true
$SUDO chown "$USER:$USER" "$OUT"/perf.data 2>/dev/null || true

if [[ "$MODE" == "full" ]]; then
  # 3. ftrace sched latency via trace-cmd
  echo "[*] trace-cmd (function_graph: scheduler + writeback)..."
  $SUDO trace-cmd record -p function_graph -l 'schedule*' -l '*writeback*' \
    -o "$OUT/trace.dat" sleep "$DUR" >/dev/null 2>&1 || true
  trace-cmd report "$OUT/trace.dat" > "$OUT/trace.txt" 2>/dev/null || true
  $SUDO chown "$USER:$USER" "$OUT/trace.dat" 2>/dev/null || true

  # 4. bpftrace: vmscan + writeback counts (covers your patched paths)
  echo "[*] bpftrace (vmscan/writeback)..."
  $SUDO timeout "$DUR" bpftrace -e 'kprobe:shrink_* { @[func] = count(); }
    tracepoint:writeback:writeback_dirty_page { @dirty_pages = count(); }
    END { print(@); clear(@); }' > "$OUT/bpftrace.txt" 2>&1 || true

  # 5. Load + I/O context
  vmstat 1 "$DUR" > "$OUT/vmstat.txt" 2>&1 &
  iostat -x 1 "$DUR" > "$OUT/iostat.txt" 2>&1 || true
  wait || true
fi

echo "[+] done: $OUT"
ls -lh "$OUT"
