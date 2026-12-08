#!/usr/bin/env bash
# pib's own load on its Raspberry Pi, for the Skill Lab's limits (config/skill_lab.yaml, pib_guard).
#
# Run it on pib (over SSH or in a terminal on pib) with pib's stack running and the Skill Lab idle (no job in its
# Queue), once per phase. Every phase appends to one CSV; --summary prints the summary and the suggested limits.
#
#   tools/pib_load_probe.sh idle            # 10 minutes, nothing to do
#   tools/pib_load_probe.sh voice 300       # 5 minutes while you talk to pib (voice assistant)
#   tools/pib_load_probe.sh camera 300      # 5 minutes with the camera streaming (Cerebra's camera view open)
#   tools/pib_load_probe.sh dryrun 300      # 5 minutes while a learned skill runs on pib as a dry run, again and again
#   tools/pib_load_probe.sh --summary       # summary of everything recorded, and the two suggested limits
#
# Arguments: PHASE [SECONDS (default 600)] [INTERVAL_S (default 5)]. Output folder: $PIB_PROBE_DIR, default
# ~/pib_load_probe (pib_load.csv, summary.txt). Send pib_load.csv and summary.txt back.
#
# Each sample: free -m, docker stats --no-stream (CPU % and memory per container), /proc/pressure/cpu and
# /proc/pressure/memory, /proc/loadavg, the CPU temperature, and vcgencmd get_throttled (or the firmware's
# get_throttled file) when present. Nothing is changed on the Pi; it only reads.
set -u

OUT_DIR="${PIB_PROBE_DIR:-$HOME/pib_load_probe}"
CSV="$OUT_DIR/pib_load.csv"
HEADER="time,phase,kind,name,cpu_pct,mem_mb,mem_total_mb,mem_used_mb,mem_available_mb,swap_used_mb,psi_cpu_some_avg10,psi_mem_some_avg10,psi_mem_full_avg10,load1,temp_c,throttled"

summary() {
  if [ ! -f "$CSV" ]; then echo "no samples yet: $CSV"; exit 1; fi
  if ! command -v python3 >/dev/null 2>&1; then echo "python3 is needed for the summary; send $CSV back instead"; exit 1; fi
  python3 - "$CSV" <<'PY' | tee "$OUT_DIR/summary.txt"
import csv, sys, statistics as st
rows = list(csv.DictReader(open(sys.argv[1])))
def f(x):
    try:
        return float(x)
    except (TypeError, ValueError):
        return None
def p95(xs):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(round(0.95 * (len(xs) - 1))))] if xs else None
def fmt(x, nd=0):
    return "-" if x is None else f"{x:.{nd}f}"
phases = []
for r in rows:
    if r["phase"] not in phases:
        phases.append(r["phase"])
print("pib load probe:", len(rows), "rows,", ", ".join(phases))
skill = lambda n: "skill-lab" in n or "skill_lab" in n
pib_mem = {}
pib_cpu = {}
for ph in phases:
    host = [r for r in rows if r["phase"] == ph and r["kind"] == "host"]
    cont = [r for r in rows if r["phase"] == ph and r["kind"] == "container"]
    print(f"\n== {ph}: {len(host)} samples")
    used = [f(r["mem_used_mb"]) for r in host if f(r["mem_used_mb"]) is not None]
    avail = [f(r["mem_available_mb"]) for r in host if f(r["mem_available_mb"]) is not None]
    cpu = [f(r["cpu_pct"]) for r in host if f(r["cpu_pct"]) is not None]
    print(f"RAM used MB: mean {fmt(st.mean(used) if used else None)}, p95 {fmt(p95(used))}, max {fmt(max(used) if used else None)};"
          f" available MB: min {fmt(min(avail) if avail else None)}")
    print(f"CPU % of all cores: mean {fmt(st.mean(cpu) if cpu else None, 1)}, p95 {fmt(p95(cpu), 1)}")
    for key, label in (("psi_cpu_some_avg10", "CPU pressure some"), ("psi_mem_some_avg10", "memory pressure some"),
                       ("psi_mem_full_avg10", "memory pressure full")):
        v = [f(r[key]) for r in host if f(r[key]) is not None]
        print(f"{label} (avg10 %): mean {fmt(st.mean(v) if v else None, 1)}, p95 {fmt(p95(v), 1)}, max {fmt(max(v) if v else None, 1)}")
    l1 = [f(r["load1"]) for r in host if f(r["load1"]) is not None]
    tc = [f(r["temp_c"]) for r in host if f(r["temp_c"]) is not None]
    thr = sorted({r["throttled"] for r in host if r["throttled"] not in ("", "0x0", "-")})
    print(f"load1: mean {fmt(st.mean(l1) if l1 else None, 2)}, max {fmt(max(l1) if l1 else None, 2)}; "
          f"temperature max {fmt(max(tc) if tc else None, 1)} C; throttled flags: {', '.join(thr) or 'none'}")
    names = sorted({r["name"] for r in cont})
    if names:
        print("containers (CPU % of one core: mean / p95; memory MB: mean / max):")
    tot_mem, tot_cpu = {}, {}
    for n in names:
        rr = [r for r in cont if r["name"] == n]
        c = [f(r["cpu_pct"]) for r in rr if f(r["cpu_pct"]) is not None]
        m = [f(r["mem_mb"]) for r in rr if f(r["mem_mb"]) is not None]
        print(f"  {n:34s} {fmt(st.mean(c) if c else None, 1):>6} / {fmt(p95(c), 1):>6}   {fmt(st.mean(m) if m else None):>6} / {fmt(max(m) if m else None):>6}")
        if not skill(n):
            for r in rr:
                t = r["time"]
                tot_mem[t] = tot_mem.get(t, 0.0) + (f(r["mem_mb"]) or 0.0)
                tot_cpu[t] = tot_cpu.get(t, 0.0) + (f(r["cpu_pct"]) or 0.0)
    if tot_mem:
        pib_mem[ph] = (min(tot_mem.values()), max(tot_mem.values()))
        pib_cpu[ph] = sorted(tot_cpu.values())
        print(f"pib's containers together (not the Skill Lab): memory {pib_mem[ph][0]:.0f}-{pib_mem[ph][1]:.0f} MB, "
              f"CPU p95 {p95(pib_cpu[ph]):.0f} % of one core")
print("\n== suggested limits for config/skill_lab.yaml (pib_guard)")
if pib_mem:
    lo = min(v[0] for v in pib_mem.values())
    hi = max(v[1] for v in pib_mem.values())
    reserve = max(1.0, (hi - lo) / 1024 + 0.5)
    print(f"ram_reserve_gb: {reserve:.1f}   (pib's containers grew from {lo:.0f} to {hi:.0f} MB across the phases, plus 0.5 GB)")
else:
    print("ram_reserve_gb: 1.5   (no container readings: keep the default)")
cores = None
try:
    import os
    cores = os.cpu_count()
except Exception:
    pass
if pib_cpu and cores:
    idle = pib_cpu.get("idle")
    busy = [st.median(v) for k, v in pib_cpu.items() if k != "idle" and v]
    if idle and busy:
        lo, hi = p95(idle) / cores, min(busy) / cores
        cut = lo + 0.5 * max(0.0, hi - lo)
        print(f"pib_cpu_pause_pct: {cut:.0f}   (pib's containers: idle p95 {lo:.0f} %, the quietest busy phase's median "
              f"{hi:.0f} % of all {cores} cores; halfway)")
    else:
        print("pib_cpu_pause_pct: 50   (record an idle phase and at least one busy phase for a suggestion)")
else:
    print("pib_cpu_pause_pct: 50   (no container readings: keep the default)")
PY
}

case "${1:-}" in
  -h|--help) sed -n '2,20p' "$0"; exit 0 ;;
  --summary) summary; exit 0 ;;
esac

PHASE="${1:-idle}"
SECONDS_TOTAL="${2:-600}"
INTERVAL="${3:-5}"
mkdir -p "$OUT_DIR"
[ -f "$CSV" ] || echo "$HEADER" > "$CSV"

cpu_ticks() { awk '/^cpu /{b=$2+$3+$4+$7+$8+$9; t=b+$5+$6; print b, t}' /proc/stat; }
psi() {  # file kind field -> value (avg10)
  [ -r "$1" ] || { echo ""; return; }
  awk -v k="$2" '$1==k { for (i=2;i<=NF;i++) if ($i ~ /^avg10=/) { sub("avg10=","",$i); print $i } }' "$1"
}
temp_c() {
  if [ -r /sys/class/thermal/thermal_zone0/temp ]; then awk '{printf "%.1f", $1/1000}' /sys/class/thermal/thermal_zone0/temp
  elif command -v vcgencmd >/dev/null 2>&1; then vcgencmd measure_temp 2>/dev/null | sed -E "s/temp=([0-9.]+).*/\1/"
  else echo ""; fi
}
throttled() {
  if command -v vcgencmd >/dev/null 2>&1; then vcgencmd get_throttled 2>/dev/null | sed 's/throttled=//'
  elif [ -r /sys/devices/platform/soc/soc:firmware/get_throttled ]; then printf "0x%x" "$(cat /sys/devices/platform/soc/soc:firmware/get_throttled)"
  else echo ""; fi
}
to_mb() {  # docker's "123.4MiB" / "1.2GiB" / "512KiB" / "1.1GB" -> MB
  awk -v v="$1" 'BEGIN { n=v; sub(/[A-Za-z]+$/,"",n); u=v; sub(/^[0-9.]+/,"",u);
    f=1; if (u ~ /^G/) f=1024; else if (u ~ /^K|^k/) f=1/1024; else if (u ~ /^B$/) f=1/1048576; printf "%.1f", n*f }'
}

echo "pib load probe: phase '$PHASE', $SECONDS_TOTAL s every $INTERVAL s -> $CSV"
end=$(( $(date +%s) + SECONDS_TOTAL ))
read -r b0 t0 <<<"$(cpu_ticks)"
n=0
while [ "$(date +%s)" -lt "$end" ]; do
  sleep "$INTERVAL"
  now=$(date -Iseconds)
  read -r b1 t1 <<<"$(cpu_ticks)"
  cpu=$(awk -v b0="$b0" -v t0="$t0" -v b1="$b1" -v t1="$t1" 'BEGIN { d=t1-t0; if (d>0) printf "%.1f", 100*(b1-b0)/d; else print "" }')
  b0=$b1; t0=$t1
  read -r mtot mused mavail <<<"$(free -m | awk '/^Mem:/{print $2, $3, $7}')"
  sused=$(free -m | awk '/^Swap:/{print $3}')
  load1=$(cut -d' ' -f1 /proc/loadavg)
  echo "$now,$PHASE,host,host,$cpu,,$mtot,$mused,$mavail,$sused,$(psi /proc/pressure/cpu some),$(psi /proc/pressure/memory some),$(psi /proc/pressure/memory full),$load1,$(temp_c),$(throttled)" >> "$CSV"
  if command -v docker >/dev/null 2>&1; then
    docker stats --no-stream --format '{{.Name}};{{.CPUPerc}};{{.MemUsage}}' 2>/dev/null | while IFS=';' read -r name cpup memu; do
      echo "$now,$PHASE,container,$name,${cpup%\%},$(to_mb "${memu%% /*}"),,,,,,,,,," >> "$CSV"
    done
  fi
  n=$((n + 1))
  printf "\r%d samples, %d s left   " "$n" $(( end - $(date +%s) ))
done
echo
echo "done: $n samples of phase '$PHASE'. Next phase, or: $0 --summary"
