#!/usr/bin/env bash
# 1 Hz 시스템 샘플러: 시각, loadavg, CPU 사용률(%), MemAvailable(kB), 온도(모든 thermal zone, m°C)
out="$1/system_1hz.csv"; echo "epoch,load1,cpu_pct,mem_avail_kb,temps_mC" > "$out"
read -r _ a b c d e f g _ < /proc/stat; pt=$((a+b+c+d+e+f+g)); pi=$d
while true; do
  sleep 1; read -r _ a b c d e f g _ < /proc/stat; t=$((a+b+c+d+e+f+g)); i=$d
  cpu=$(( (100*((t-pt)-(i-pi)))/((t-pt)>0?(t-pt):1) )); pt=$t; pi=$i
  temps=$(cat /sys/class/thermal/thermal_zone*/temp 2>/dev/null | paste -sd'|')
  echo "$(date +%s.%N),$(cut -d' ' -f1 /proc/loadavg),$cpu,$(awk '/MemAvailable/{print $2}' /proc/meminfo),$temps" >> "$out"
done
