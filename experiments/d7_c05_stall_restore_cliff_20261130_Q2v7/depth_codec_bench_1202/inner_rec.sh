#!/usr/bin/env bash
# run_isolated.sh 안에서: <out> <frames> <kind> <seconds> (마지막 run_dir 인자는 무시)
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"
setsid env --default-signal=INT,TERM ros2 bag record -s sqlite3 -o "$1/bag_$3" /bench/depth > "$1/rec_$3.log" 2>&1 & R=$!
sleep 4
cpu() { awk '{print $14+$15}' /proc/$R/stat; }
a=$(cpu); t0=$(date +%s.%N)
python3 -s -B "$HERE/pub_frames.py" "$3" "$2" "$4"
b=$(cpu); t1=$(date +%s.%N)
kill -INT -- -$R; for i in $(seq 1 60); do kill -0 $R 2>/dev/null || break; sleep 0.25; done
python3 -I - "$1" "$3" "$a" "$b" "$t0" "$t1" "$(getconf CLK_TCK)" <<'PY'
import sys,glob,sqlite3,os
out,kind,a,b,t0,t1,hz=sys.argv[1:]
db=glob.glob('%s/bag_%s/*.db3'%(out,kind))[0]
n=sqlite3.connect(db).execute('select count(*) from messages').fetchone()[0]
cpu=(float(b)-float(a))/float(hz); wall=float(t1)-float(t0)
print('REC %s messages %d bag %.1f MB recorder_cpu %.2f s over %.1f s = %.1f %% of one core, write %.1f MB/s'%(kind,n,os.path.getsize(db)/1e6,cpu,wall,100*cpu/wall,os.path.getsize(db)/1e6/wall))
PY
