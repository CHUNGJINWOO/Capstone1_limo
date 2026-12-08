#!/usr/bin/env bash
# 재생 한 번을 수행하고, 재생한 바이트 그대로의 프레임이 Edge 쪽 인터페이스에 **실제로 도착했는지** 함께 센다.
# 왜: '보냈다'만으로는 무반응이 거부의 결과인지 미도달의 결과인지 구분할 수 없다. 사용(Edge ns에서): replay_run.sh <NetC pid> <캡처> <임시 폴더> <결과 JSON>
set -eo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"; NETC="$1"; CAP="$2"; TMP="$3"; OUT="$4"; RX="$TMP/rx_$(basename "$OUT" .json).bin"
python3 -s -u "$HERE/capture_full.py" veth_e 10.77.0.2 "$RX" > /dev/null & P=$!
sleep 0.4
nsenter -t "$NETC" -n --preserve-credentials timeout 30 python3 -s "$HERE/replay_send.py" veth_c "$CAP" "$OUT.sent"
sleep 0.4; kill -INT $P; wait $P || true
python3 -I - "$CAP" "$RX" "$OUT.sent" "$OUT" <<'PY'
import json, struct, sys
def frames(p):
    with open(p, 'rb') as f:
        while True:
            h = f.read(12)
            if len(h) < 12:
                return
            yield f.read(struct.unpack('<IQ', h)[0])
sent = set(frames(sys.argv[1]))
r = json.load(open(sys.argv[3]))
r['delivered_identical'] = sum(d in sent for d in frames(sys.argv[2]))
json.dump(r, open(sys.argv[4], 'w'))
PY
rm -f "$OUT.sent" "$RX"
