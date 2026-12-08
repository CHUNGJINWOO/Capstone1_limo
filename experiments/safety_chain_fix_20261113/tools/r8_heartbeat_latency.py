"""r8_heartbeat_latency.py - challenge -> heartbeat latency from a rosbag of tools/gate_r8_integration.py (both topics recorded; same host monotonic clock).
latency = heartbeat.sent_mono_ns - challenge.issued_mono_ns (Agent processing + DDS one way); also the gap between consecutive accepted-candidate heartbeats.
usage: python3 tools/r8_heartbeat_latency.py <bag dir> [<bag dir> ...]"""
import json, sys
import rosbag2_py
from rclpy.serialization import deserialize_message
from std_msgs.msg import String
def pct(v, p): v = sorted(v); return v[min(len(v) - 1, int(p / 100 * len(v)))] if v else None
allv = []; allg = []
for bag in sys.argv[1:]:
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
    iss = {}; hb = []
    while r.has_next():
        t, data, _ = r.read_next()
        if t == '/stall_detector/supervisor_challenge':
            d = json.loads(deserialize_message(data, String).data); iss[d['nonce']] = d['issued_mono_ns']
        elif t == '/stall_detector/supervisor_heartbeat':
            d = json.loads(deserialize_message(data, String).data); hb.append(d)
    lat = [(h['sent_mono_ns'] - iss[h['nonce']]) / 1e6 for h in hb if h.get('nonce') in iss and 'sent_mono_ns' in h and h['sent_mono_ns'] >= iss[h['nonce']]]
    sent = sorted(h['sent_mono_ns'] for h in hb if 'sent_mono_ns' in h and h.get('nonce') in iss)
    gaps = [(b - a_) / 1e6 for a_, b in zip(sent, sent[1:]) if (b - a_) < 1.5e9]   # exclude intentional outages
    allv += lat; allg += gaps
    print(bag, 'n=%d lat_ms p50=%.2f p99=%.2f max=%.2f | gap_ms p50=%.1f p99=%.1f max=%.1f' % (len(lat), pct(lat, 50), pct(lat, 99), max(lat), pct(gaps, 50), pct(gaps, 99), max(gaps)))
print('ALL n=%d lat_ms p50=%.2f p99=%.2f p99.9=%.2f max=%.2f | gap_ms p99=%.1f max=%.1f' % (len(allv), pct(allv, 50), pct(allv, 99), pct(allv, 99.9), max(allv), pct(allg, 99), max(allg)))
