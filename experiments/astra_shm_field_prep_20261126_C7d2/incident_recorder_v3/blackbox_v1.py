#!/usr/bin/env python3
"""로봇 로컬 블랙박스(시험 run 폴더에만 기록). Astra 기동 *전에* 시작해 갑작스러운 정지에도 직전 기록이 남게 한다.
 - 0.2 s 마다 빠른 계층 상태(remote_sampler_v3.Fast)를 blackbox.jsonl 에 쓰고 줄마다 flush+fsync
 - launch.log 의 새 줄에서 Astra 초기화 단계를 찾아 stage 이벤트로 기록(처음 한 번씩; node_loaded·error_line 은 매번)
 - run 폴더의 중요 로그(launch.log, kernel_live.log, guard.jsonl, roslog …)가 늘어나면 fsync(읽기 전용 fd) — 페이지 캐시에만
   남아 0바이트로 유실되는 것을 줄인다. 새 파일은 부모 폴더도 fsync.
 - USB 과전류 카운터가 시작값보다 늘면 usb_oc_alert.txt 를 쓰고 fsync(runner 가 보고 중단).
센서·ROS·USB 장치에 명령을 보내지 않는다. 사용: blackbox_v1.py <run_dir> [주기=0.2]  (SIGTERM/INT 로 정상 종료)."""
import glob, json, os, signal, sys, time
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import remote_sampler_v3 as S

STAGES = [('container_process_started', ('component_container', 'process started')), ('lib_load', ('Load Library:', 'libastra_camera')),
          ('instantiate', ('Instantiate class', 'OBCameraNodeFactory')), ('device_connected', ('onDeviceConnected',)),
          ('wait_device_ready', ('Waiting for device to be ready',)), ('open_device_start', ('Trying to open device',)),
          ('device_opened', ('Device connected', 'serial number')), ('starting_device', ('starting device',)),
          ('set_depth_mode', ('set depth video mode',)), ('depth_stream_started', ('SENSOR_DEPTH is started',)),
          ('all_devices_connected', ('All devices connected',)), ('xyz_instantiate', ('Instantiate class', 'PointCloudXyz')),
          ('node_loaded', ('Loaded node',)), ('error_line', ('[ERROR]',)), ('error_line', ('[FATAL]',))]
REPEAT = {'node_loaded', 'error_line'}
WATCH = ['launch.log', 'kernel_live.log', 'guard.jsonl', 'guard.log', 'guard_abort.txt', 'abort.txt', 'bag_record.log', 'filter_env.txt',
         'start_time.txt', 'baseline.txt', 'process_maps.txt', 'process_env.txt', 'power_condition.txt', 'launch.pid', 'cleanup.log', 'sampler.log']


def fsync_path(path):
    fd = os.open(path, os.O_RDONLY)
    try:
        os.fsync(fd)
    finally:
        os.close(fd)


def main():
    run = sys.argv[1]; period = float(sys.argv[2]) if len(sys.argv) > 2 else 0.2
    stop = []
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1)); signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    signal.signal(signal.SIGHUP, signal.SIG_IGN)
    out = open(os.path.join(run, 'blackbox.jsonl'), 'a')

    def log(o):
        out.write(json.dumps(o, ensure_ascii=False) + '\n'); out.flush(); os.fsync(out.fileno())

    fast = S.Fast(); rec, _, keys = fast.read(); oc0 = keys['overcurrent']['total']
    log({'event': 'blackbox_start', 'period_s': period, 'state': keys, 't_wall': rec['t_wall'], 'uptime_s': rec['uptime_s']})
    fsync_path(run)
    seen_stage, synced, launch_off, launch_buf, alerted, astra_seen, n = set(), {}, 0, b'', False, bool(rec['astra']['astra_depth']), 0
    last = time.monotonic(); final = False
    while True:
        if stop:
            final = True
        else:
            time.sleep(max(0.0, period - (time.monotonic() - last)))
        gap = time.monotonic() - last; last = time.monotonic()
        rec, changes, keys = fast.read()
        for c in changes:
            log(c)
        n += 1; log(dict(rec, event='fast', gap_s=round(gap, 3), n=n))
        present = bool(rec['astra']['astra_depth'])
        if astra_seen and not present:
            log({'event': 'astra_usb_lost', 't_wall': rec['t_wall'], 'uptime_s': rec['uptime_s']})
        astra_seen = present
        if rec['oc_total'] > oc0 and not alerted:
            alerted = True
            with open(os.path.join(run, 'usb_oc_alert.txt'), 'w') as f:
                f.write(json.dumps(keys['overcurrent']) + '\n'); f.flush(); os.fsync(f.fileno())
            log({'event': 'usb_overcurrent_increase', 'start_total': oc0, 'now': keys['overcurrent'], 'uptime_s': rec['uptime_s']})
        lp = os.path.join(run, 'launch.log')
        if os.path.exists(lp) and os.path.getsize(lp) > launch_off:
            with open(lp, 'rb') as f:
                f.seek(launch_off); data = f.read()
            launch_off += len(data); parts = (launch_buf + data).split(b'\n'); launch_buf = parts.pop()
            for raw in parts:
                line = raw.decode(errors='replace')
                for name, need in STAGES:
                    if all(x in line for x in need) and (name in REPEAT or name not in seen_stage):
                        seen_stage.add(name)
                        log({'event': 'stage', 'stage': name, 't_wall': rec['t_wall'], 'uptime_s': rec['uptime_s'], 'line': line[-240:]})
        for path in [os.path.join(run, x) for x in WATCH] + glob.glob(run + '/roslog/**/*.log', recursive=True):
            try:
                st = os.stat(path)
                key = (st.st_size, st.st_mtime_ns)
                if synced.get(path) == key:
                    continue
                fsync_path(path)
                if path not in synced:
                    fsync_path(os.path.dirname(path))
                    log({'event': 'watch_new', 'file': os.path.relpath(path, run), 'uptime_s': rec['uptime_s']})
                synced[path] = key
            except OSError as e:
                if not isinstance(e, FileNotFoundError):
                    log({'event': 'fsync_error', 'file': os.path.relpath(path, run), 'error': str(e)})
        if final:
            break
    log({'event': 'blackbox_stop', 'records': n, 'stages': sorted(seen_stage), 'oc_start': oc0, 'oc_end': rec['oc_total'], 't_wall': time.time()})


if __name__ == '__main__':
    main()
