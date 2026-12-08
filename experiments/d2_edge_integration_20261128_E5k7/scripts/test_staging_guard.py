"""D2 staging 관문 단위 시험(ROS 없음). 같은 가짜 시간으로 세대·backlog·시계·CameraInfo·LDC1·TF 규칙을 결정론적으로 확인."""
import struct, sys, zlib
from pathlib import Path
sys.path.insert(0, str(Path(__file__).resolve().parent))
from d2_staging_guard import Config, LDC_HDR, StagingGuard
R = []
def check(n, ok, d=''): R.append(bool(ok)); print(f"[{'PASS' if ok else 'FAIL'}] {n} {d}")
def ldc(codec=6, w=640, h=400, raw=512000, payload=b'x' * 100, reserved=0, bad_crc=False):
    pre = struct.pack('<4sBBBBIIIIIII', b'LDC1', 1, codec, 0, 0, w, h, w * 2, raw, len(payload), 0, reserved)   # 36 B (헤더 CRC 대상)
    crc = (zlib.crc32(pre) & 0xffffffff) ^ (1 if bad_crc else 0)
    return pre + struct.pack('<I', crc) + payload
g = StagingGuard(Config(assume_synced=True)); t = 100.0; ns = 10**12
check('no_heartbeat_blocks', g.accept('scan', t, ns) == 'NO_HEARTBEAT')
g.on_heartbeat(t, ns, 111, 0); check('first_epoch_started', g.epoch == 1 and g.session_json()['connected'] and g.session_json()['boot_id'] == '111')
check('backlog_hold_after_epoch_start', g.accept('scan', t + 0.5, ns + 5 * 10**8) == 'RECONNECT_BACKLOG_HOLD')
check('accept_after_hold', g.accept('scan', t + 1.2, ns + 12 * 10**8) is None)
check('non_monotonic_rejected', g.accept('scan', t + 1.3, ns + 12 * 10**8) == 'NON_MONOTONIC')
check('pre_epoch_stamp_rejected', g.accept('odom', t + 1.3, ns - 1) == 'PRE_EPOCH')
for i in range(15): t += 0.1; g.on_heartbeat(t, ns + int((t - 100) * 1e9), 111, 3)    # 정상 하트비트 20 Hz 대역(0.1 s 간격) 1.5 s
check('same_boot_no_new_epoch', g.epoch == 1)
t += 2.0; g.on_heartbeat(t, ns + int((t - 100) * 1e9), 111, 3)    # 하트비트 2 s 공백 후 복구
check('link_gap_starts_new_epoch', g.epoch == 2 and g.since_ns == ns + int((t - 100) * 1e9))
check('old_epoch_backlog_dropped', g.accept('scan', t + 0.1, ns + 20 * 10**8) in ('RECONNECT_BACKLOG_HOLD', 'PRE_EPOCH'))
t += 0.2; g.on_heartbeat(t, ns + int((t - 100) * 1e9), 222, 0)    # Edge 재부팅
check('boot_change_starts_new_epoch', g.epoch == 3 and g.session_json()['boot_id'] == '222')
check('motion_authority_never_restored', g.status()['motion_authority'] == 'NONE')
check('heartbeat_lost_disconnects', g.heartbeat_lost(t + 5) and not g.connected)
# 시계 근거 없음 → 차단
g2 = StagingGuard(); g2.on_heartbeat(0.0, 10**12, 1, 0); check('unknown_clock_blocks_connected', not g2.session_json()['connected'] and g2.status()['clock_basis'] == 'UNKNOWN')
g2.clock_offset_ns = 1000; g2.on_heartbeat(0.1, 10**12, 1, 0); check('known_clock_offset_allows', g2.session_json()['connected'])
# CameraInfo 지문
g3 = StagingGuard(Config(assume_synced=True)); g3.on_heartbeat(0, 10**12, 1, 0); fp = ('cam', 640, 400, (), (476.4,) * 9, (1,) * 9, (476.4,) * 12, (0, 0, 0, 0, False), (1, 1))
check('camera_info_fixed_first', g3.check_camera_info(fp) is None and g3.check_camera_info(fp) is None)
check('camera_info_change_blocks', g3.check_camera_info(fp[:4] + ((477.0,) * 9,) + fp[5:]) == 'CAMERA_INFO_CHANGED' and g3.accept('depth', 5.0, 2 * 10**12) == 'CAMERA_INFO_CHANGED' and not g3.session_json()['connected'])
# LDC1 헤더
g4 = StagingGuard(Config(assume_synced=True))
check('ldc_valid', g4.check_ldc_header(ldc()) is None)
check('ldc_bad_magic', g4.check_ldc_header(b'XXXX' + ldc()[4:]) == 'LDC_MAGIC_VERSION')
check('ldc_wrong_size', g4.check_ldc_header(ldc(w=320)) == 'LDC_SIZE_NOT_PROFILE')
check('ldc_codec_not_allowed', g4.check_ldc_header(ldc(codec=4)) == 'LDC_CODEC_NOT_ALLOWED')
check('ldc_length_mismatch', g4.check_ldc_header(ldc() + b'extra') == 'LDC_LENGTH_MISMATCH')
check('ldc_header_crc', g4.check_ldc_header(ldc(bad_crc=True)) == 'LDC_HEADER_CRC')
check('ldc_short', g4.check_ldc_header(b'LDC1') == 'LDC_SHORT')
# TF
check('tf_only_odom_base', g4.tf_allowed('odom', 'base_footprint', False) and not g4.tf_allowed('map', 'odom', False) and not g4.tf_allowed('base_link', 'wheel', False) and g4.tf_allowed('base_link', 'laser_link', True))
print('ALL_PASS' if all(R) else 'SOME_FAIL', sum(R), '/', len(R)); sys.exit(0 if all(R) else 1)
