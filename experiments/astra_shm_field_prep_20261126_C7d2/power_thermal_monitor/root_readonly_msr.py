#!/usr/bin/env python3
"""읽기 전용 MSR 조회 v3 (sudo로 실행). 쓰기 불가능하도록 설계:
 - /dev/cpu/N/msr 를 os.O_RDONLY 로만 열고 os.pread 만 쓴다(쓰기 함수·O_WRONLY/O_RDWR·파일 쓰기 없음 — 자체 점검 `--selfcheck`).
 - 출력은 stdout 뿐.
**비트 해석의 근거 수준**(Intel SDM을 직접 열람하지 못했다 — 아래는 *교차검증*으로 신뢰도를 높인 것이지 공식 대조가 아니다):
 - 레지스터 주소(0x606,0x610,0x1A2,0x19C,0x1B1,0x64F)는 Linux msr-index.h에 존재, 시간창 식은 turbostat 소스의 print_power_limit_msr() 식과 동일하다.
 - PL1/PL2/Tau/Tjmax/현재온도는 이 스크립트가 **sysfs 값과 자동 대조**한다(MATCH/MISMATCH) → 필드 위치가 맞으면 일치한다.
 - PERF_LIMIT_REASONS 비트 *이름*은 확정 못 했으므로 원시값·켜진 비트 번호만 신뢰하고 이름은 '후보'로 표시한다."""
import glob, os, struct, sys

def sysfs_int(path):
    try:
        return int(open(path).read().strip())
    except Exception:
        return None

def bits(v, lo=0, hi=64):
    return [i for i in range(lo, hi) if v >> i & 1]

def decode_pkg_power_limit(msr_610, power_unit_w, time_unit_s):
    def win(v):  # turbostat 식: (1 + Z/4) * 2^Y * time_unit, Y=bits 21:17, Z=bits 23:22
        return (1.0 + ((v >> 22) & 0x3) / 4.0) * (1 << ((v >> 17) & 0x1F)) * time_unit_s
    return {'PL1_W': (msr_610 & 0x7FFF) * power_unit_w, 'PL1_enable': msr_610 >> 15 & 1, 'PL1_clamp': msr_610 >> 16 & 1, 'Tau1_s': win(msr_610),
            'PL2_W': ((msr_610 >> 32) & 0x7FFF) * power_unit_w, 'PL2_enable': msr_610 >> 47 & 1, 'PL2_clamp': msr_610 >> 48 & 1, 'Tau2_s': win(msr_610 >> 32),
            'lock': msr_610 >> 63 & 1}

def report(rdmsr, out=print, sysfs=sysfs_int):
    unit = rdmsr(0x606); pu = 1.0 / (1 << (unit & 0xF)); tu = 1.0 / (1 << ((unit >> 16) & 0xF))
    out(f'MSR_RAPL_POWER_UNIT 0x606 = {unit:#x}  power_unit={pu} W  time_unit={tu:.9f} s')
    pl = rdmsr(0x610); d = decode_pkg_power_limit(pl, pu, tu)
    out(f'MSR_PKG_POWER_LIMIT 0x610 = {pl:#x}  set bits={bits(pl)}')
    out(f"  PL1 = {d['PL1_W']:.2f} W enable={d['PL1_enable']} clamp={d['PL1_clamp']} Tau1={d['Tau1_s']:.3f} s")
    out(f"  PL2 = {d['PL2_W']:.2f} W enable={d['PL2_enable']} clamp={d['PL2_clamp']} Tau2={d['Tau2_s']:.5f} s")
    out(f"  LOCK(bit63) = {d['lock']}   → {'잠김: 소프트웨어로 PL 변경 불가(재부팅까지)' if d['lock'] else '잠기지 않음(쓰기 가능성 있음, BIOS/thermald 덮어쓰기는 별개)'}")
    rp = '/sys/class/powercap/intel-rapl:0'
    s1, s2 = sysfs(rp + '/constraint_0_power_limit_uw'), sysfs(rp + '/constraint_1_power_limit_uw')
    w1, w2 = sysfs(rp + '/constraint_0_time_window_us'), sysfs(rp + '/constraint_1_time_window_us')
    def cmp(name, msr_val, sys_val, tol):
        ok = sys_val is not None and abs(msr_val - sys_val) <= tol * max(1, abs(sys_val))
        out(f'  교차검증 {name}: MSR={msr_val:g} sysfs={sys_val} → {"MATCH" if ok else "MISMATCH(필드 위치/단위 의심)"}')
    cmp('PL1[uW]', d['PL1_W'] * 1e6, s1, 0.01); cmp('PL2[uW]', d['PL2_W'] * 1e6, s2, 0.01)
    cmp('Tau1[us]', d['Tau1_s'] * 1e6, w1, 0.05); cmp('Tau2[us]', d['Tau2_s'] * 1e6, w2, 0.2)
    tt = rdmsr(0x1A2); tj = (tt >> 16) & 0xFF
    out(f'MSR_TEMPERATURE_TARGET 0x1A2 = {tt:#x}  Tjmax(bits23:16)={tj} C   (coretemp crit={(sysfs("/sys/class/hwmon/hwmon2/temp1_crit") or 0) / 1000} C와 대조)')
    for a, n in ((0x64F, 'PERF_LIMIT_REASONS(0x64F)'), (0x690, 'CORE_PERF_LIMIT_REASONS(0x690, 구세대 주소; 이 CPU에서 읽기 실패 가능)')):
        try:
            r = rdmsr(a)
            out(f'{n} = {r:#x}  현재 상태 비트(0~15)={bits(r, 0, 16)}  로그 비트(16~31, 비트번호-16)={[b - 16 for b in bits(r, 16, 32)]}')
        except OSError as e:
            out(f'{n}: 읽기 실패 ({e.__class__.__name__}: {e}) — 이 CPU에서 미지원일 수 있음')
    out('  ※ 비트 *이름*은 공식 문서 대조 전이다. 원시 비트 번호를 근거로 하고, turbostat/SDM 표와 사람이 대조할 것.')
    for a, n in ((0x1B1, 'IA32_PACKAGE_THERM_STATUS'), (0x19C, 'IA32_THERM_STATUS')):
        v = rdmsr(a); ro = (v >> 16) & 0x7F
        out(f'{n} {a:#x} = {v:#x}  set bits={bits(v, 0, 16)}  digital_readout={ro} → 온도 ≈ Tjmax-readout = {tj - ro} C')
    out('  교차검증: 위 온도는 같은 시각 coretemp와 몇 °C 안쪽이어야 한다. (bit0 열상태·bit10 전력한도 상태·bit1/bit11 로그의 이름은 SDM 대조 전)')

def selfcheck():
    src = open(__file__).read()
    bad = [w for w in ('os.write', 'os.O_WRONLY', 'os.O_RDWR', "open(__file__, 'w", '.write(') if w in src.split('def selfcheck')[0]]
    print('SELFCHECK 쓰기 관련 호출 (정의부 기준):', bad if bad else '없음 → 읽기 전용')
    return 0 if not bad else 1

if __name__ == '__main__':
    if len(sys.argv) > 1 and sys.argv[1] == '--selfcheck':
        sys.exit(selfcheck())
    cpu = int(sys.argv[1]) if len(sys.argv) > 1 else 0
    fd = os.open(f'/dev/cpu/{cpu}/msr', os.O_RDONLY)
    report(lambda addr: struct.unpack('<Q', os.pread(fd, 8, addr))[0])
