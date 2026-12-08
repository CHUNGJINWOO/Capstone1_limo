#!/usr/bin/env python3
"""[격리] 시연 서버를 띄우고 헤드리스 Chrome(샌드박스 켠 상태)으로 데스크톱·모바일 화면을 검사한다. 실제 휴대폰 시험이 아니다.

사용: /usr/bin/python3 -B verify_browser.py <새 실행 이름>
결과: ../runs/<이름>/browser.json (Git 대상, 토큰 없음), 화면은 local_data/d30_web_visitor_20261204/<이름>/screens/ (비공개 지도 포함, Git 제외)
"""
import base64
import ctypes
import io
import json
import signal
import subprocess
import sys
import tempfile
import time
import traceback
from pathlib import Path
from urllib.request import urlopen

import websocket
from PIL import Image

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
ROOT = EXP.parents[2]                                      # [integ2] 사본 깊이에 맞춤
NAME = sys.argv[1]
RUN = EXP / 'runs' / NAME
DATA = ROOT / 'local_data/d29_integ2_1204' / NAME
PORT, GW = 18660, 18661
OP, VIS = f'http://127.0.0.1:{PORT}', f'http://127.0.0.1:{GW}'
PRIVATE = ('c_b1', 'h_b1', 'c_roof', 'h_roof')
results, errors = [], []


def check(name, ok, detail=''):
    results.append(dict(check=name, ok=bool(ok), detail=str(detail)[:400]))
    print('PASS' if ok else 'FAIL', name, str(detail)[:200], flush=True)


class Browser:
    def __init__(self, folder):
        self.proc = subprocess.Popen(['/usr/bin/google-chrome', '--headless=new', '--use-angle=swiftshader', '--enable-unsafe-swiftshader',
                                      '--remote-debugging-port=0', f'--user-data-dir={folder}', 'about:blank'],
                                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        portfile = Path(folder) / 'DevToolsActivePort'
        self.wait_for(portfile.exists)
        time.sleep(0.3)
        port = portfile.read_text().splitlines()[0]
        with urlopen(f'http://127.0.0.1:{port}/json/list') as r:
            page = next(t for t in json.load(r) if t['type'] == 'page')
        self.ws = websocket.create_connection(page['webSocketDebuggerUrl'], suppress_origin=True, timeout=30)
        self.n = 0
        self.call('Runtime.enable')
        self.call('Page.enable')

    @staticmethod
    def wait_for(fn, timeout=20, what=''):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            value = fn()
            if value:
                return value
            time.sleep(0.2)
        raise RuntimeError('timeout ' + what)

    def call(self, method, **params):
        self.n += 1
        self.ws.send(json.dumps(dict(id=self.n, method=method, params=params)))
        while True:
            out = json.loads(self.ws.recv())
            if out.get('method') == 'Runtime.exceptionThrown':
                d = out['params']['exceptionDetails']
                errors.append(d.get('exception', {}).get('description', d.get('text', ''))[:300])
            if out.get('method') == 'Page.javascriptDialogOpening':
                self.n += 1
                self.ws.send(json.dumps(dict(id=self.n, method='Page.handleJavaScriptDialog', params={'accept': True})))
                continue
            if out.get('id') == self.n:
                if 'error' in out:
                    raise RuntimeError(f"{method}: {out['error']}")
                return out.get('result', {})

    def js(self, expr):
        r = self.call('Runtime.evaluate', expression=expr, returnByValue=True, awaitPromise=True)
        if 'exceptionDetails' in r:
            raise RuntimeError(r['exceptionDetails'].get('exception', {}).get('description', 'js error')[:300])
        return r['result'].get('value')

    def until(self, expr, timeout=20):
        return self.wait_for(lambda: self.js(expr), timeout, expr[:80])

    def view(self, w, h, mobile):
        self.call('Emulation.setDeviceMetricsOverride', width=w, height=h, deviceScaleFactor=2 if mobile else 1, mobile=mobile)
        self.call('Emulation.setTouchEmulationEnabled', enabled=mobile)

    def go(self, url):
        self.call('Page.navigate', url=url)
        time.sleep(0.5)
        self.until("document.readyState==='complete'")

    def rect(self, selector):
        return self.js(f"(()=>{{const e=document.querySelector({json.dumps(selector)});if(!e)return null;e.scrollIntoView({{block:'center'}});"
                       "const r=e.getBoundingClientRect();return {x:r.x,y:r.y,w:r.width,h:r.height,sx:scrollX,sy:scrollY}})()")

    def click(self, selector):
        r = self.rect(selector)
        x, y = r['x'] + r['w'] / 2, r['y'] + r['h'] / 2
        for kind in ('mousePressed', 'mouseReleased'):
            self.call('Input.dispatchMouseEvent', type=kind, x=x, y=y, button='left', clickCount=1)

    def png(self, **kw):
        return base64.b64decode(self.call('Page.captureScreenshot', format='png', **kw)['data'])

    def shot(self, name):
        (DATA / 'screens' / f'{name}.png').write_bytes(self.png())

    def close(self):
        try:
            self.ws.close()
        finally:
            self.proc.terminate()
            self.proc.wait(10)


def qr_decode(png):
    """화면에 그려진 QR 영역의 픽셀을 시스템 libzbar 로 읽는다(휴대폰 카메라 시험은 아님)."""
    im = Image.open(io.BytesIO(png)).convert('L')
    pad = Image.new('L', (im.width + 80, im.height + 80), 255)
    pad.paste(im, (40, 40))
    z = ctypes.CDLL('libzbar.so.0')
    P, I, U = ctypes.c_void_p, ctypes.c_int, ctypes.c_uint
    for name, res, args in [('zbar_image_scanner_create', P, []), ('zbar_image_create', P, []), ('zbar_image_set_format', None, [P, U]),
                            ('zbar_image_set_size', None, [P, U, U]), ('zbar_image_set_data', None, [P, P, ctypes.c_ulong, P]),
                            ('zbar_scan_image', I, [P, P]), ('zbar_image_first_symbol', P, [P]), ('zbar_symbol_get_data', P, [P]),
                            ('zbar_symbol_get_data_length', U, [P])]:
        fn = getattr(z, name)
        fn.restype, fn.argtypes = res, args
    scanner, image = z.zbar_image_scanner_create(), z.zbar_image_create()
    raw = ctypes.create_string_buffer(pad.tobytes())
    z.zbar_image_set_format(image, 0x30303859)
    z.zbar_image_set_size(image, pad.width, pad.height)
    z.zbar_image_set_data(image, raw, pad.width * pad.height, None)
    if z.zbar_scan_image(scanner, image) < 1:
        return ''
    sym = z.zbar_image_first_symbol(image)
    return ctypes.string_at(z.zbar_symbol_get_data(sym), z.zbar_symbol_get_data_length(sym)).decode()


OVERLAP_JS = """(()=>{const out=[];for(const box of document.querySelectorAll('.workspace-status,.map-status-head')){
 if(!box.offsetParent)continue;
 const leaves=[...box.querySelectorAll('small,strong,span,button,select,summary')].filter(e=>e.offsetParent&&!e.closest('.global-status-popover')&&!e.querySelector('small,strong,span,button,select,summary')&&e.textContent.trim());
 const rs=leaves.map(e=>[e.textContent.trim().slice(0,30),e.getBoundingClientRect()]);
 for(let i=0;i<rs.length;i++)for(let j=i+1;j<rs.length;j++){const a=rs[i][1],b=rs[j][1];
  const w=Math.min(a.right,b.right)-Math.max(a.left,b.left),h=Math.min(a.bottom,b.bottom)-Math.max(a.top,b.top);
  if(w>2&&h>2)out.push(rs[i][0]+' × '+rs[j][0]);}}
 return {overlaps:out,overflow:document.documentElement.scrollWidth-window.innerWidth}})()"""


def status(b):
    return b.js("(()=>{const x=document.querySelector('#mapStatusBox');return {key:x.dataset.key,tone:x.dataset.tone,chip:document.querySelector('#mapStatusChip').textContent,"
                "info:(document.querySelector('#mapinfo')||{}).textContent||'',gate:document.querySelector('#statusGate').textContent,"
                "move:document.querySelector('#statusMovement').textContent,notes:document.querySelector('#mapStatusNotes').textContent}})()")


def scenario(b, name, key, timeout=20):
    (DATA / 'scenario').write_text(name)
    try:
        b.until(f"document.querySelector('#mapStatusBox').dataset.key==={json.dumps(key)}", timeout)
    except RuntimeError:
        pass
    time.sleep(1.5)
    return status(b)


def login(b):
    b.go(OP + '/')
    b.js("sessionStorage.setItem('fleet_token','demo-browser-admin')")     # 격리 시연 서버 전용 시험값
    b.go(OP + '/')
    b.until("document.querySelector('#mapRobot option[value=limo]')!==null")
    b.js("(()=>{const s=document.querySelector('#mapRobot');s.value='limo';s.dispatchEvent(new Event('change'))})()")


def desktop(b):
    b.view(1440, 900, False)
    login(b)
    s = scenario(b, 'mapping', 'mapping')
    check('D 맵핑 중 상태 구분', s['key'] == 'mapping' and s['tone'] == 'info', s)
    check('D 맵핑 중 버전불일치·미검증 경고 없음', '불일치' not in s['info'] + s['notes'] and '미검증' not in s['info'] + s['notes'], s)
    check('D Safety Gate 를 정상으로 표시하지 않음', 'NORMAL' not in s['gate'] and s['gate'].strip() != '', s['gate'] + ' / ' + s['move'])
    o = b.js(OVERLAP_JS)
    check('D 상태 문구 겹침·가로 넘침 없음', not o['overlaps'] and o['overflow'] <= 0, o)
    b.shot('desktop_mapping')
    for name, key, tone, shot in (('nav', 'nav', 'ok', 'desktop_nav_mock'), ('mismatch', 'nav_mismatch', 'bad', 'desktop_mismatch_mock'),
                                  ('gate', 'mapping', 'info', 'desktop_gate_fault'), ('offline', 'offline', 'bad', 'desktop_offline')):
        s = scenario(b, name, key, 30)
        extra = name != 'gate' or any(t in s['gate'] for t in ('FAULT', '차단', '고장'))
        check(f'D 시나리오 {name}', s['key'] == key and s['tone'] == tone and extra, s)
        b.shot(shot)
    scenario(b, 'mapping', 'mapping')
    # 전체화면(실제 마우스 입력) · 사이드바 접기
    b.click('#mapFullscreen')
    time.sleep(1)
    full = b.js("Boolean(document.fullscreenElement)||document.querySelector('.map-card.pseudo-fullscreen')!==null")
    check('D 지도 전체화면 켜기', full)
    b.shot('desktop_fullscreen')
    b.js("document.fullscreenElement?document.exitFullscreen():document.querySelector('#mapFullscreen').click()")
    time.sleep(0.8)
    check('D 지도 전체화면 끄기', not b.js("Boolean(document.fullscreenElement)||document.querySelector('.map-card.pseudo-fullscreen')!==null"))
    before = b.rect('#navTabs')['w']
    b.click('#navCollapse')
    time.sleep(0.8)
    after = b.rect('#navTabs')['w']
    check('D 사이드바 접기', after < before - 40, f'{before} -> {after}')
    o = b.js(OVERLAP_JS)
    check('D 사이드바 접은 뒤 겹침 없음', not o['overlaps'] and o['overflow'] <= 0, o)
    b.shot('desktop_sidebar_collapsed')
    b.click('#navCollapse')


def floors(b):
    """운영자 화면에서 20개 층의 3D·2D 를 실제로 열어 본다."""
    b.js("document.querySelector('#floorplanPanel').open=true")
    done, failed = [], []
    CATALOG = set(json.loads((DATA / 'data/floorplans/catalog.json').read_text())['floors'])
    for building in ('c', 'h', 'mc'):
        b.js(f"(()=>{{const s=document.querySelector('#mapBuilding');s.value='{building}';s.dispatchEvent(new Event('change'))}})()")
        b.until(f"[...document.querySelectorAll('#mapLevel option')].some(o=>o.value.startsWith('{building}_'))")
        time.sleep(0.5)
        for fid in [f for f in b.js("[...document.querySelectorAll('#mapLevel option')].map(o=>o.value)") if f in CATALOG and f.startswith(building + '_')]:
            try:
                b.js(f"(()=>{{const s=document.querySelector('#mapLevel');s.value='{fid}';s.dispatchEvent(new Event('change'))}})()")
                time.sleep(0.5)
                b.until("document.querySelector('#floorplanPanel select option[value=model3d]')!==null")
                b.js("(()=>{const v=document.querySelector('#floorplanPanel select');v.value='model3d';v.dispatchEvent(new Event('change'))})()")
                b.until("document.querySelector('#floorplanPanel .floorplan-3d-viewport canvas')!==null&&!document.querySelector('#floorplanPanel [role=status]').textContent.includes('불러오는')")
                text3d = b.js("document.querySelector('#floorplanPanel [role=status]').textContent")
                b.js("(()=>{const v=document.querySelector('#floorplanPanel select');v.value='display';v.dispatchEvent(new Event('change'))})()")
                b.until("!document.querySelector('#floorplanPanel canvas[aria-label]').hidden&&document.querySelector('#floorplanPanel canvas[aria-label]').width>10")
                done.append((fid, text3d[:40]))
                if fid == 'mc_f2':
                    b.js("document.querySelector('#floorplanPanel').scrollIntoView()")
                    b.shot('desktop_floor_mc_f2_2d')
            except RuntimeError as error:
                failed.append((fid, str(error)[:120]))
    h107 = b.js("""(async()=>{const wait=ms=>new Promise(r=>setTimeout(r,ms));const s=document.querySelector('#mapBuilding');s.value='h';s.dispatchEvent(new Event('change'));await wait(800);
      const l=document.querySelector('#mapLevel');if(![...l.options].some(o=>o.value==='h_107'))return null;l.value='h_107';l.dispatchEvent(new Event('change'));await wait(1200);
      return [...document.querySelectorAll('#mapVersionSelect option')].map(o=>o.textContent.slice(0,50))})()""")
    check('D H107 등록 지도 층 보존', h107 and len(h107) > 1, h107)
    check('D 20개 층 3D·2D 렌더링', len(done) == 20 and not failed, f'ok={len(done)} failed={failed} ids={[d[0] for d in done]}')
    for sel, value in (('#mapBuilding', 'mc'), ('#mapLevel', 'mc_f1')):      # H107 확인 뒤 3D 모델이 있는 층으로 돌아온다
        b.js(f"(()=>{{const s=document.querySelector('{sel}');s.value='{value}';s.dispatchEvent(new Event('change'))}})()")
        time.sleep(1)
    b.until("document.querySelector('#floorplanPanel select option[value=complex3d]')!==null")
    b.js("(()=>{const v=document.querySelector('#floorplanPanel select');v.value='complex3d';v.dispatchEvent(new Event('change'))})()")
    b.until("document.querySelector('#floorplanPanel [role=status]').textContent.includes('통합')&&document.querySelector('#floorplanPanel .floorplan-3d-viewport canvas')!==null")
    time.sleep(1)
    b.js("document.querySelector('#floorplanPanel .floorplan-3d-viewport').scrollIntoView({block:'center'})")
    time.sleep(0.5)
    b.shot('desktop_complex3d')
    check('D 통합 3D', True)
    b.js("document.querySelector('.campus-toggle')&&document.querySelector('.campus-toggle').click()")
    time.sleep(1.5)
    campus = b.js("document.querySelectorAll('[data-place]').length")
    check('D 캠퍼스 지도', campus > 3, campus)
    b.js("window.scrollTo(0,0)")
    b.shot('desktop_campus')


SCALE_JS = "document.querySelector('#mapScale').textContent"
PICK_JS = """(async()=>{const wait=ms=>new Promise(r=>setTimeout(r,ms));
      for(const bd of ['mc','h','c']){const s=document.querySelector('#mapBuilding');s.value=bd;s.dispatchEvent(new Event('change'));await wait(800);
       for(const o of [...document.querySelectorAll('#mapLevel option')].filter(o=>o.value.startsWith(bd+'_'))){const l=document.querySelector('#mapLevel');l.value=o.value;l.dispatchEvent(new Event('change'));await wait(900);
        const v=document.querySelector('#mapVersionSelect');const c=[...v.options].find(x=>x.value&&!/live|라이브/i.test(x.value+x.textContent));
        if(c){v.value=c.value;v.dispatchEvent(new Event('change'));await wait(1500);return o.value+' / '+c.textContent.slice(0,60)}}}return null})()"""


def saved_view(b):
    scenario(b, 'mapping', 'mapping')
    picked = b.js(PICK_JS)
    s = status(b)
    check('D 저장 지도 열람 구분', picked and s['key'] == 'saved', f'{picked} {s}')
    time.sleep(1)
    from_floors = b.js(SCALE_JS)                     # 앞 단계에서 캠퍼스·3D 패널이 열린 화면에서 전환한 값
    b.go(OP + '/')
    b.until("document.querySelector('#mapRobot option[value=limo]')!==null")
    b.js(PICK_JS)
    time.sleep(1.5)
    fresh = b.js(SCALE_JS)                           # 패널을 연 적이 없는 새 화면이 기준
    check('D 캠퍼스·3D 를 연 화면에서 전환: 축척 유지', from_floors == fresh, f'{from_floors} / 새 화면 {fresh}')
    b.go(OP + '/')
    b.until("document.querySelector('#mapRobot option[value=limo]')!==null")
    b.js("document.querySelector('.campus-toggle').click()")
    b.until("document.querySelectorAll('[data-place]').length>3")
    time.sleep(1)
    b.js(PICK_JS)
    time.sleep(1.5)
    opened = b.js(SCALE_JS)
    closed = b.js("document.querySelector('.campus-content').hidden")
    check('D 캠퍼스 패널에서 저장 지도 전환: 축척 유지', closed and opened == fresh, f'패널에서 전환 {opened} / 새 화면 {fresh} / 패널 접힘 {closed}')
    b.js("document.querySelector('.campus-toggle').click()")   # 저장 지도를 보는 중에 다시 열어도 점처럼 작아지지 않아야 한다
    time.sleep(1.5)
    squeezed = b.js(SCALE_JS)
    value = lambda text: float(text.split()[1])
    check('D 저장 지도 위에서 캠퍼스 패널 열기', value(squeezed) < value(fresh) * 2.5, f'패널 연 상태 {squeezed} / 기준 {fresh}')
    b.js("document.querySelector('.campus-toggle').click()")
    time.sleep(1.5)
    check('D 패널을 접으면 축척 복원', b.js(SCALE_JS) == fresh, f'{b.js(SCALE_JS)} / {fresh}')
    b.js("document.querySelector('#map').scrollIntoView({block:'center'})")
    time.sleep(0.5)
    b.shot('desktop_saved_view')


def qr(b):
    b.js("document.querySelector('[data-tab=control]').click()")
    b.until("document.querySelector('#guideAdminCard [data-gp=admin]:not(.hidden)')!==null", 25)
    check('QR 발급 화면이 온보드 프로파일에서도 보임', b.js("document.querySelector('#guideAdminCard').offsetParent!==null"), b.js("document.body.className"))
    count = "document.querySelectorAll('#guideAdminCard [data-gp=links] li').length"
    time.sleep(1.5)
    start = b.js(count)
    field = "document.querySelector('#guideAdminCard [data-gp=base]')"
    for bad in ('http://localhost:18661', 'http://127.0.0.1:18661'):
        b.js(f"{field}.value='{bad}'")
        b.js("document.querySelector('#guideAdminCard [data-gp=issue]').click()")
        time.sleep(1.2)
        msg = b.js("document.querySelector('#guideAdminCard [data-gp=result]').textContent")
        check(f'QR 루프백 주소 거부 {bad.split(":")[1][2:]}', 'QR을 만들지' in msg and b.js(count) == start and b.js("!document.querySelector('#guideAdminCard [data-gp=qr] svg')"), msg)
    b.js(f"{field}.value='http://qr-test.invalid:{GW}';document.querySelector('#guideAdminCard [data-gp=ttl]').value='1'")
    b.js("document.querySelector('#guideAdminCard [data-gp=issue]').click()")
    b.until("document.querySelector('#guideAdminCard [data-gp=qr] svg')!==null")
    time.sleep(1)
    panel = b.js("document.querySelector('#guideAdminCard [data-gp=qr]').textContent")
    check('QR 만료 시각·복사 버튼 표시', '만료' in panel and '링크 복사' in panel)
    r = b.rect('#guideAdminCard [data-gp=qr] svg')
    decoded = qr_decode(b.png(clip=dict(x=r['x'] + r['sx'], y=r['y'] + r['sy'], width=r['w'], height=r['h'], scale=2), captureBeyondViewport=True))
    shown = b.js("document.querySelector('#guideAdminCard [data-gp=url]').textContent")
    check('QR 화면 픽셀 디코딩 = 표시 주소(루프백 아님)', decoded == shown and decoded.startswith(f'http://qr-test.invalid:{GW}/visitor.html#t='), f'len={len(decoded)}')
    b.js("document.querySelector('#guideAdminCard').scrollIntoView()")
    b.shot('desktop_qr_panel')                      # 이 링크는 아래에서 폐기하고 서버 종료 때도 폐기한다
    b.click('#guideAdminCard [data-gp=copy]')
    time.sleep(0.8)
    check('QR 링크 복사 동작 응답', '복사' in b.js("document.querySelector('#guideAdminCard [data-gp=result]').textContent"))
    return decoded.replace(f'qr-test.invalid:{GW}', f'127.0.0.1:{GW}'), b.js("document.querySelector('#guideAdminCard [data-gp=qr]').dataset.link")


def mobile_operator(b):
    b.view(390, 844, True)
    b.go(OP + '/')
    b.js("document.querySelector('[data-tab=overview]').click()")
    s = scenario(b, 'mapping', 'mapping')
    o = b.js(OVERLAP_JS)
    check('M 운영자 상태 겹침·가로 넘침 없음', not o['overlaps'] and o['overflow'] <= 0, o)
    check('M 운영자 맵핑 표시', s['key'] == 'mapping', s)
    b.js("window.scrollTo(0,0)")
    time.sleep(0.5)
    b.shot('mobile_operator_top')
    r = b.rect('#map')
    time.sleep(0.5)
    b.shot('mobile_operator_map')
    scale = "document.querySelector('#mapScale').textContent"
    before = b.js(scale)
    cx, cy = r['x'] + r['w'] / 2, r['y'] + r['h'] / 2
    pts = lambda d: [dict(x=cx - d, y=cy, id=1), dict(x=cx + d, y=cy, id=2)]
    b.call('Input.dispatchTouchEvent', type='touchStart', touchPoints=pts(30))
    for d in range(40, 121, 10):
        b.call('Input.dispatchTouchEvent', type='touchMove', touchPoints=pts(d))
        time.sleep(0.03)
    b.call('Input.dispatchTouchEvent', type='touchEnd', touchPoints=[])
    time.sleep(1)
    after = b.js(scale)
    number = lambda t: float(''.join(c for c in t.split(':')[1].split('m')[0] if c.isdigit() or c == '.'))
    check('M 두 손가락 확대', number(after) < number(before), f'{before} -> {after}')
    b.click('#mapFullscreen')
    time.sleep(1)
    check('M 지도 전체화면', b.js("Boolean(document.fullscreenElement)||document.querySelector('.map-card.pseudo-fullscreen')!==null"))
    b.shot('mobile_operator_fullscreen')
    b.js("document.fullscreenElement?document.exitFullscreen():document.querySelector('#mapFullscreen').click()")
    time.sleep(0.5)
    # 브라우저 전체화면이 없는 환경(iOS Safari)의 대체 동작
    b.js("document.querySelector('.map-card,#map').closest('section,div.card,.map-card').requestFullscreen=undefined;Element.prototype.requestFullscreen=undefined")
    b.click('#mapFullscreen')
    time.sleep(0.8)
    check('M 전체화면 대체(requestFullscreen 없음)', b.js("document.querySelector('.pseudo-fullscreen')!==null"))
    b.click('#mapFullscreen')


def visitor(b, url, link_id):
    b.view(390, 844, True)
    b.go('about:blank')
    b.go(url)
    b.until("document.querySelector('#vFloor option[value]')!==null&&document.querySelector('#vFloor').value!==''")
    check('V QR 주소로 방문자 페이지 열림, 토큰은 주소창에서 제거', b.js("location.pathname==='/visitor.html'&&location.hash===''"))
    options = b.js("[...document.querySelectorAll('#vFloor option')].map(o=>o.value)")
    check('V 비공개 층 미표시', len(options) == 16 and not set(options) & set(PRIVATE), f'{len(options)} {options}')
    codes = b.js("""(async()=>{const h={Authorization:'Visitor '+sessionStorage.getItem('visitor_token'),'X-Visitor-Session':'x'.repeat(24)};const out={};
      for(const p of ['/api/v1/visitor/floorplans/c_b1','/api/v1/visitor/floorplans/h_roof/model3d','/api/v1/robots','/api/v1/maps','/app.js','/api/v1/visitor/floorplans/mc_f3/display']){out[p]=(await fetch(p,{headers:h})).status}
      out.mc3=(await (await fetch('/api/v1/visitor/floorplans/mc_f3',{headers:h})).json()).maps.length;
      const cx=await (await fetch('/api/v1/visitor/floorplans/complex/model3d',{headers:h})).text();out.leak=['c_b1','h_b1','c_roof','h_roof','"sources"','"measurements"'].filter(k=>cx.includes(k));return out})()""")
    ok = all(codes[p] == 404 for p in codes if p.startswith('/') and not p.endswith('mc_f3/display')) and codes['/api/v1/visitor/floorplans/mc_f3/display'] == 200 and codes['mc3'] == 0 and not codes['leak']
    check('V 공개 범위 제한(비공개 층·운영 API·SLAM)', ok, codes)
    b.shot('mobile_visitor_home')
    b.js("document.querySelector('#vCampusMap .campus-toggle').click()")
    b.until("document.querySelector('#vCampusMap [data-place=MC]')!==null")
    time.sleep(1)
    b.shot('mobile_visitor_campus')
    b.js("document.querySelector('#vCampusMap [data-place=MC]').dispatchEvent(new MouseEvent('click',{bubbles:true}))")
    b.js("document.querySelector('#vCampusMap .campus-enter-complex').click()")
    b.until("document.querySelector('#vFloorplan .floorplan-3d-viewport canvas')!==null")
    time.sleep(1.2)
    r = b.rect('#vFloorplan .floorplan-3d-viewport canvas')
    x, y = r['x'] + r['w'] / 2, r['y'] + r['h'] / 2
    first = b.png()
    b.call('Input.dispatchTouchEvent', type='touchStart', touchPoints=[dict(x=x, y=y, id=1)])
    for i in range(1, 8):
        b.call('Input.dispatchTouchEvent', type='touchMove', touchPoints=[dict(x=x + 10 * i, y=y + 3 * i, id=1)])
    b.call('Input.dispatchTouchEvent', type='touchEnd', touchPoints=[])
    time.sleep(0.8)
    rotated = b.png()
    check('V 3D 터치 회전', first != rotated)
    pts = lambda d: [dict(x=x - d, y=y, id=1), dict(x=x + d, y=y, id=2)]
    b.call('Input.dispatchTouchEvent', type='touchStart', touchPoints=pts(30))
    for d in range(40, 111, 10):
        b.call('Input.dispatchTouchEvent', type='touchMove', touchPoints=pts(d))
        time.sleep(0.03)
    b.call('Input.dispatchTouchEvent', type='touchEnd', touchPoints=[])
    time.sleep(0.8)
    check('V 3D 두 손가락 확대', rotated != b.png())
    b.shot('mobile_visitor_complex3d')
    # 시설 검색 · 목적지 · 안내 요청(MOCK 로봇)
    b.go(url.split('#')[0])
    b.until("document.querySelector('#vFloor').value!==''")
    b.js("(()=>{const s=document.querySelector('#vFloor');s.value='mc_f1';s.dispatchEvent(new Event('change'))})()")
    b.until("document.querySelectorAll('#vList [data-go]').length===2")
    b.js("(()=>{const s=document.querySelector('#vSearch');s.value='회의실';s.dispatchEvent(new Event('input'))})()")
    b.until("document.querySelectorAll('#vList [data-go]').length===1")
    check('V 시설 검색', True)
    time.sleep(0.5)
    b.js("window.scrollTo(0,0)")
    b.rect('#vList')
    b.shot('mobile_visitor_search')
    o = b.js(OVERLAP_JS)
    check('V 가로 넘침 없음', o['overflow'] <= 0, o)
    b.js("(()=>{const x=document.querySelector('#vList [data-go]');x.click();x.click()})()")     # 두 번 눌러도 한 건
    b.until("!document.querySelector('#vReq').classList.contains('hidden')")
    b.until("document.querySelector('#vReqStatus').dataset.status==='ACCEPTED'", 10)
    b.shot('mobile_visitor_accepted')
    b.until("document.querySelector('#vReqStatus').dataset.status==='IN_PROGRESS'", 25)
    b.shot('mobile_visitor_in_progress')
    check('V 안내 요청 → 접수 → 안내 중(MOCK)', True)
    b.js("window.confirm=()=>true;document.querySelector('#vCancel').click()")
    b.until("document.querySelector('#vReqStatus').dataset.status==='CANCELED'", 20)
    check('V 방문자 취소(MOCK)', True)
    # 폐기
    return link_id


def revoke(b, url, link_id):
    visitor_page = url
    b.view(1440, 900, False)
    b.go(OP + '/')
    b.js("document.querySelector('[data-tab=control]').click()")
    b.until(f"document.querySelector('#guideAdminCard [data-revoke={json.dumps(link_id)}]')!==null", 25)
    b.js(f"window.confirm=()=>true;document.querySelector('#guideAdminCard [data-revoke={json.dumps(link_id)}]').click()")
    b.until(f"document.querySelector('#guideAdminCard [data-revoke={json.dumps(link_id)}]')===null", 15)
    check('QR 폐기 후 QR 지움', b.js("!document.querySelector('#guideAdminCard [data-gp=qr] svg')"))
    b.view(390, 844, True)
    b.go('about:blank')
    b.go(visitor_page)
    b.until("!document.querySelector('#vLink').classList.contains('hidden')", 15)
    check('V 폐기된 링크 거부', True, b.js("document.querySelector('#vLinkWhy').textContent"))
    b.shot('mobile_visitor_revoked')


def main():
    RUN.mkdir(parents=True)
    log = open(RUN / 'server.log', 'w')
    server = subprocess.Popen(['/usr/bin/python3', '-B', str(HERE / 'demo_server.py'), NAME, '--browser-test', '--port', str(PORT), '--gateway-port', str(GW)],
                              stdout=log, stderr=subprocess.STDOUT)
    browser = None
    try:
        Browser.wait_for(lambda: (DATA / 'scenario').exists(), 30, 'server')
        time.sleep(2)
        (DATA / 'screens').mkdir()
        browser = Browser(tempfile.mkdtemp(prefix='d30-chrome-'))
        desktop(browser)
        for step in (floors, saved_view):
            try:
                step(browser)
            except Exception as error:
                check(step.__name__ + ' 실행', False, error)
                browser.shot('fail_' + step.__name__)
        link = None
        try:
            link = qr(browser)
        except Exception as error:
            check('qr 실행', False, error)
            browser.shot('fail_qr')
        try:
            mobile_operator(browser)
        except Exception as error:
            check('mobile_operator 실행', False, error)
            browser.shot('fail_mobile')
        if link:
            try:
                visitor(browser, *link)
                revoke(browser, *link)
            except Exception as error:
                check('visitor 실행', False, error)
                browser.shot('fail_visitor')
    except Exception:
        check('시험 실행', False, traceback.format_exc()[-400:])
    finally:
        if browser:
            browser.close()
        server.send_signal(signal.SIGTERM)
        server.wait(20)
        log.close()
        tail = (RUN / 'server.log').read_text().strip().splitlines()[-1]
        check('종료 절차: 링크 폐기, 미처리 요청·임무 0', tail.endswith('left: 0'), tail)
        check('브라우저 JS 예외 없음', not errors, errors[:5])
        (RUN / 'browser.json').write_text(json.dumps(dict(passed=sum(r['ok'] for r in results), total=len(results), results=results, js_errors=errors), ensure_ascii=False, indent=1))
        print(f"{sum(r['ok'] for r in results)}/{len(results)}")


main()
