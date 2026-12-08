"""[Claude-06 12-04] 헤드리스 Chrome(샌드박스 켠 상태)으로 위치 복구 화면 확인. 합성 로봇 상태·루프백만. 실차·실제 휴대폰 시험이 아니다.

사용: run_ui.sh <새 실행 이름>  (CAPSTONE45_SNAPSHOT = 임시 사본)"""
import base64, ctypes, io, json, os, signal, subprocess, sys, tempfile, threading, time, traceback
from pathlib import Path
from urllib.request import urlopen

import websocket

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
ROOT = EXP.parents[2]
RUN = EXP / 'runs' / sys.argv[1]
SHOTS = RUN / 'screens'
SHOTS.mkdir(parents=True, exist_ok=True)

# Claude-03의 d30 브라우저 조작 도우미(Browser 클래스)를 읽어서 그대로 쓴다.
src = (EXP / 'demo/verify_browser.py').read_text()
errors, results = [], []
DATA = RUN
exec(src[src.index('class Browser:'):src.index('def qr_decode')])
import test_recovery_check as rc                      # noqa: E402


def check(name, ok, detail=''):
    results.append(dict(check=name, ok=bool(ok), detail=str(detail)[:400]))
    print('PASS' if ok else 'FAIL', name, str(detail)[:220], flush=True)


class Fx(rc.Recovery):
    def runTest(self): pass


fx = Fx(); fx.setUp()
mode = dict(latched=True)
stop = threading.Event()


def feed():
    while not stop.wait(0.4):
        with fx.f.lock:
            fx.report(**mode)
            fx.f.robots['R']['last_seen'] = time.time()


threading.Thread(target=feed, daemon=True).start()
base = f'http://127.0.0.1:{fx.port}/'
gwurl = f'http://127.0.0.1:{fx.gw.server_port}/'
Q = "document.querySelector('#navigationCard [data-nv=%s]')"
folder = tempfile.mkdtemp(dir=os.environ['CAPSTONE45_SNAPSHOT'])
b = Browser(folder)


def login(who):
    b.go(base)
    b.js("sessionStorage.setItem('fleet_token',%s)" % json.dumps(fx.tok[who]))
    b.go(base)
    b.until("document.querySelector('#mapRobot option[value=R]')!==null")
    b.js("(()=>{const s=document.querySelector('#mapRobot');s.value='R';s.dispatchEvent(new Event('change'))})()")
    b.until("document.querySelector('#navigationCard [data-nv=stages]')!==null")
    b.js("document.querySelector('[data-tab=control]').click()")              # 저장 지도 자율주행 카드는 Operation 화면에 있다
    time.sleep(2.5)


def ui():
    return b.js("(()=>{const h=document.querySelector('#navigationCard');const e=h.querySelector('[data-nv=eyecheck]'),s=h.querySelector('[data-nv=stages]');"
                "const vis=x=>!!(x&&!x.hidden&&x.getClientRects().length);return {card:vis(h),button:vis(e),disabled:e.disabled,label:e.textContent,stages:vis(s)?[...s.children].map(li=>li.textContent):[],"
                "result:h.querySelector('[data-nv=result]').textContent,error:h.querySelector('[data-nv=error]').textContent,overflow:document.documentElement.scrollWidth-window.innerWidth,"
                "cardOverflow:h.scrollWidth-h.clientWidth}})()")


def show(name):
    b.js("document.querySelector('#navigationCard [data-nv=search]').scrollIntoView({block:'center'})")
    time.sleep(0.4); b.shot(name)


try:
    DATA = RUN
    Browser.shot = lambda self, name: (SHOTS / f'{name}.png').write_bytes(self.png())
    for label, w, h, mobile in (('desktop', 1440, 900, False), ('mobile', 390, 844, True)):
        rec = fx.f._nav_load('R'); rec.pop('pose_check', None); fx.f._nav_save('R', rec)
        b.view(w, h, mobile)
        login('operator')
        u = ui()
        check(label + ' 운영자: 6단계와 확인·복구 요청 버튼', u['card'] and u['button'] and not u['disabled'] and len(u['stages']) == 6 and '복구 요청' in u['label'], u)
        check(label + ' 가로 넘침 없음', u['overflow'] <= 0 and u['cardOverflow'] <= 1, (u['overflow'], u['cardOverflow']))
        show(label + '_operator_waiting')
        before = dict(fx.f.robots['R']['state']['onboard']['safety'])
        b.click('#navigationCard [data-nv=eyecheck]')
        try: b.until("document.querySelector('#navigationCard [data-nv=result]').textContent.includes('접수')", 15)
        except RuntimeError: pass
        time.sleep(1.5)
        u = ui(); pc = fx.f._nav_load('R').get('pose_check') or {}
        check(label + ' 클릭 → 서버에 요청 1건, 버튼 숨김, 잠금 그대로', pc.get('by') == 'operator' and '접수' in u['result'] and not u['button']
              and fx.f.robots['R']['state']['onboard']['safety'] == before and not fx.db.q('SELECT 1 FROM missions'), (pc.get('session_id'), u))
        check(label + ' 전달 뒤 단계 표시', any('반영 대기' in s for s in u['stages']), u['stages'])
        show(label + '_operator_sent')
        mode['ok'] = False; mode['reasons'] = ['WHEEL_MISSING_OR_STALE']; time.sleep(2.5)
        u = ui()
        check(label + ' 입력 이상: 버튼 없음, 수신 끊김 표시', not u['button'] and any('수신 끊김' in s for s in u['stages']), u)
        show(label + '_inputs_bad')
        mode.pop('ok'); mode.pop('reasons'); rec = fx.f._nav_load('R'); rec.pop('pose_check', None); fx.f._nav_save('R', rec)
        mode['uart'] = {'seen': True, 'state': 'MCU_NOT_READY', 'age_s': 0.1, 'ok': False, 'epoch': 1}; time.sleep(2.5)
        u = ui()
        check(label + ' 드라이버(UART) 이상: 버튼 없음, 상태 표시', not u['button'] and any('MCU_NOT_READY' in s for s in u['stages']) and u['overflow'] <= 0, u)
        show(label + '_uart_fault')
        mode.pop('uart')
        login('viewer')
        u = ui()
        check(label + ' 보기 전용 계정: 버튼·단계 없음', not u['button'] and not u['stages'], u)
    link = fx.f.create_visitor_link(rc.ADMIN, {'label': 'qr', 'ttl_s': 600})
    b.view(390, 844, True)
    b.go(gwurl + 'visitor.html#t=' + link['token'])
    time.sleep(3)
    v = b.js("({recovery:!!document.querySelector('#navigationCard,[data-nv=eyecheck]'),script:[...document.scripts].some(s=>s.src.includes('navigation_panel')),text:document.body.innerText.includes('복구 요청')})")
    check('방문자 화면에 복구 기능 없음', v == dict(recovery=False, script=False, text=False), v)
    st = b.js("fetch('/api/v1/robots/R/navigation',{method:'POST',headers:{Authorization:'Visitor '+%s,'Content-Type':'application/json'},body:'{}'}).then(r=>r.status)" % json.dumps(link['token']))
    check('방문자 화면에서 직접 호출해도 404', st == 404, st)
    check('JS 예외 없음', not errors, errors[:5])
except Exception:
    check('harness_exception', False, traceback.format_exc()[-600:])
finally:
    (RUN / 'ui.json').write_text(json.dumps(dict(results=results, js_errors=errors[:20]), ensure_ascii=False, indent=1))
    try: b.close()
    finally:
        stop.set(); fx.tearDown()
    print('SUMMARY', sum(r['ok'] for r in results), '/', len(results))
