"""Chrome DevTools UI driver for the private, test-only Fleet instance."""
import base64, json, os, socket, subprocess, tempfile, time, urllib.request
import site, sys
sys.path.insert(0, site.getusersitepackages())  # Browser-only dependency; no package install.
import websocket

class Browser:
    def __init__(self, port, token):
        self.temp = tempfile.TemporaryDirectory(prefix='fleet_sim_chrome_')
        sock = socket.socket(); sock.bind(('127.0.0.1',0)); dp = sock.getsockname()[1]; sock.close()
        self.proc = subprocess.Popen(['/opt/google/chrome/chrome','--headless=new','--no-sandbox','--disable-gpu','--disable-dev-shm-usage','--incognito','--remote-allow-origins=*',f'--remote-debugging-port={dp}',f'--user-data-dir={self.temp.name}',f'http://127.0.0.1:{port}/'], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        info = None
        for _ in range(100):
            try:
                info=json.load(urllib.request.urlopen(f'http://127.0.0.1:{dp}/json',timeout=.3)); break
            except Exception: time.sleep(.1)
        if not info: raise RuntimeError('Chrome DevTools unavailable')
        self.ws=websocket.create_connection(info[0]['webSocketDebuggerUrl'], timeout=5, http_proxy_host=None)
        self.seq=0
        self.call('Page.enable'); self.call('Runtime.enable')
        self.wait("Boolean(document.querySelector('#go'))", 10)
        self.eval("document.querySelector('#tok').value="+json.dumps(token)+";document.querySelector('#go').click();true")
        self.wait("!document.querySelector('#main').classList.contains('hidden')",15)
        self.wait("Array.from(document.querySelector('#mrobot').options).some(x=>x.value==='r')",15)
    def call(self, method, params=None):
        self.seq+=1; n=self.seq
        self.ws.send(json.dumps({'id':n,'method':method,'params':params or {}}))
        while True:
            d=json.loads(self.ws.recv())
            if d.get('id')==n:
                if 'error' in d: raise RuntimeError(str(d['error']))
                return d['result']
    def eval(self, expression):
        res=self.call('Runtime.evaluate',{'expression':expression,'returnByValue':True,'awaitPromise':True})
        if 'exceptionDetails' in res: raise RuntimeError('browser JavaScript failed')
        return res.get('result',{}).get('value')
    def wait(self, expression, timeout):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            try:
                if self.eval(expression): return
            except Exception: pass
            time.sleep(.1)
        raise RuntimeError('browser condition timeout: '+expression)
    def screenshot(self, path):
        data=self.call('Page.captureScreenshot',{'format':'png','captureBeyondViewport':False})['data']
        with open(path,'wb') as f: f.write(base64.b64decode(data))
    def submit(self, out):
        self.wait("!document.querySelector('#newMission').disabled", 10)
        self.eval("document.querySelector('#newMission').click();true")
        self.wait("!document.querySelector('#goalDrawerBackdrop').classList.contains('hidden')",5)
        self.eval("document.querySelector('#mrobot').value='r';document.querySelector('#mx').value='1';document.querySelector('#mx').dispatchEvent(new Event('input',{bubbles:true}));document.querySelector('#my').value='0';document.querySelector('#my').dispatchEvent(new Event('input',{bubbles:true}));document.querySelector('#goalConfirmed').checked=true;document.querySelector('#goalConfirmed').dispatchEvent(new Event('change',{bubbles:true}));true")
        self.wait("!document.querySelector('#mcreate').disabled",5)
        self.screenshot(os.path.join(out,'web_submit.png'))
        self.eval("document.querySelector('#mcreate').click();true")
    def close(self):
        try: self.ws.close()
        except Exception: pass
        self.proc.terminate()
        try: self.proc.wait(timeout=4)
        except Exception: self.proc.kill(); self.proc.wait()
        self.temp.cleanup()
