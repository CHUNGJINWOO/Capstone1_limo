#!/usr/bin/env python3
"""[d55] RTAB-Map PLY(점군 또는 mesh)를 외부 라이브러리 없이 열리는 단일 HTML 3D 뷰어로 만든다. 읽기 전용(PLY 는 읽기만).

학습 메모
  * PLY: binary_little_endian 만 지원(RTAB-Map/PCL 출력). 점은 복셀(기본 3 cm) 격자로 줄여 파일 크기를 줄인다.
  * 뷰어는 WebGL 직접 구현: 드래그=회전, 우클릭/Shift+드래그=이동, 휠/두 손가락=확대, '천장 자르기'로 위쪽 점을 숨겨 안쪽을 본다.
  * 좌표: RTAB-Map map 프레임(z 위). 뷰어에서 중심을 원점으로 옮기며 원래 좌표는 바꾸지 않는다.
사용: make_viewer.py <입력.ply> <새 출력.html> [--voxel 0.03] [--title 제목] [--mesh]
"""
import argparse, base64, json, struct, sys
from pathlib import Path
import numpy as np

TY = {'float': 'f4', 'float32': 'f4', 'double': 'f8', 'uchar': 'u1', 'uint8': 'u1', 'char': 'i1', 'int': 'i4', 'int32': 'i4', 'uint': 'u4', 'uint32': 'u4', 'short': 'i2', 'ushort': 'u2'}

def read_ply(path):
    with open(path, 'rb') as f:
        hdr = b''
        while not hdr.endswith(b'end_header\n'): hdr += f.readline()
        lines = hdr.decode('ascii', 'ignore').splitlines()
        if 'binary_little_endian' not in hdr.decode('ascii', 'ignore'): sys.exit('binary_little_endian PLY 만 지원')
        elems, cur = [], None
        for l in lines:
            p = l.split()
            if p[:1] == ['element']: cur = [p[1], int(p[2]), []]; elems.append(cur)
            elif p[:1] == ['property']: cur[2].append(p[1:])
        out = {}
        for name, n, props in elems:
            if name == 'vertex':
                dt = np.dtype([(p[1], '<' + TY[p[0]]) for p in props])
                out['v'] = np.frombuffer(f.read(n * dt.itemsize), dtype=dt, count=n)
            elif name == 'face' and n:
                # 삼각형만(uchar 3 + int*3 = 13 B). 다른 형식이면 중단.
                cnt = props[0]; assert cnt[0] == 'list', props
                dt = np.dtype([('c', 'u1'), ('i', '<i4', 3)]); assert len(props) == 1
                out['f'] = np.frombuffer(f.read(n * dt.itemsize), dtype=dt, count=n)
            else:
                break  # camera 등은 읽지 않음
        return out

def main():
    ap = argparse.ArgumentParser(); ap.add_argument('inp'); ap.add_argument('out'); ap.add_argument('--voxel', type=float, default=0.03)
    ap.add_argument('--title', default='3D'); ap.add_argument('--maxedge', type=float, default=0.25); ap.add_argument('--mesh', action='store_true'); a = ap.parse_args()
    if Path(a.out).exists(): sys.exit('출력이 이미 있음')
    d = read_ply(a.inp); v = d['v']
    xyz = np.stack([v['x'], v['y'], v['z']], 1).astype('f4')
    rgb = np.stack([v['red'], v['green'], v['blue']], 1).astype('u1') if 'red' in v.dtype.names else np.full((len(xyz), 3), 200, 'u1')
    ok = np.isfinite(xyz).all(1); xyz, rgb = xyz[ok], rgb[ok]
    idx = None
    if a.mesh and 'f' in d:
        idx = d['f']['i'].astype('u4')
        remap = np.cumsum(ok) - 1; idx = remap[idx]; idx = idx[(idx >= 0).all(1)]
        # 깊이 불연속에서 생기는 길게 늘어난 삼각형을 버린다(변 길이 > --maxedge m). 구멍은 구멍으로 둔다.
        e = lambda i, j: np.linalg.norm(xyz[idx[:, i]] - xyz[idx[:, j]], axis=1)
        keep = (e(0, 1) <= a.maxedge) & (e(1, 2) <= a.maxedge) & (e(0, 2) <= a.maxedge); idx = idx[keep]
        used = np.unique(idx); m2 = -np.ones(len(xyz), 'i8'); m2[used] = np.arange(len(used))
        xyz, rgb, idx = xyz[used], rgb[used], m2[idx].astype('u4')
    else:
        key = np.floor(xyz / a.voxel).astype('i8'); key -= key.min(0)
        k = (key[:, 0] * 100003 + key[:, 1]) * 100019 + key[:, 2]
        _, first = np.unique(k, return_index=True); xyz, rgb = xyz[first], rgb[first]
    c = (xyz.min(0) + xyz.max(0)) / 2; xyz = xyz - c; ext = (xyz.max(0) - xyz.min(0)).tolist()
    meta = {'n': int(len(xyz)), 'center': c.tolist(), 'extent': ext, 'title': a.title, 'tris': 0 if idx is None else int(len(idx)), 'zmin': float(xyz[:, 2].min()), 'zmax': float(xyz[:, 2].max())}
    b64 = lambda x: base64.b64encode(np.ascontiguousarray(x).tobytes()).decode()
    html = TEMPLATE.replace('__META__', json.dumps(meta)).replace('__POS__', b64(xyz)).replace('__COL__', b64(rgb)).replace('__IDX__', '' if idx is None else b64(idx))
    with open(a.out, 'x') as f: f.write(html)
    print('OK', a.out, meta['n'], '점', meta['tris'], '삼각형', round(Path(a.out).stat().st_size / 1e6, 1), 'MB', 'extent', [round(e, 1) for e in ext])

TEMPLATE = r'''<!doctype html><html lang="ko"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>3D 뷰어</title><style>
html,body{margin:0;height:100%;background:#15181d;color:#dde;font:14px system-ui,sans-serif;overflow:hidden}
canvas{width:100%;height:100%;display:block;touch-action:none}
#ui{position:fixed;left:8px;top:8px;background:#000a;padding:8px 10px;border-radius:8px;max-width:calc(100% - 36px)}
#ui button{margin:2px;padding:6px 10px;border-radius:6px;border:1px solid #567;background:#234;color:#eef}
#ui label{display:block;margin-top:4px}#ui input{width:200px;max-width:60vw}
</style><body><canvas id="c"></canvas><div id="ui"><b id="t"></b> <span id="info"></span><br>
<button id="top">위에서</button><button id="side">옆에서</button><button id="iso">기본</button><button id="bg">배경</button>
<label>점 크기 <input id="ps" type="range" min="1" max="12" step="0.5" value="3"></label>
<label>천장 자르기 <input id="cut" type="range" min="0" max="1000" value="1000"></label>
<small>드래그 회전 · Shift/우클릭 이동 · 휠/두 손가락 확대</small></div>
<script>
const M=__META__;const d64=s=>Uint8Array.from(atob(s),c=>c.charCodeAt(0));
const pos=new Float32Array(d64("__POS__").buffer),col=d64("__COL__"),idx64="__IDX__";
const idx=idx64?new Uint32Array(d64(idx64).buffer):null;
document.getElementById('t').textContent=M.title;
document.getElementById('info').textContent=M.n.toLocaleString()+' 점'+(idx?' · '+M.tris.toLocaleString()+' 삼각형':'')+' · 크기 '+M.extent.map(e=>e.toFixed(1)).join('×')+' m';
const cv=document.getElementById('c'),gl=cv.getContext('webgl',{antialias:true});gl.getExtension('OES_element_index_uint');
const sh=(t,s)=>{const o=gl.createShader(t);gl.shaderSource(o,s);gl.compileShader(o);return o};
const pr=gl.createProgram();
gl.attachShader(pr,sh(gl.VERTEX_SHADER,`attribute vec3 p;attribute vec3 c;uniform mat4 m;uniform float s;uniform float zc;varying vec3 vc;varying float vh;
void main(){vc=c/255.;vh=p.z>zc?1.:0.;gl_Position=m*vec4(p,1.);gl_PointSize=s;}`));
gl.attachShader(pr,sh(gl.FRAGMENT_SHADER,`precision mediump float;varying vec3 vc;varying float vh;void main(){if(vh>.5)discard;gl_FragColor=vec4(vc,1.);}`));
gl.linkProgram(pr);gl.useProgram(pr);
const buf=(a,t)=>{const b=gl.createBuffer();gl.bindBuffer(t||gl.ARRAY_BUFFER,b);gl.bufferData(t||gl.ARRAY_BUFFER,a,gl.STATIC_DRAW);return b};
buf(pos);const lp=gl.getAttribLocation(pr,'p');gl.enableVertexAttribArray(lp);gl.vertexAttribPointer(lp,3,gl.FLOAT,false,0,0);
buf(col);const lc=gl.getAttribLocation(pr,'c');gl.enableVertexAttribArray(lc);gl.vertexAttribPointer(lc,3,gl.UNSIGNED_BYTE,false,0,0);
if(idx)buf(idx,gl.ELEMENT_ARRAY_BUFFER);
const U=n=>gl.getUniformLocation(pr,n);
let yaw=-0.8,pit=0.9,dist=Math.max(...M.extent)*0.9,tx=0,ty=0,tz=0,dark=true;
function mat(){const w=cv.width,h=cv.height,a=w/h,f=1/Math.tan(0.4),n=0.05,fr=1000;
 const cy=Math.cos(yaw),sy=Math.sin(yaw),cp=Math.cos(pit),sp=Math.sin(pit);
 // 카메라: 목표점 주위 구면 좌표(z 위)
 const ex=tx+dist*cp*cy,ey=ty+dist*cp*sy,ez=tz+dist*sp;
 let fx=tx-ex,fy=ty-ey,fz=tz-ez;const fl=Math.hypot(fx,fy,fz);fx/=fl;fy/=fl;fz/=fl;
 let rx=fy*1-fz*0,ry=fz*0-fx*1,rz=0;const rl=Math.hypot(rx,ry,rz)||1;rx/=rl;ry/=rl;rz/=rl;
 const ux=ry*fz-rz*fy,uy=rz*fx-rx*fz,uz=rx*fy-ry*fx;
 const V=[rx,ux,-fx,0,ry,uy,-fy,0,rz,uz,-fz,0,-(rx*ex+ry*ey+rz*ez),-(ux*ex+uy*ey+uz*ez),(fx*ex+fy*ey+fz*ez),1];
 const P=[f/a,0,0,0,0,f,0,0,0,0,(fr+n)/(n-fr),-1,0,0,2*fr*n/(n-fr),0];
 const o=new Float32Array(16);for(let i=0;i<4;i++)for(let j=0;j<4;j++){let s=0;for(let k=0;k<4;k++)s+=P[k*4+j]*V[i*4+k];o[i*4+j]=s}return o}
function draw(){const r=devicePixelRatio||1;if(cv.width!=cv.clientWidth*r){cv.width=cv.clientWidth*r;cv.height=cv.clientHeight*r}
 gl.viewport(0,0,cv.width,cv.height);const b=dark?.08:.95;gl.clearColor(b,b,b+.02,1);gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);gl.enable(gl.DEPTH_TEST);
 gl.uniformMatrix4fv(U('m'),false,mat());gl.uniform1f(U('s'),+document.getElementById('ps').value*r);
 gl.uniform1f(U('zc'),M.zmin+(M.zmax-M.zmin)*(+document.getElementById('cut').value/1000));
 if(idx)gl.drawElements(gl.TRIANGLES,idx.length,gl.UNSIGNED_INT,0);else gl.drawArrays(gl.POINTS,0,M.n)}
const rd=()=>requestAnimationFrame(draw);
let drag=null;cv.oncontextmenu=e=>e.preventDefault();
cv.onpointerdown=e=>{cv.setPointerCapture(e.pointerId);drag={x:e.clientX,y:e.clientY,pan:e.shiftKey||e.button==2}};
cv.onpointerup=()=>drag=null;
cv.onpointermove=e=>{if(!drag||tp.size>1)return;const dx=e.clientX-drag.x,dy=e.clientY-drag.y;drag.x=e.clientX;drag.y=e.clientY;
 if(drag.pan){const k=dist*0.0015;tx+=(Math.sin(yaw)*dx-Math.cos(yaw)*Math.sin(pit)*dy*-1*-1)*k*(1);ty+=(-Math.cos(yaw)*dx-Math.sin(yaw)*Math.sin(pit)*dy)*k;tz+=Math.cos(pit)*dy*k}
 else{yaw-=dx*0.005;pit=Math.max(-1.5,Math.min(1.5,pit+dy*0.005))}rd()};
cv.onwheel=e=>{e.preventDefault();dist*=Math.exp(e.deltaY*0.001);rd()};
const tp=new Map();let pd=0;
cv.addEventListener('pointerdown',e=>{tp.set(e.pointerId,e);});cv.addEventListener('pointerup',e=>{tp.delete(e.pointerId);pd=0});
cv.addEventListener('pointermove',e=>{if(!tp.has(e.pointerId))return;tp.set(e.pointerId,e);if(tp.size==2){const [a,b]=[...tp.values()];const dd=Math.hypot(a.clientX-b.clientX,a.clientY-b.clientY);if(pd)dist*=pd/dd;pd=dd;rd()}});
document.getElementById('top').onclick=()=>{pit=1.5;yaw=-1.57;rd()};document.getElementById('side').onclick=()=>{pit=0.05;rd()};
document.getElementById('iso').onclick=()=>{yaw=-0.8;pit=0.9;rd()};document.getElementById('bg').onclick=()=>{dark=!dark;rd()};
document.getElementById('ps').oninput=rd;document.getElementById('cut').oninput=rd;addEventListener('resize',rd);rd();
</script></html>'''
if __name__ == '__main__': main()
