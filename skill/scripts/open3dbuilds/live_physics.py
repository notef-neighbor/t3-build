"""Real-time interactive MuJoCo 4.2.0 physics server ('Try it Live').

Runs actual `mujoco.mj_step` at 500 Hz (streamed at 60 Hz over SSE on a single HTTP port)
so users can grab, lift, tug, toss, and tilt CAD parts in real time inside T3 Code's Preview
pane (`preview_open`) or any browser, driven by MuJoCo's exact 6-DOF rigid-body contact solver.
"""

from __future__ import annotations

import copy
import html as html_lib
import json
import logging
import math
import os
import queue
import tempfile
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import numpy as np

from . import physics
from .live import Live, read_json, remove, write_private


def _decimate_if_needed(vertices, faces, max_faces=3500):
    """Simplify only the standalone display copy, never a collision mesh."""
    v, f = np.asarray(vertices), np.asarray(faces)
    if len(f) <= max_faces:
        return v, f
    from .geometry import as_manifold

    try:
        solid = as_manifold(v, f)
        lo, hi = 0.0, float(np.ptp(v, axis=0).max())
        best = None
        for _ in range(14):
            tol = (lo + hi) / 2
            candidate = solid.simplify(tol)
            if candidate.num_tri() > max_faces:
                lo = tol
            else:
                hi = tol
                if not candidate.is_empty():
                    best = candidate
        if best is not None:
            mesh = best.to_mesh()
            return mesh.vert_properties[:, :3], mesh.tri_verts
    except ValueError:
        pass  # Some imported triangle soups cannot be simplified as solids.
    subset = f[np.linspace(0, len(f) - 1, max_faces, dtype=int)]
    used, indices = np.unique(subset.ravel(), return_inverse=True)
    return v[used], indices.reshape(-1, 3)


def _pack_mesh(vertices, faces):
    return {"v": np.asarray(vertices, float).ravel().tolist(),
            "f": np.asarray(faces, int).ravel().tolist()}


LIVE_HTML = """<!doctype html>
<html lang="en">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<link rel="icon" href="data:,">
<title>@@TITLE@@ · MuJoCo Live · T3 Build</title>
<style>
  *, *::before, *::after { box-sizing: border-box; }
  html, body {
    margin: 0; padding: 0; width: 100%; height: 100%; overflow: hidden;
    background: #0d1117; color: #e6edf3;
    font-family: -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
  }
  #stage { position: relative; width: 100vw; height: 100vh; }
  canvas#gl { width: 100%; height: 100%; display: block; cursor: grab; touch-action: none; }
  canvas#gl.hover-part { cursor: pointer; }
  canvas#gl.grabbing-part { cursor: grabbing; }
  .bar-top {
    position: absolute; top: 12px; left: 12px; right: 12px;
    display: flex; justify-content: space-between; align-items: flex-start; gap: 10px; pointer-events: none;
  }
  .pills { display: flex; flex-wrap: wrap; gap: 6px; pointer-events: auto; }
  .pill {
    font: 500 12px/1.2 ui-monospace, SFMono-Regular, Menlo, monospace;
    padding: 5px 10px; border-radius: 999px;
    background: rgba(22, 27, 34, 0.86); border: 1px solid rgba(139, 148, 158, 0.3);
    backdrop-filter: blur(8px);
  }
  .pill.live { border-color: #22c55e; color: #4ade80; }
  .pill.warn { border-color: #f59e0b; color: #fbbf24; }
  .bar-bottom {
    position: absolute; left: 12px; right: 12px; bottom: 12px;
    display: flex; flex-wrap: wrap; align-items: center; gap: 8px;
    padding: 10px 12px; border-radius: 10px;
    background: rgba(22, 27, 34, 0.88); border: 1px solid rgba(139, 148, 158, 0.28);
    backdrop-filter: blur(8px); font-size: 12px;
  }
  .btn {
    border: 1px solid rgba(139, 148, 158, 0.35); background: rgba(48, 54, 61, 0.8);
    color: #e6edf3; font: 500 12px/1 sans-serif; padding: 7px 11px; border-radius: 6px; cursor: pointer;
  }
  .btn:hover { border-color: #58a6ff; }
  .btn.primary { background: #2563eb; border-color: transparent; color: #fff; }
  .ctrl { display: flex; align-items: center; gap: 7px; flex: 1 1 160px; }
  .ctrl label { color: #8b949e; white-space: nowrap; }
  .ctrl input[type=range] { flex: 1; accent-color: #3b82f6; }
  .val { font-family: ui-monospace, monospace; min-width: 42px; text-align: right; }
  .hint { color: #8b949e; font-size: 11px; margin-left: auto; }
</style>
</head>
<body>
<div id="stage">
  <canvas id="gl"></canvas>
  <div class="bar-top">
    <div class="pills">
      <span class="pill live" id="p-engine">MuJoCo Live</span>
      <span class="pill" id="p-rest" role="status" hidden></span>
      <span class="pill" id="p-drive" hidden></span>
      <span class="pill" id="p-grab">Grab: 0.00 N</span>
      <span class="pill" id="p-contact">Contact: 0.00 N</span>
      <span class="pill" id="p-tilt">Tilt: 0.0°</span>
    </div>
    <div class="pills">
      <button class="btn" data-view="iso">Iso</button>
      <button class="btn" data-view="front">Front</button>
      <button class="btn" data-view="right">Right</button>
      <button class="btn" data-view="top">Top</button>
    </div>
  </div>
  <div class="bar-bottom">
    <button class="btn primary" id="b-drop">Drop (45mm)</button>
    <button class="btn primary" id="b-drive" hidden>Drive</button>
    <button class="btn" id="b-flick">Flick</button>
    <button class="btn" id="b-pause">Pause</button>
    <button class="btn" id="b-reset">Reset</button>
    <div class="ctrl">
      <label>Gravity Tilt</label>
      <input id="s-tilt" type="range" min="-90" max="90" step="1" value="0">
      <span class="val" id="v-tilt">0°</span>
    </div>
    <span class="hint">Drag part: grab &amp; move in MuJoCo · Drag background: orbit · Scroll: zoom</span>
  </div>
</div>
<script id="init-data" type="application/json">@@DATA@@</script>
<script>
'use strict';
const INIT = JSON.parse(document.getElementById('init-data').textContent);
document.getElementById('p-engine').textContent = `${INIT.engine} · ${INIT.title}`;
const canvas = document.getElementById('gl');
const gl = canvas.getContext('webgl2', { antialias: true });

const V3 = {
  add: (a,b) => [a[0]+b[0], a[1]+b[1], a[2]+b[2]],
  sub: (a,b) => [a[0]-b[0], a[1]-b[1], a[2]-b[2]],
  scale: (a,s) => [a[0]*s, a[1]*s, a[2]*s],
  dot: (a,b) => a[0]*b[0]+a[1]*b[1]+a[2]*b[2],
  cross: (a,b) => [a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0]],
  norm: a => { const l = Math.hypot(...a)||1; return [a[0]/l, a[1]/l, a[2]/l]; },
};
const Q = {
  conj: q => [q[0], -q[1], -q[2], -q[3]],
  rot(q, v) {
    const [w,x,y,z] = q;
    const tx = 2*(y*v[2]-z*v[1]), ty = 2*(z*v[0]-x*v[2]), tz = 2*(x*v[1]-y*v[0]);
    return [v[0]+w*tx+(y*tz-z*ty), v[1]+w*ty+(z*tx-x*tz), v[2]+w*tz+(x*ty-y*tx)];
  }
};
const M4 = {
  ident: () => new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, 0,0,0,1]),
  mul(a,b) {
    const o = new Float32Array(16);
    for (let c=0;c<4;c++) for (let r=0;r<4;r++)
      o[c*4+r]=a[r]*b[c*4]+a[4+r]*b[c*4+1]+a[8+r]*b[c*4+2]+a[12+r]*b[c*4+3];
    return o;
  },
  persp(fov, aspect, near, far) {
    const f = 1/Math.tan(fov/2), nf = 1/(near-far);
    return new Float32Array([f/aspect,0,0,0, 0,f,0,0, 0,0,(far+near)*nf,-1, 0,0,2*far*near*nf,0]);
  },
  lookAt(eye, tgt, up) {
    const z = V3.norm(V3.sub(eye, tgt)), x = V3.norm(V3.cross(up, z)), y = V3.cross(z, x);
    return new Float32Array([x[0],y[0],z[0],0, x[1],y[1],z[1],0, x[2],y[2],z[2],0, -V3.dot(x,eye),-V3.dot(y,eye),-V3.dot(z,eye),1]);
  },
  fromPose(pos, quat) {
    const [w,x,y,z] = quat;
    const x2=x+x,y2=y+y,z2=z+z, xx=x*x2,xy=x*y2,xz=x*z2, yy=y*y2,yz=y*z2,zz=z*z2, wx=w*x2,wy=w*y2,wz=w*z2;
    return new Float32Array([1-(yy+zz),xy+wz,xz-wy,0, xy-wz,1-(xx+zz),yz+wx,0, xz+wy,yz-wx,1-(xx+yy),0, pos[0],pos[1],pos[2],1]);
  },
  translate: (x,y,z) => new Float32Array([1,0,0,0, 0,1,0,0, 0,0,1,0, x,y,z,1]),
};
function hexRgb(hex) {
  const c = (hex||'#247572').replace('#','');
  return [parseInt(c.slice(0,2),16)/255, parseInt(c.slice(2,4),16)/255, parseInt(c.slice(4,6),16)/255];
}

const VS = `#version 300 es
layout(location=0) in vec3 aPos;
layout(location=1) in vec3 aNor;
layout(location=2) in vec3 aCol;
uniform mat4 uMVP;
uniform mat4 uModel;
out vec3 vNor; out vec3 vCol;
void main() { gl_Position = uMVP * vec4(aPos, 1.0); vNor = normalize(mat3(uModel) * aNor); vCol = aCol; }`;
const FS = `#version 300 es
precision highp float;
in vec3 vNor; in vec3 vCol;
uniform float uAlpha; uniform int uUnlit; uniform float uBoost;
out vec4 frag;
void main() {
  if (uUnlit == 1) { frag = vec4(vCol, uAlpha); return; }
  vec3 n = normalize(vNor);
  float d1 = max(dot(n, normalize(vec3(0.55,-0.65,0.95))), 0.0)*0.65 + max(dot(-n, normalize(vec3(0.55,-0.65,0.95))), 0.0)*0.15;
  float d2 = max(dot(n, normalize(vec3(-0.7,0.5,0.35))), 0.0)*0.28;
  vec3 col = vCol * (0.28 + 0.14*n.z + d1 + d2) + vec3(uBoost);
  frag = vec4(pow(clamp(col, 0.0, 1.0), vec3(0.95)), uAlpha);
}`;
function compile(t,s){const sh=gl.createShader(t);gl.shaderSource(sh,s);gl.compileShader(sh);return sh;}
const prog = gl.createProgram();
gl.attachShader(prog, compile(gl.VERTEX_SHADER, VS));
gl.attachShader(prog, compile(gl.FRAGMENT_SHADER, FS));
gl.linkProgram(prog);
const uMVP=gl.getUniformLocation(prog,'uMVP'), uModel=gl.getUniformLocation(prog,'uModel');
const uAlpha=gl.getUniformLocation(prog,'uAlpha'), uUnlit=gl.getUniformLocation(prog,'uUnlit'), uBoost=gl.getUniformLocation(prog,'uBoost');

function buildTriMesh(verts, faces, rgb) {
  const nTri = faces.length/3;
  const pos=new Float32Array(nTri*9), nor=new Float32Array(nTri*9), col=new Float32Array(nTri*9);
  for (let i=0;i<nTri;i++) {
    const i0=faces[i*3]*3, i1=faces[i*3+1]*3, i2=faces[i*3+2]*3;
    const ax=verts[i0],ay=verts[i0+1],az=verts[i0+2], bx=verts[i1],by=verts[i1+1],bz=verts[i1+2], cx=verts[i2],cy=verts[i2+1],cz=verts[i2+2];
    let nx=(by-ay)*(cz-az)-(bz-az)*(cy-ay), ny=(bz-az)*(cx-ax)-(bx-ax)*(cz-az), nz=(bx-ax)*(cy-ay)-(by-ay)*(cx-ax);
    const l=Math.hypot(nx,ny,nz)||1; nx/=l; ny/=l; nz/=l;
    const o=i*9;
    pos[o]=ax;pos[o+1]=ay;pos[o+2]=az; pos[o+3]=bx;pos[o+4]=by;pos[o+5]=bz; pos[o+6]=cx;pos[o+7]=cy;pos[o+8]=cz;
    for (let k=0;k<3;k++){nor[o+k*3]=nx;nor[o+k*3+1]=ny;nor[o+k*3+2]=nz; col[o+k*3]=rgb[0];col[o+k*3+1]=rgb[1];col[o+k*3+2]=rgb[2];}
  }
  const vao = gl.createVertexArray(); gl.bindVertexArray(vao);
  const mk = (loc,arr)=>{const b=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,b);gl.bufferData(gl.ARRAY_BUFFER,arr,gl.STATIC_DRAW);gl.enableVertexAttribArray(loc);gl.vertexAttribPointer(loc,3,gl.FLOAT,false,0,0);};
  mk(0,pos); mk(1,nor); mk(2,col); gl.bindVertexArray(null);
  return { vao, count: nTri*3 };
}

const partMeshes = INIT.parts.map(p => ({ part: p, gpu: buildTriMesh(p.v, p.f, hexRgb(p.color)) }));
const center = INIT.center, radius = Math.max(20, INIT.radius);

const tetherVao = gl.createVertexArray(); gl.bindVertexArray(tetherVao);
const tPosBuf = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, tPosBuf);
gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(24*3), gl.DYNAMIC_DRAW);
gl.enableVertexAttribArray(0); gl.vertexAttribPointer(0,3,gl.FLOAT,false,0,0);
const tNorBuf = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, tNorBuf);
gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(24*3).fill(1), gl.STATIC_DRAW);
gl.enableVertexAttribArray(1); gl.vertexAttribPointer(1,3,gl.FLOAT,false,0,0);
const tColBuf = gl.createBuffer(); gl.bindBuffer(gl.ARRAY_BUFFER, tColBuf);
gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(24*3), gl.DYNAMIC_DRAW);
gl.enableVertexAttribArray(2); gl.vertexAttribPointer(2,3,gl.FLOAT,false,0,0);
gl.bindVertexArray(null);

function buildGrid(half, step) {
  const pts=[], cols=[]; const n=Math.ceil(half/step);
  for(let i=-n;i<=n;i++){const c=i===0?[0.45,0.55,0.65]:[0.25,0.29,0.35], p=i*step, lim=n*step; pts.push(-lim,p,0,lim,p,0,p,-lim,0,p,lim,0); for(let k=0;k<4;k++)cols.push(...c);}
  const vao=gl.createVertexArray(); gl.bindVertexArray(vao);
  const mk=(loc,arr)=>{const b=gl.createBuffer();gl.bindBuffer(gl.ARRAY_BUFFER,b);gl.bufferData(gl.ARRAY_BUFFER,new Float32Array(arr),gl.STATIC_DRAW);gl.enableVertexAttribArray(loc);gl.vertexAttribPointer(loc,3,gl.FLOAT,false,0,0);};
  mk(0,pts); mk(1,new Array(pts.length).fill(1)); mk(2,cols); gl.bindVertexArray(null);
  return { vao, count: pts.length/3 };
}
const grid = buildGrid(radius*3, Math.max(5, Math.pow(10, Math.floor(Math.log10(radius/3)))));

let liveState = { poses: {}, grabN: 0, contactN: 0, tilt: 0, tether: null, paused: false };
const es = new EventSource('/physics/stream');
const drive = document.getElementById('b-drive'), readout = document.getElementById('p-drive');
drive.hidden = readout.hidden = INIT.mode !== 'mechanism';
document.getElementById('b-drop').hidden = !!INIT.driver && !INIT.freeBase;
drive.onclick = () => sendCmd({cmd:'drive', value:!liveState.driving});
es.onmessage = (ev) => {
  liveState = JSON.parse(ev.data);
  if (INIT.driver) {
    drive.textContent = liveState.driving ? 'Stop drive' : 'Drive';
    const unit = INIT.driver.type === 'hinge' ? 'N·m' : 'N';
    readout.textContent = `${liveState.rpm.toFixed(1)} RPM · ${liveState.torqueNm.toPrecision(3)} ${unit}`;
  }
  const rest = document.getElementById('p-rest'), note = liveState.settled?.text || '';
  if (rest.textContent !== note) rest.textContent = note;
  rest.hidden = !note;
  document.getElementById('b-pause').textContent = liveState.paused ? 'Resume' : 'Pause';
  const pg = document.getElementById('p-grab');
  pg.textContent = `Grab: ${liveState.grabN.toFixed(2)} N`;
  pg.classList.toggle('warn', liveState.grabN > 0.05);
  document.getElementById('p-contact').textContent = `Contact: ${liveState.contactN.toFixed(2)} N`;
  document.getElementById('p-tilt').textContent = `Tilt: ${liveState.tilt.toFixed(1)}°`;
};

let cmdPending = false, nextGrabCmd = null;
function sendCmd(payload) {
  fetch('/physics/cmd', { method: 'POST', headers: {'Content-Type':'application/json'}, body: JSON.stringify(payload) }).catch(()=>{});
}
function sendGrabThrottled(payload) {
  nextGrabCmd = payload;
  if (cmdPending) return;
  cmdPending = true;
  const flush = () => {
    const p = nextGrabCmd; nextGrabCmd = null;
    if (!p) { cmdPending = false; return; }
    fetch('/physics/cmd', { method: 'POST', headers: {'Content-Type':'application/json'}, body: JSON.stringify(p) })
      .finally(() => { if (nextGrabCmd) flush(); else cmdPending = false; });
  };
  flush();
}

const cam = { yaw: -0.78, pitch: 0.48, dist: radius*2.7, target: [center[0], center[1], Math.max(12, radius*0.35)] };
function getEye() {
  const cp=Math.cos(cam.pitch), sp=Math.sin(cam.pitch);
  return [cam.target[0]+cam.dist*cp*Math.cos(cam.yaw), cam.target[1]+cam.dist*cp*Math.sin(cam.yaw), cam.target[2]+cam.dist*sp];
}
function setView(v) {
  cam.dist = radius*2.7;
  if (v==='iso'){cam.yaw=-0.78;cam.pitch=0.48;}
  if (v==='front'){cam.yaw=-Math.PI/2;cam.pitch=0.12;}
  if (v==='right'){cam.yaw=0;cam.pitch=0.12;}
  if (v==='top'){cam.yaw=-Math.PI/2;cam.pitch=1.48;}
}
document.querySelectorAll('[data-view]').forEach(b=>b.addEventListener('click',()=>setView(b.dataset.view)));

function pointerRay(e) {
  const r = canvas.getBoundingClientRect();
  const nx = ((e.clientX-r.left)/r.width)*2-1, ny = 1-((e.clientY-r.top)/r.height)*2;
  const eye = getEye(), fwd = V3.norm(V3.sub(cam.target, eye));
  const right = V3.norm(V3.cross(fwd, [0,0,1])), up = V3.cross(right, fwd);
  const tanH = Math.tan(0.68/2);
  return { ro: eye, rd: V3.norm(V3.add(V3.add(fwd, V3.scale(right, nx*tanH*(r.width/Math.max(r.height,1)))), V3.scale(up, ny*tanH))), fwd };
}
function rayTri(ro,rd,a,b,c) {
  const e1=V3.sub(b,a), e2=V3.sub(c,a), p=V3.cross(rd,e2), det=V3.dot(e1,p);
  if (Math.abs(det)<1e-7) return null;
  const id=1/det, tv=V3.sub(ro,a), u=V3.dot(tv,p)*id; if(u<0||u>1)return null;
  const q=V3.cross(tv,e1), v=V3.dot(rd,q)*id; if(v<0||u+v>1)return null;
  const t=V3.dot(e2,q)*id; return t>0.5?t:null;
}
function pickPart(e) {
  const {ro, rd, fwd} = pointerRay(e);
  let best = null;
  for (const item of partMeshes) {
    const p = item.part;
    if (!INIT.movable.includes(p.id)) continue;
    const pose = liveState.poses[p.id];
    if (!pose) continue;
    const qInv = Q.conj(pose.quat);
    const roL = Q.rot(qInv, V3.sub(ro, pose.origin));
    const rdL = Q.rot(qInv, rd);
    for (let i=0; i<p.f.length; i+=3) {
      const i0=p.f[i]*3, i1=p.f[i+1]*3, i2=p.f[i+2]*3;
      const t = rayTri(roL, rdL, [p.v[i0],p.v[i0+1],p.v[i0+2]], [p.v[i1],p.v[i1+1],p.v[i1+2]], [p.v[i2],p.v[i2+1],p.v[i2+2]]);
      if (t !== null && (!best || t < best.t)) {
        const hitW = V3.add(ro, V3.scale(rd, t));
        best = { id: p.id, t, hitW, depth: V3.dot(V3.sub(hitW, ro), fwd) };
      }
    }
  }
  return best;
}

let drag = null, grab = null, hoverId = null;
canvas.addEventListener('pointerdown', e => {
  canvas.setPointerCapture(e.pointerId);
  if (!e.shiftKey && e.button === 0) {
    const hit = pickPart(e);
    if (hit) {
      grab = { id: hit.id, depth: hit.depth, target: hit.hitW };
      canvas.classList.add('grabbing-part');
      sendCmd({ cmd: 'grab_start', part: hit.id, world_mm: hit.hitW });
      return;
    }
  }
  drag = { x: e.clientX, y: e.clientY, shift: e.shiftKey || e.button === 2 };
});
canvas.addEventListener('pointermove', e => {
  if (grab) {
    const {ro, rd, fwd} = pointerRay(e);
    const tgt = V3.add(ro, V3.scale(rd, grab.depth / Math.max(0.15, V3.dot(rd, fwd))));
    tgt[2] = Math.max(1.0, tgt[2]);
    grab.target = tgt;
    sendGrabThrottled({ cmd: 'grab_move', target_mm: tgt });
    return;
  }
  if (drag) {
    const dx = e.clientX-drag.x, dy = e.clientY-drag.y; drag.x=e.clientX; drag.y=e.clientY;
    if (drag.shift) {
      const s=cam.dist*0.002;
      cam.target[0]-=(-Math.sin(cam.yaw)*dx)*s; cam.target[1]-=(Math.cos(cam.yaw)*dx)*s; cam.target[2]+=dy*s;
    } else {
      cam.yaw -= dx*0.008; cam.pitch = Math.max(-1.52, Math.min(1.52, cam.pitch+dy*0.008));
    }
    return;
  }
  const hit = pickPart(e);
  hoverId = hit ? hit.id : null;
  canvas.classList.toggle('hover-part', Boolean(hit));
});
setInterval(() => {
  if (grab) sendGrabThrottled({cmd:'grab_move', target_mm:grab.target});
}, 400);
function endPtr() {
  drag = null;
  if (grab) { grab = null; canvas.classList.remove('grabbing-part'); sendCmd({ cmd: 'grab_end' }); }
}
canvas.addEventListener('pointerup', endPtr);
canvas.addEventListener('pointercancel', endPtr);
canvas.addEventListener('wheel', e => {
  e.preventDefault();
  cam.dist = Math.max(radius*0.6, Math.min(radius*10, cam.dist*Math.exp(e.deltaY*0.0012)));
}, { passive: false });

document.getElementById('b-drop').addEventListener('click', () => sendCmd({ cmd: 'drop', height: 45 }));
document.getElementById('b-flick').addEventListener('click', () => sendCmd({ cmd: 'flick' }));
document.getElementById('b-reset').addEventListener('click', () => {
  document.getElementById('s-tilt').value = '0';
  document.getElementById('v-tilt').textContent = '0°';
  sendCmd({ cmd: 'reset' });
});
document.getElementById('b-pause').addEventListener('click', e => {
  const next = !liveState.paused;
  e.target.textContent = next ? 'Resume' : 'Pause';
  sendCmd({ cmd: 'pause', value: next });
});
document.getElementById('s-tilt').addEventListener('input', e => {
  document.getElementById('v-tilt').textContent = `${e.target.value}°`;
  sendCmd({ cmd: 'tilt', degrees: Number(e.target.value) });
});

function render() {
  const dpr = Math.min(window.devicePixelRatio||1, 2);
  const w = Math.floor(canvas.clientWidth*dpr), h = Math.floor(canvas.clientHeight*dpr);
  if (canvas.width!==w || canvas.height!==h){canvas.width=w; canvas.height=h;}
  gl.viewport(0,0,w,h);
  gl.clearColor(0.05,0.067,0.09,1);
  gl.clear(gl.COLOR_BUFFER_BIT|gl.DEPTH_BUFFER_BIT);
  gl.enable(gl.DEPTH_TEST); gl.enable(gl.BLEND); gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
  gl.useProgram(prog);
  const vp = M4.mul(M4.persp(0.68, w/Math.max(h,1), 0.5, radius*40), M4.lookAt(getEye(), cam.target, [0,0,1]));

  const gM = M4.translate(center[0], center[1], 0);
  gl.uniformMatrix4fv(uModel, false, gM); gl.uniformMatrix4fv(uMVP, false, M4.mul(vp, gM));
  gl.uniform1f(uAlpha, 0.45); gl.uniform1i(uUnlit, 1); gl.uniform1f(uBoost, 0);
  gl.bindVertexArray(grid.vao); gl.drawArrays(gl.LINES, 0, grid.count);

  gl.uniform1i(uUnlit, 0);
  for (const item of partMeshes) {
    const p = item.part, pose = liveState.poses[p.id];
    const model = pose ? M4.fromPose(pose.origin, pose.quat) : M4.translate(0, 0, INIT.zShiftMm||0);
    const boost = grab?.id === p.id ? 0.12 : hoverId === p.id ? 0.06 : 0.0;
    gl.uniformMatrix4fv(uModel, false, model); gl.uniformMatrix4fv(uMVP, false, M4.mul(vp, model));
    gl.uniform1f(uAlpha, p.process==='reference' ? 0.25 : 1.0); gl.uniform1f(uBoost, boost);
    gl.bindVertexArray(item.gpu.vao); gl.drawArrays(gl.TRIANGLES, 0, item.gpu.count);
  }
  if (liveState.tether) {
    const [a, b] = liveState.tether;
    const pts = [a[0],a[1],a[2], b[0],b[1],b[2]];
    const cols = [1.0,0.58,0.12, 1.0,0.88,0.25];
    const s = Math.max(2.0, radius*0.045);
    for (const c of [a, b]) {
      pts.push(c[0]-s,c[1],c[2], c[0]+s,c[1],c[2], c[0],c[1]-s,c[2], c[0],c[1]+s,c[2], c[0],c[1],c[2]-s, c[0],c[1],c[2]+s);
      for (let k=0;k<6;k++) cols.push(1.0, 0.72, 0.15);
    }
    gl.bindVertexArray(tetherVao);
    gl.bindBuffer(gl.ARRAY_BUFFER, tPosBuf); gl.bufferSubData(gl.ARRAY_BUFFER, 0, new Float32Array(pts));
    gl.bindBuffer(gl.ARRAY_BUFFER, tColBuf); gl.bufferSubData(gl.ARRAY_BUFFER, 0, new Float32Array(cols));
    gl.uniformMatrix4fv(uModel, false, M4.ident()); gl.uniformMatrix4fv(uMVP, false, vp);
    gl.uniform1f(uAlpha, 1.0); gl.uniform1i(uUnlit, 1); gl.disable(gl.DEPTH_TEST);
    gl.drawArrays(gl.LINES, 0, pts.length/3); gl.enable(gl.DEPTH_TEST);
  }
  requestAnimationFrame(render);
}
requestAnimationFrame(render);
</script>
</body>
</html>
"""


_MAX_COMMAND = 64 * 1024
# Shares of the travel of a driver with two stops, and simulated seconds.
_END_ZONE = .05  # Auto that starts this close to the far stop goes back first
_RAMP_S = .15  # from rest to full speed. Below about .05 a turn looks like a hit
_STALL_S = .3  # without motion, then Auto turns round or the joint counts as settled


def _number(value, field):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError(f"{field} must be a finite number")
    return float(value)


def _point(value, field, model):
    if not isinstance(value, list) or len(value) != 3:
        raise ValueError(f"{field} must be an array of three numbers")
    point = np.array([_number(x, field) for x in value]) / 1000
    # Coordinates are in metres here. Leave room around the initial assembly
    # for lifting and tossing, but reject distant anchors before the Jacobian.
    if math.dist(point, model.stat.center) > max(0.5, 5 * model.stat.extent):
        raise ValueError(f"{field} is too far from the model")
    return point


def _error(message, code="bad_request"):
    return (400 if code == "bad_request" else 409), dict(ok=False, code=code, error=message)


def _reply(handler, status, payload):
    raw = json.dumps(payload, allow_nan=False, separators=(",", ":")).encode()
    handler.send_response(status)
    handler.send_header("Content-Type", "application/json")
    handler.send_header("Content-Length", str(len(raw)))
    handler.end_headers()
    handler.wfile.write(raw)


def _enqueue(q, message):
    try:
        q.put_nowait(message)
    except queue.Full:
        try:
            q.get_nowait()
        except queue.Empty:
            pass  # The subscriber drained it between put and get.
        q.put_nowait(message)


class LivePhysicsEngine:
    """One shared simulation. All model/data access is serialized under _condition."""

    def __init__(self, project: Path, *, mode="auto", assembled=True, friction=0.65, free_base=False):
        import mujoco

        if mode not in ("auto", "mechanism", "free"):
            raise ValueError("Expected auto, mechanism or free")
        if _number(friction, "friction") < 0:
            raise ValueError("friction must be non-negative")
        self.scene = physics.load_scene(Path(project).resolve())
        if mode == "auto":
            mode = "mechanism" if physics.has_mechanism(self.scene) else "free"
        self.mode = mode
        self.free_base = bool(free_base and mode == "mechanism")
        self._mj = mujoco
        self._condition = threading.Condition()
        self._subscribers = set()
        self._closed = False
        self._thread = None
        self._stop_server = None
        self._paused = self._driving = False
        self._rpm = self._grab = None
        self._sweep = self._settled = None
        self._still = 0.
        self._gravity = self._torque = self._grab_n = self._impulse = 0.
        self._seq = 0
        self._last_time = None
        self._accumulator = 0.
        self._tmp = tempfile.TemporaryDirectory(prefix="o3d_live_mj_")
        try:
            path = Path(self._tmp.name)
            if mode == "mechanism":
                self.sim = physics.build_mechanism(self.scene, path, friction=friction,
                                                   free_base=self.free_base)
                self._movable = {}
                for p in self.scene["parts"]:
                    if p["process"] != "reference" and (p.get("motion") or self.free_base):
                        bid = int(self.sim.model.geom("g_" + p["id"]).bodyid[0])
                        if bid:
                            self._movable[p["id"]] = bid
            else:
                self.sim = physics._build_free(self.scene, path, friction=friction,
                                               assembled=assembled, height_mm=15.)
                self._movable = {pid: bid for pid, (bid, _) in self.sim.bodies.items()}
            self.model, self.data = self.sim.model, self.sim.data
            self._latest = self._state()
        except BaseException:
            self._tmp.cleanup()
            raise

    def info(self) -> dict:
        with self._condition:
            driver, joints = None, []
            if self.mode == "mechanism":
                j = self.sim.driver
                driver = dict(joint=j["name"], part=j["part"], type=j["type"],
                              strokeQ=j["Q"] * j["scale"])
                joints = physics._joint_report(self.sim)
            return dict(available=not self._closed, engine=f"MuJoCo {self._mj.__version__}",
                        mode=self.mode, freeBase=self.free_base, zShiftMm=self.sim.z_shift_mm,
                        driver=driver, joints=joints, movable=list(self._movable), warnings=list(self.sim.warnings),
                        settled=self._settled)

    def start(self) -> None:
        with self._condition:
            if self._closed or self._thread is not None:
                return
            self._thread = threading.Thread(target=self._run, name="MuJoCo live", daemon=True)
            self._thread.start()

    def close(self) -> None:
        with self._condition:
            if self._closed:
                return
            self._closed = True
            for q in self._subscribers:
                _enqueue(q, "")
            self._subscribers.clear()
            self._condition.notify_all()
        if self._thread is not None:
            self._thread.join()
        self._tmp.cleanup()

    def subscribe(self) -> "queue.Queue[str]":
        with self._condition:
            q = queue.Queue(maxsize=4)
            if self._closed:
                q.put_nowait("")
                return q
            if not self._subscribers:
                self._last_time = time.monotonic()
                self._accumulator = 0.
            self._subscribers.add(q)
            self._condition.notify_all()
            return q

    def unsubscribe(self, q) -> None:
        with self._condition:
            self._subscribers.discard(q)
            if not self._subscribers:
                self._last_time = None
                self._condition.notify_all()

    def latest(self) -> dict:
        with self._condition:
            self._expire_grab()
            return copy.deepcopy(self._latest)

    def _anchor(self):
        bid = self._grab["bid"]
        return self.data.xpos[bid] + self.data.xmat[bid].reshape(3, 3) @ self._grab["local"]

    def _state(self):
        if self.mode == "mechanism":
            state = physics.mechanism_state(self.sim, self.scene)
        else:
            self._mj.mj_kinematics(self.model, self.data)
            state = dict(poses=physics._free_poses(self.sim, self.scene), joints={}, phase=0., rpm=0.)
        tether = None
        if self._grab:
            tether = [(self._anchor() * 1000).tolist(), (self._grab["target"] * 1000).tolist()]
        if self.mode == "mechanism":
            tilt = physics._quat_tilt_deg(self.data.body("base").xquat) if self.free_base else 0.
        else:
            tilt = max(physics._quat_tilt_deg(q) for q in self.data.xquat)
        if self._settled:
            state["settled"] = self._settled
        return dict(v=3, seq=self._seq, t=round(self.data.time, 6), mode=self.mode,
                    paused=self._paused, driving=self._driving, **state, torqueNm=self._torque,
                    grabN=self._grab_n, contactN=physics._contact_force(self.model, self.data),
                    tilt=tilt, gravityTilt=self._gravity, tether=tether)

    def _expire_grab(self):
        if self._grab and time.monotonic() - self._grab["updated"] >= 2:
            self._grab, self._grab_n = None, 0.
            self._latest = self._state()

    def command(self, payload: dict) -> tuple[int, dict]:
        try:
            if not isinstance(payload, dict) or not isinstance(payload.get("cmd"), str):
                raise ValueError("Expected a JSON object with a command")
            if len(json.dumps(payload, ensure_ascii=False, allow_nan=False,
                              separators=(",", ":")).encode()) > _MAX_COMMAND:
                raise ValueError("Command exceeds 64 KB")
            with self._condition:
                if self._closed:
                    return _error("Simulation closed", "not_applicable")
                self._expire_grab()
                error = self._apply_command(payload)
                if error:
                    return error
                self._latest = self._state()
                self._condition.notify_all()
                return 200, dict(ok=True, mode=self.mode)
        except (ValueError, TypeError, OverflowError, RecursionError) as exc:
            return _error(str(exc))

    def _apply_command(self, p):
        cmd = p["cmd"]
        mechanism = self.mode == "mechanism"
        if cmd == "grab_start":
            point = _point(p.get("world_mm"), "world_mm", self.model)
            pid = p.get("part")
            if not isinstance(pid, str) or not pid:
                raise ValueError("Expected part id")
            if pid not in self._movable:
                return _error("Part cannot be grabbed", "not_movable")
            bid = self._movable[pid]
            local = self.data.xmat[bid].reshape(3, 3).T @ (point - self.data.xpos[bid])
            self._grab = dict(bid=bid, local=local, target=point, updated=time.monotonic())
            self._grab_n = 0.
        elif cmd == "grab_move":
            point = _point(p.get("target_mm"), "target_mm", self.model)
            if self._grab:
                self._grab.update(target=point, updated=time.monotonic())
        elif cmd == "grab_end":
            self._grab, self._grab_n = None, 0.
        elif cmd == "flick":
            direction = _number(p.get("dir", 1), "dir")
            scale = _number(p.get("scale", 1), "scale")
            if direction not in (-1, 1) or not 0.1 <= scale <= 5:
                raise ValueError("Expected dir ±1 and scale 0.1–5")
            if self._paused:
                self._paused = False
                self._accumulator = 0.
                if self._subscribers:
                    self._last_time = time.monotonic()
            if mechanism:
                # Refresh bias for the current pose, including a just-changed tilt.
                physics.update_couplings(self.sim)
                self._mj.mj_forward(self.model, self.data)
                self._impulse += scale * physics._flick_impulse(self.sim, direction)
            else:
                for adr in self.model.jnt_dofadr:
                    self.data.qvel[adr:adr+6] += direction * scale * np.array([.38, 0, .25, 0, 5., 0])
        elif cmd in ("drive", "pause"):
            if type(p.get("value")) is not bool:
                raise ValueError("Expected boolean value")
            if cmd == "pause":
                self._paused = p["value"]
                self._accumulator = 0.
                if self._subscribers:
                    self._last_time = time.monotonic()
            else:
                rpm = _number(p["rpm"], "rpm") if "rpm" in p else None
                if not mechanism or (rpm is not None and self.sim.driver["type"] != "hinge"):
                    return _error("Drive or RPM unavailable for this model", "not_applicable")
                if p["value"] and rpm is None and self.sim.driver["limited"]:
                    if not self._sweep:
                        self._sweep = dict(dir=-1 if self._phase() >= 1 - _END_ZONE else 1, rate=0., stalled=0.)
                else:
                    self._sweep = None
                self._driving, self._rpm = p["value"], rpm
                if p["value"] and self._paused:
                    self._paused = False
                    self._accumulator = 0.
                    if self._subscribers:
                        self._last_time = time.monotonic()
                self._moved()
        elif cmd == "tilt":
            degrees = _number(p.get("degrees"), "degrees")
            if not -90 <= degrees <= 90:
                raise ValueError("Expected degrees in [-90, 90]")
            self._gravity = degrees
            physics._set_gravity(self.model, degrees)
            self._moved()
        elif cmd in ("reset", "drop"):
            height = 0.
            if cmd == "drop":
                height = _number(p.get("height", 45), "height")
                if height < 0 or height / 1000 > self._mj.mjMAXVAL:
                    raise ValueError("Invalid drop height")
                if mechanism and not self.free_base:
                    return _error("Drop requires a free base", "not_applicable")
            else:
                self._gravity = 0.
                physics._set_gravity(self.model, 0.)
            self._grab = self._rpm = self._sweep = None
            self._driving = self._paused = False
            self._moved()
            self._accumulator = 0.
            if self._subscribers:
                self._last_time = time.monotonic()
            self._impulse = self._torque = self._grab_n = 0.
            self._mj.mj_resetData(self.model, self.data)
            for i, kind in enumerate(self.model.jnt_type):
                if kind == self._mj.mjtJoint.mjJNT_FREE:
                    self.data.qpos[self.model.jnt_qposadr[i] + 2] += height / 1000
            if mechanism:
                physics.update_couplings(self.sim)
            self._mj.mj_forward(self.model, self.data)
        elif cmd == "stop" and self._stop_server is not None:
            self._stop_server.set()
        else:
            raise ValueError("Unknown command")

    def _spring(self):
        bid = self._grab["bid"]
        anchor = self._anchor()
        # MuJoCo cvel is based at the subtree COM. A point Jacobian also
        # handles hinges offset from the CAD origin and a moving parent.
        jac = np.empty((3, self.model.nv))
        self._mj.mj_jac(self.model, self.data, jac, None, anchor, bid)
        velocity = jac @ self.data.qvel
        mass = self.model.body_mass[bid]
        force = mass * (180 * (self._grab["target"] - anchor) - 22 * velocity)
        # Support the weight at the COM so an off-centre grab adds no spurious torque.
        support = np.array([0., 0., -mass * self.model.opt.gravity[2]])
        magnitude = math.hypot(*(force + support))
        self._grab_n = min(magnitude, float(mass) * 9.81 * 15)
        if magnitude > self._grab_n:
            force *= self._grab_n / magnitude
            support *= self._grab_n / magnitude
        self.data.qfrc_applied[:] = jac.T @ force
        self._mj.mj_applyFT(self.model, self.data, support, np.zeros(3), self.data.xipos[bid], bid,
                            self.data.qfrc_applied)

    def _phase(self):
        """0 at the start of the driver's travel, 1 at its far end."""
        j = self.sim.driver
        return float(self.data.qpos[j["qadr"]]) / j["Q"]

    def _sweep_speed(self):
        """Auto between two stops. Brake so that the joint comes to rest at the stop, then go back."""
        j, sweep, dt = self.sim.driver, self._sweep, self.model.opt.timestep
        cruise = j["speed"] / j["Q"]
        phase, rate = self._phase(), float(self.data.qvel[j["dof"]]) / j["Q"]
        ahead = 1 - phase if sweep["dir"] > 0 else phase
        toward = max(0., sweep["rate"] * sweep["dir"])
        # A hand that holds the part is no stall. The drive waits for it.
        stuck = not self._grab and rate * sweep["dir"] < .1 * cruise
        sweep["stalled"] = sweep["stalled"] + dt if stuck else 0.
        if ahead <= toward**2 * _RAMP_S / (2 * cruise) or sweep["stalled"] >= _RAMP_S + _STALL_S:
            sweep.update(dir=-sweep["dir"], stalled=0.)
        change = cruise * dt / _RAMP_S
        sweep["rate"] += max(-change, min(change, sweep["dir"] * cruise - sweep["rate"]))
        return sweep["rate"] * j["Q"]

    def _moved(self):
        self._still, self._settled = 0., None

    def _watch_rest(self):
        """Say where gravity holds a joint that did not stay at its start."""
        j = self.sim.driver
        if not j["limited"]:
            return
        if self._driving or self._grab or abs(self.data.qvel[j["dof"]]) > (.05 if j["type"] == "hinge" else .015):
            return self._moved()
        before, self._still = self._still, self._still + self.model.opt.timestep
        phase = self._phase()
        if before < _STALL_S <= self._still and phase > _END_ZONE and physics._gravity_holds(self.sim):
            spec = self.scene["driver"]
            value = round(phase * spec["span"], 0 if spec["unit"] == "°" else 1)
            at = f"{value:g}{'' if spec['unit'] == '°' else ' '}{spec['unit']}"
            self._settled = dict(at=at, text=f"Settled at {at} under gravity")

    def _step(self):
        self.data.qfrc_applied[:] = 0
        if self._grab:
            self._mj.mj_kinematics(self.model, self.data)
            self._mj.mj_comPos(self.model, self.data)
            self._spring()
        if self.mode == "mechanism":
            self._torque = 0.
            if self._driving:
                speed = self._sweep_speed() if self._sweep else None
                self._torque = physics._drive_force(self.sim, self._rpm, speed)
            if self._impulse:
                if not self._driving:
                    self._torque = physics._driver_bias(self.sim)
                self._torque += self._impulse / self.model.opt.timestep
            self._impulse = 0.
            physics._step_mechanism(self.sim, self._torque)
            self._watch_rest()
        else:
            self._mj.mj_step(self.model, self.data)

    def _advance(self, elapsed):
        """Consume whole steps only. Preserve the fractional step across frames."""
        dt = self.model.opt.timestep
        self._accumulator = min(.05, self._accumulator + elapsed)
        count = int((self._accumulator + 1e-12) / dt)
        self._accumulator -= count * dt
        # Keep a single-step flick visible for its publication interval.
        pulse = None
        for _ in range(count):
            flick = self._impulse != 0.
            self._step()
            if flick:
                pulse = self._torque
        if pulse is not None:
            self._torque = pulse

    @physics._no_log_file()
    def _run(self):
        while True:
            try:
                self._stream()
                return
            except Exception:
                # A bad integration step or unserializable frame must not
                # strand connected clients with a dead simulation thread.
                logging.exception("Live physics frame failed, resetting simulation")
                with self._condition:
                    if self._closed:
                        return
                    try:
                        self._apply_command({"cmd": "reset"})
                    except Exception:
                        logging.exception("Live physics reset failed")
                        self._paused = True
                    self._condition.wait(.05)

    def _stream(self):
        next_frame = 0.
        with self._condition:
            while not self._closed:
                self._expire_grab()
                if not self._subscribers:
                    next_frame = 0.
                    timeout = max(0., self._grab["updated"] + 2 - time.monotonic()) if self._grab else None
                    self._condition.wait(timeout)
                    continue
                now = time.monotonic()
                if now < next_frame:
                    self._condition.wait(next_frame - now)
                    continue
                if not self._paused:
                    self._advance(now - self._last_time)
                self._last_time = now
                self._seq += 1
                state = self._state()
                message = json.dumps(state, allow_nan=False, separators=(",", ":"))
                self._latest = state
                for q in self._subscribers:
                    _enqueue(q, message)
                next_frame = (next_frame or now) + 1 / 60
                # Release the lock even when a complex model overruns its frame.
                if next_frame <= time.monotonic():
                    next_frame = time.monotonic() + .001
                    self._condition.wait(.001)

    def serve_sse(self, handler: BaseHTTPRequestHandler) -> None:
        handler.send_response(200)
        handler.send_header("Content-Type", "text/event-stream")
        handler.send_header("Cache-Control", "no-cache")
        handler.send_header("X-Accel-Buffering", "no")
        handler.send_header("Connection", "close")
        handler.end_headers()
        handler.close_connection = True
        self.start()
        with self._condition:
            q = self.subscribe()
            initial = json.dumps(self.latest(), allow_nan=False, separators=(",", ":"))
        try:
            handler.wfile.write(f"data: {initial}\n\n".encode())
            handler.wfile.flush()
            while not self._closed:
                try:
                    message = q.get(timeout=.5)
                    if not message:
                        break
                    handler.wfile.write(f"data: {message}\n\n".encode())
                except queue.Empty:
                    handler.wfile.write(b": keepalive\n\n")
                handler.wfile.flush()
        except OSError:
            pass
        finally:
            self.unsubscribe(q)

    def serve_cmd(self, handler: BaseHTTPRequestHandler) -> None:
        try:
            size = int(handler.headers.get("Content-Length", "0"))
            if not 0 < size <= _MAX_COMMAND or handler.headers.get("Transfer-Encoding"):
                handler.close_connection = True
                raise ValueError("Expected JSON up to 64 KB")
            raw = handler.rfile.read(size)
            if len(raw) != size:
                raise ValueError("Incomplete command")
            payload = json.loads(raw.decode("utf-8"))
        except (ValueError, RecursionError) as exc:
            _reply(handler, *_error(str(exc)))
            return
        _reply(handler, *self.command(payload))


def _page(engine):
    parts = []
    bounds = []
    for p in engine.scene["parts"]:
        mesh = p["mesh"]
        bounds.append(mesh.bounds)
        v, f = _decimate_if_needed(mesh.vertices, mesh.faces)
        parts.append(dict(id=p["id"], color=p["color"], process=p["process"], **_pack_mesh(v, f)))
    low = np.min(bounds, axis=0)[0]
    high = np.max(bounds, axis=0)[1]
    title = engine.scene["title"]
    init = dict(engine.info(), title=title, parts=parts, center=((low + high) / 2).tolist(),
                radius=float(np.linalg.norm(high - low)) * .65)
    encoded = json.dumps(init, ensure_ascii=False, separators=(",", ":")).replace("<", r"\u003c")
    return LIVE_HTML.replace("@@TITLE@@", html_lib.escape(title)).replace("@@DATA@@", encoded).encode()


def serve_live_physics(project, port=0, assembled=True, friction=0.65, mode="auto", free_base=False) -> None:
    live = Live(Path(project).resolve())
    live.root.mkdir(parents=True, exist_ok=True)
    info_path = live.root / "physics_server.json"
    stop_flag = live.root / "physics_stop"
    remove(stop_flag)
    engine = LivePhysicsEngine(project, mode=mode, assembled=assembled, friction=friction,
                               free_base=free_base)
    stop = engine._stop_server = threading.Event()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, format, *args):
            pass

        def do_GET(self):
            path = self.path.partition("?")[0]
            if path == "/ping":
                _reply(self, 200, dict(app="open3dbuilds-live-physics", engine=engine._mj.__version__))
            elif path == "/physics/info":
                _reply(self, 200, engine.info())
            elif path in ("/stream", "/physics/stream"):
                engine.serve_sse(self)
            elif path == "/":
                self.send_response(200)
                self.send_header("Content-Type", "text/html; charset=utf-8")
                self.send_header("Content-Length", str(len(page)))
                self.end_headers()
                self.wfile.write(page)
            else:
                self.send_error(404)

        def do_POST(self):
            if self.path.partition("?")[0] not in ("/cmd", "/physics/cmd"):
                self.send_error(404)
                return
            origin = self.headers.get("Origin")
            if origin and origin != "http://" + self.headers.get("Host", ""):
                self.send_error(403)
                return
            engine.serve_cmd(self)

    try:
        page = _page(engine)
        with ThreadingHTTPServer(("127.0.0.1", port), Handler) as httpd:
            actual_port = httpd.server_port
            write_private(info_path, dict(pid=os.getpid(), port=actual_port,
                                          url=f"http://127.0.0.1:{actual_port}/",
                                          engine=engine.info()["engine"]))
            engine.start()
            httpd.timeout = .2
            while not stop.is_set() and not stop_flag.exists():
                httpd.handle_request()
    finally:
        engine.close()
        if (read_json(info_path) or {}).get("pid") == os.getpid():
            remove(info_path)
        remove(stop_flag)
