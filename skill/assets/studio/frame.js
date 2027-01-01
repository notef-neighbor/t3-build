// Numbers under the model in Try it -----------------------------------------------------------
function setText(id, text) {
  const el = document.getElementById(id);
  if (el && el.textContent !== text) el.textContent = text;
}
const fixed = (x, digits) => { const s = (x || 0).toFixed(digits); return Number(s) === 0 ? (0).toFixed(digits) : s; };
// The engine knows the joint that is driven. Without it the design has to tell.
const shownDrive = () => !mj.on ? driveKind : mj.info.driver?.type === 'slide' ? 'slide' : driveKind === 'tilt' ? 'tilt' : 'spin';
const travel = j => !j ? '–' : j.type === 'slide' ? `${fixed(j.q, 1)} mm` : shownDrive() === 'tilt' ? `${fixed(j.q, 0)}°` : fixed(j.q / 360, 2);
function effort(x, slide) {
  if (slide) return `${fixed(x, 2)} N`;
  return Math.abs(x || 0) < 0.01 ? `${fixed(x * 1000, 2)} mN·m` : `${fixed(x, 3)} N·m`;
}
const PULLS = { slide: 'to slide', tilt: 'to tilt', spin: 'to spin' };
function dragHint(p) {
  if (JAPANESE) return `${p.label}をドラッグして動かす`;
  const joint = mj.on ? Object.values(mj.state.joints || {}).find(j => j.part === p.id) : null;
  const slides = joint ? joint.type === 'slide' : !p.motion?.degrees && slideLen(p.motion) > 0;
  return `Drag ${p.label} ${!tryIsMech() ? 'to move' : PULLS[slides ? 'slide' : shownDrive() === 'tilt' ? 'tilt' : 'spin']}`;
}
function tick(phase, moving) {
  const idx = Math.floor(phase * 36);
  if (idx !== lastTickIdx) { lastTickIdx = idx; if (moving) playClick(); }
}
// A connecting rod only swings (ratio 0) and a joint with ratio 1 repeats the drive. A gear in between is what `Driven` means.
function drivenJoint(joints) {
  const close = (a, b) => Math.abs(a - b) < 1e-6;
  const geared = (mj.info?.joints || []).find(({ name, ratio }) => {
    const j = joints[name];
    return j && !j.driver && j.type !== 'slide' && Number.isFinite(ratio) && !close(ratio, 0) && !close(ratio, 1);
  });
  return geared && joints[geared.name];
}
function updateLiveHud() {
  const s = mj.state;
  setText('try-f', `${fixed(s.grabN, 2)} N`);
  setText('try-pause', ui(s.paused ? 'Resume' : 'Pause'));
  if (s.mode === 'robot') updateRobotHud(s);
  if (s.mode !== 'mechanism') {
    setText('try-tilt', `${fixed(s.tilt, 1)}°`);
    setText('try-imp', `${fixed(s.contactN, 2)} N`);
    return;
  }
  const joints = Object.values(s.joints), drv = joints.find(j => j.driver), others = joints.filter(j => !j.driver);
  setText('try-c1', travel(drv));
  setText('try-c2', travel(drivenJoint(s.joints) || others.find(j => j.type !== 'slide') || others[0]));
  setText('try-rpm', drv?.type === 'slide' ? `${fixed(drv.qd, 0)} mm/s` : `${fixed(s.rpm, 0)} RPM`);
  setText('try-torque', effort(s.torqueNm, drv?.type === 'slide'));
  setText('try-auto', ui(s.driving ? 'Stop' : 'Auto'));
  tick(s.phase || 0, true);
}

// 3D -> 2D projection for floating callouts --------------------------------------------------
function project2D(vp, pt, cssW, cssH) {
  const x=pt[0], y=pt[1], z=pt[2];
  const cx = vp[0]*x + vp[4]*y + vp[8]*z + vp[12];
  const cy = vp[1]*x + vp[5]*y + vp[9]*z + vp[13];
  const cw = vp[3]*x + vp[7]*y + vp[11]*z + vp[15];
  if (cw <= 0.1) return null;
  return [(cx/cw * 0.5 + 0.5) * cssW, (0.5 - cy/cw * 0.5) * cssH];
}

function drawDynLines(vp, pts, cols) {
  if (!pts.length) return;
  gl.bindVertexArray(dynLineVao);
  if (pts.length > dynLineCap) {
    dynLineCap = Math.max(pts.length, dynLineCap * 2);
    gl.bindBuffer(gl.ARRAY_BUFFER, dynPosBuf); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(dynLineCap), gl.DYNAMIC_DRAW);
    gl.bindBuffer(gl.ARRAY_BUFFER, dynNorBuf); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(dynLineCap).fill(1), gl.STATIC_DRAW);
    gl.bindBuffer(gl.ARRAY_BUFFER, dynColBuf); gl.bufferData(gl.ARRAY_BUFFER, new Float32Array(dynLineCap), gl.DYNAMIC_DRAW);
  }
  gl.bindBuffer(gl.ARRAY_BUFFER, dynPosBuf); gl.bufferSubData(gl.ARRAY_BUFFER, 0, new Float32Array(pts));
  gl.bindBuffer(gl.ARRAY_BUFFER, dynColBuf); gl.bufferSubData(gl.ARRAY_BUFFER, 0, new Float32Array(cols));
  gl.uniformMatrix4fv(U.model, false, M4.ident());
  gl.uniformMatrix4fv(U.mvp, false, vp);
  gl.uniform1i(U.mode, 1); gl.uniform1f(U.alpha, 1.0);
  gl.disable(gl.DEPTH_TEST);
  gl.drawArrays(gl.LINES, 0, pts.length / 3);
  gl.enable(gl.DEPTH_TEST);
}

function moveExplode(dt) {
  if (explodeGoal === null) return;
  explodeAmt += (explodeGoal - explodeAmt) * (1 - Math.exp(-dt / 0.13));
  if (REDUCED.matches || Math.abs(explodeGoal - explodeAmt) < 0.004) {
    explodeAmt = explodeGoal; explodeGoal = null;
    if (explodeAmt) fitWidth();
  }
  const slider = document.getElementById('sl-exp');
  if (slider) slider.value = explodeAmt * 100;
  setText('val-exp', `${Math.round(explodeAmt * 100)}%`);
}

// Labels over the model. The first ones stay closest to their point, later ones take the nearest free place.
const LABEL_GAP = 4, TOOLBAR_H = 52;
const keepClear = [], CLEAR_PX = 13; // places that no label may cover, and how far around them, such as the ball of the force arrow
// A label whose place itself has to be seen stands off: this far above it and to one side, -1 or 1, with a thin line between them.
const OFF_PX = [22, 34], LINE_GAP = 7; // px. The line ends before the place, so that it covers nothing of it
const label = (cls, text, [x, y], side = 0) => `<div class="callout ${cls}" data-x="${x.toFixed(1)}" data-y="${y.toFixed(1)}" data-side="${side}" style="left:0;top:0;transform:none">${esc(text)}</div>`;
// From a place to the nearest edge of a box.
const wayTo = ([x, y], box) => [Math.max(box.x, Math.min(x, box.x + box.w)) - x, Math.max(box.y, Math.min(y, box.y + box.h)) - y];
function drawLead([x, y], box) {
  const way = wayTo([x, y], box), long = Math.hypot(...way);
  if (long <= LINE_GAP) return;
  const line = document.createElement('i'), start = LINE_GAP / long;
  line.className = 'lead';
  Object.assign(line.style, { left: `${x + way[0] * start}px`, top: `${y + way[1] * start}px`, width: `${long - LINE_GAP}px`, transform: `rotate(${Math.atan2(way[1], way[0])}rad)` });
  document.getElementById('callouts').prepend(line);
}
function placeLabels(cssW, cssH) {
  const els = [...document.querySelectorAll('#callouts [data-x]')];
  if (!els.length) return;
  const drawer = document.getElementById('drawer'), covers = drawerOpen, sheet = cssW <= 560;
  const right = (covers && !sheet ? drawer.offsetLeft : cssW) - 6;
  const bottom = (covers && sheet ? drawer.offsetTop : document.getElementById('dock-wrap').offsetTop) - 6;
  const placed = keepClear.map(([x, y, r = CLEAR_PX]) => ({ x: x - r, y: y - r, w: 2 * r, h: 2 * r }));
  for (const [el, w, h] of els.map(el => [el, el.offsetWidth, el.offsetHeight])) {
    const at = [Number(el.dataset.x), Number(el.dataset.y)], side = Number(el.dataset.side);
    const wanted = [Math.max(6, Math.min(at[0] - w / 2 + side * (w / 2 + OFF_PX[0]), right - w)),
      Math.max(TOOLBAR_H, Math.min(at[1] - (side ? h + OFF_PX[1] : h * 1.25), bottom - h))];
    const fits = ([x, y]) => x >= 6 && x <= right - w && y >= TOOLBAR_H && y <= bottom - h
      && !placed.some(p => x < p.x + p.w + LABEL_GAP && p.x < x + w + LABEL_GAP && y < p.y + p.h + LABEL_GAP && p.y < y + h + LABEL_GAP);
    // Otherwise just beside what is there already, as near to its point as it gets. Rounding must not make the two touch.
    const gap = LABEL_GAP + 0.01, xs = [wanted[0], ...placed.flatMap(p => [p.x - w - gap, p.x + p.w + gap])], ys = [wanted[1], ...placed.flatMap(p => [p.y - h - gap, p.y + p.h + gap])];
    const away = ([x, y]) => Math.hypot(...wayTo(at, { x, y, w, h })) + 0.1 * Math.hypot(x - wanted[0], y - wanted[1]);
    const beside = () => xs.flatMap(x => ys.map(y => [x, y])).filter(fits).sort((a, b) => away(a) - away(b))[0];
    const [x, y] = (fits(wanted) ? wanted : beside()) || wanted;
    placed.push({ x, y, w, h });
    el.style.left = x + 'px'; el.style.top = y + 'px';
    if (side) drawLead(at, { x, y, w, h });
  }
}

// What stands out is tinted, the darker its own color the more, because black would stay black with any light on it.
const GLOW = [1.0, 0.56, 0.28], GLOW_SHARE = [0.25, 0.8]; // share of GLOW in a white and in a black part. Below 0.6 a black one is lost
const RIM = [1.0, 0.86, 0.62], RIM_PX = 2.5; // the bright line around the chosen part. 2 to 4 is sensible
const RIM_WAYS = Array.from({ length: 8 }, (_, i) => [Math.cos(i * Math.PI / 4), Math.sin(i * Math.PI / 4)]);
function glowOf(p) {
  const light = V3.dot(hexRgb(p.color), [0.2126, 0.7152, 0.0722]);
  return [...GLOW, GLOW_SHARE[1] + (GLOW_SHARE[0] - GLOW_SHARE[1]) * Math.sqrt(light)];
}
// The chosen part in one bright color, a little shifted to every side. The part itself is drawn over it afterwards.
function drawRim(item, mvp, cssW, cssH) {
  gl.uniform1i(U.mode, 0); gl.uniform1f(U.alpha, 1); gl.uniform1f(U.boost, 0.5); gl.uniform4f(U.tint, ...RIM, 1);
  gl.bindVertexArray(item.gpu.vao);
  for (const [x, y] of RIM_WAYS) {
    gl.uniformMatrix4fv(U.mvp, false, M4.mul(M4.translate(2 * RIM_PX * x / cssW, 2 * RIM_PX * y / cssH, 0), mvp));
    gl.drawArrays(gl.TRIANGLES, 0, item.gpu.count);
  }
  gl.uniformMatrix4fv(U.mvp, false, mvp); gl.uniform4f(U.tint, 0, 0, 0, 0);
}
// While a joint or a part is chosen, it stands out and all others fade, so that one sees what moves together or where it is.
const JOINT_DIM = 0.42;
function jointStyle(p, style) {
  const lit = activeTab === 'editor' && litPartId;
  if (!style || !(lit || selectedJointName) || (activeTab !== 'editor' && activeTab !== 'try')) return style;
  if (lit === p.id) return { ...style, terra: true, alpha: 1, ghost: false, boost: style.boost + 0.16, edge: 1, tint: glowOf(p), rim: true };
  if (highlightedPartIds.has(p.id)) return { ...style, terra: true, boost: style.boost + 0.14, edge: 0.95, tint: glowOf(p) };
  return { ...style, alpha: Math.min(style.alpha, JOINT_DIM), ghost: true, boost: style.boost - 0.06, edge: 0.2 };
}

// Main Render Loop --------------------------------------------------------------------------
let lastTick = performance.now();
function drawFrame(now) {
  const dt = Math.min(0.05, Math.max(0.001, (now - lastTick) / 1000));
  followPanel();
  if (bedRun.play) {
    bedRun.t = Math.min(1, bedRun.t + (now - lastTick) / 1000 / PRINT_SECONDS);
    if (bedRun.t >= 1) bedRun.play = false;
    updatePrintRow();
  }
  lastTick = now;
  moveExplode(dt);

  if (cam.goal) {
    const u = Math.min(1, (now - cam.goal.t0) / 420);
    const e = 1 - Math.pow(1 - u, 3);
    for (let k=0;k<3;k++) cam.target[k] += (cam.goal.target[k] - cam.target[k]) * e * 0.28;
    cam.dist += (cam.goal.dist - cam.dist) * e * 0.28;
    if (u >= 1) { Object.assign(cam, { target: [...cam.goal.target], dist: cam.goal.dist, goal: null }); }
  }

  // Advance mechanism or 6-DOF live physics
  if (activeTab === 'try' && extReplay.on) { stepReplay(dt); updateReplayRow(); }
  else if (activeTab === 'try' && mj.on) updateLiveHud();
  else if (activeTab === 'try' && hasMech) {
    const drv = DATA.driver, span = driveSpan;
    if (!mech.grab) {
      if (mech.auto) mech.t += (dt / Math.max(drv.seconds || 10, 1)) * mech.dir;
      else if (Math.abs(mech.vel) > 1e-4) {
        mech.t += mech.vel * dt;
        const tau = Math.max(0.3, (drv.spin?.tau || 0.5) * 2.4);
        mech.vel *= Math.exp(-dt / tau);
      }
      if (drv.loop) mech.t = ((mech.t % 1) + 1) % 1;
      else if (mech.t <= 0 || mech.t >= 1) {
        mech.t = mech.t <= 0 ? 0 : 1; mech.vel = 0;
        if (mech.auto) mech.dir = mech.t ? -1 : 1;
      }
      tick(mech.t, mech.auto || Math.abs(mech.vel) > 0.04);
    }
    const instVel = mech.grab ? mech.grab.smoothVel : mech.auto ? (mech.dir / Math.max(drv.seconds || 10, 1)) : mech.vel;
    const turnsIn = mech.t * (span / 360);
    const outPart = DATA.parts.find(p => p.motion && p.motion.degrees && Math.abs(p.motion.degrees) !== span);
    const turnsOut = outPart ? mech.t * (Math.abs(outPart.motion.degrees) / 360) : turnsIn;
    setText('try-c1', driveKind === 'slide' ? `${(mech.t * span).toFixed(1)} mm` : driveKind === 'tilt' ? `${(mech.t * span).toFixed(0)}°` : turnsIn.toFixed(1));
    setText('try-c2', turnsOut.toFixed(1));
    setText('try-rpm', driveKind === 'slide' ? `${Math.abs(instVel * span).toFixed(0)} mm/s` : `${Math.abs(instVel * span / 360 * 60).toFixed(0)} RPM`);
    setText('try-auto', ui(mech.auto ? 'Pause' : 'Auto'));
  } else if (activeTab === 'try' && !hasMech) {
    stepBody(dt);
    setText('try-f', `${(sim.grab ? sim.grab.forceN : 0).toFixed(2)} N`);
    setText('try-tilt', `${(sim.body ? Q.tiltDeg(sim.body.quat) : 0).toFixed(1)}°`);
    setText('try-imp', `${sim.peakImpactN.toFixed(2)} N`);
  }

  if (activeTab === 'try' && !extReplay.on) keepInSight(dt);
  stayAboveDesk();

  const dpr = Math.min(window.devicePixelRatio || 1, 2);
  const cssW = canvas.clientWidth, cssH = canvas.clientHeight;
  const w = Math.floor(cssW * dpr), h = Math.floor(cssH * dpr);
  if (canvas.width !== w || canvas.height !== h) { canvas.width = w; canvas.height = h; }
  gl.viewport(0, 0, w, h);

  // Background color: warm sunlit desk in Try it, deep obsidian in Editor/Stress/Build
  if (activeTab === 'try') gl.clearColor(0.24, 0.19, 0.15, 1.0);
  else gl.clearColor(0.067, 0.067, 0.063, 1.0);
  gl.clear(gl.COLOR_BUFFER_BIT | gl.DEPTH_BUFFER_BIT);
  gl.enable(gl.DEPTH_TEST);
  gl.enable(gl.BLEND);
  gl.blendFunc(gl.SRC_ALPHA, gl.ONE_MINUS_SRC_ALPHA);
  gl.useProgram(prog);

  const eye = getEye();
  const vp = cameraVp(w, h);
  gl.uniform3fv(U.eye, eye);
  gl.uniform3fv(U.oc, center);
  gl.uniform1f(U.orad, radius);
  gl.uniform1f(U.clip, 1e9);
  gl.uniform4f(U.cut, 0, 0, 0, 0);
  gl.uniform4f(U.tint, 0, 0, 0, 0);
  updateHand(now, dt);

  // Environment floor / grid / PEI bed
  if (activeTab === 'try') {
    gl.uniformMatrix4fv(U.model, false, M4.ident());
    gl.uniformMatrix4fv(U.mvp, false, vp);
    gl.uniform1i(U.mode, 2); gl.uniform1f(U.alpha, 1.0); gl.uniform1f(U.boost, 0);
    gl.bindVertexArray(deskPlane.vao); gl.drawArrays(gl.TRIANGLES, 0, deskPlane.count);
    // Metallic reference coin
    gl.uniform1i(U.mode, 0);
    gl.bindVertexArray(refCoin.vao); gl.drawArrays(gl.TRIANGLES, 0, refCoin.count);
  } else if (activeTab === 'build' && buildMode === 'bed') {
    gl.uniform1f(U.alpha, 1.0); gl.uniform1f(U.boost, 0);
    gl.uniform1f(U.clip, 1e9);
    const hotTrails = [];
    for (let i = 0; i < plateCount; i++) {
      const px = plateX(i);
      const at = M4.translate(px, 0, 0);
      gl.uniformMatrix4fv(U.model, false, at);
      gl.uniformMatrix4fv(U.mvp, false, M4.mul(vp, at));
      gl.uniform1i(U.mode, 0);
      gl.bindVertexArray(printerChassis.vao); gl.drawArrays(gl.TRIANGLES, 0, printerChassis.count);
      if (i === plateCount - 1) {
        gl.bindVertexArray(printerWorkMat.vao); gl.drawArrays(gl.TRIANGLES, 0, printerWorkMat.count);
      }
      gl.bindVertexArray(peiFrame.vao); gl.drawArrays(gl.TRIANGLES, 0, peiFrame.count);
      gl.uniform1i(U.mode, 3);
      gl.bindVertexArray(peiBed.vao); gl.drawArrays(gl.TRIANGLES, 0, peiBed.count);

      // Animated CoreXY gantry + hotend printhead
      const hp = headPose(i);
      gl.uniform1i(U.mode, 0);
      const gm = M4.translate(px, hp.y, hp.z);
      gl.uniformMatrix4fv(U.model, false, gm);
      gl.uniformMatrix4fv(U.mvp, false, M4.mul(vp, gm));
      gl.bindVertexArray(printerGantry.vao); gl.drawArrays(gl.TRIANGLES, 0, printerGantry.count);

      const hm = M4.translate(px + hp.x, hp.y, hp.z);
      gl.uniformMatrix4fv(U.model, false, hm);
      gl.uniformMatrix4fv(U.mvp, false, M4.mul(vp, hm));
      gl.uniform1f(U.boost, hp.active ? 0.08 : 0.0);
      gl.bindVertexArray(printerHead.vao); gl.drawArrays(gl.TRIANGLES, 0, printerHead.count);
      gl.uniform1f(U.boost, 0.0);
      if (hp.active) hotTrails.push(px + hp.lx, hp.ly, hp.z + 0.3, px + hp.x, hp.y, hp.z + 0.3);
    }
    if (hotTrails.length) {
      const cols = [];
      for (let k = 0; k < hotTrails.length / 6; k++) cols.push(0.95, 0.45, 0.20, 1.0, 0.85, 0.35);
      drawDynLines(vp, hotTrails, cols);
    }
    // Draw PTFE filament feed path from rear spool to toolhead collar
    const feedPts = [], feedCols = [];
    for (let i = 0; i < plateCount; i++) {
      const px = plateX(i), hp = headPose(i);
      const sx = px + bedW * 0.76, sy = bedD + 35, sz = printerFrameH * 0.68 + 28;
      const tx = px + hp.x, ty = hp.y, tz = hp.z + 46;
      const mx = (sx + tx) * 0.5, my = (sy + ty) * 0.5, mz = Math.max(sz, tz) + 28;
      for (let s = 0; s < 10; s++) {
        const u0 = s / 10, u1 = (s + 1) / 10;
        const bez = u => [(1-u)*(1-u)*sx + 2*(1-u)*u*mx + u*u*tx, (1-u)*(1-u)*sy + 2*(1-u)*u*my + u*u*ty, (1-u)*(1-u)*sz + 2*(1-u)*u*mz + u*u*tz];
        const a = bez(u0), b = bez(u1);
        feedPts.push(a[0], a[1], a[2], b[0], b[1], b[2]);
        feedCols.push(0.85, 0.47, 0.34, 0.85, 0.47, 0.34);
      }
    }
    if (feedPts.length) drawDynLines(vp, feedPts, feedCols);
  } else if (activeTab === 'build' && buildMode === 'assembly') {
    // Workbench oak slab + dark dotted cutting mat (P1.5)
    gl.uniformMatrix4fv(U.model, false, M4.ident());
    gl.uniformMatrix4fv(U.mvp, false, vp);
    gl.uniform1i(U.mode, 0); gl.uniform1f(U.alpha, 1.0); gl.uniform1f(U.boost, 0);
    gl.bindVertexArray(assemblyWoodBase.vao); gl.drawArrays(gl.TRIANGLES, 0, assemblyWoodBase.count);
    gl.uniform1i(U.mode, 5);
    gl.bindVertexArray(assemblyCuttingMat.vao); gl.drawArrays(gl.TRIANGLES, 0, assemblyCuttingMat.count);
  } else {
    const gM = M4.translate(center[0], center[1], minB[2] - 0.15);
    gl.uniformMatrix4fv(U.model, false, gM);
    gl.uniformMatrix4fv(U.mvp, false, M4.mul(vp, gM));
    gl.uniform1i(U.mode, 4); gl.uniform1f(U.alpha, 0.72); gl.uniform1f(U.boost, 0);
    gl.bindVertexArray(claudeGrid.vao); gl.drawArrays(gl.LINES, 0, claudeGrid.count);
  }

  const calloutHtml = [];
  keepClear.length = 0;
  const st = activeStudy();
  if (st) {
    calloutHtml.push(...drawStudy(vp, st, (cls, text, pt, middle) => {
      const at = project2D(vp, pt, cssW, cssH), from = middle && project2D(vp, middle, cssW, cssH);
      if (!at) return '';
      if (from) keepClear.push([...at, OFF_PX[0]]);
      return label(cls, text, at, from ? (at[0] < from[0] ? -1 : 1) : 0);
    }));
  } else {
    // Solid parts first, so that they show through the translucent ones. The chosen part comes last, so that nothing veils it.
    const shown = partMeshes.map(item => ({ item, style: jointStyle(item.part, partStyle(item.part)) })).filter(x => x.style);
    const turn = style => style.rim ? 2 : Number(style.ghost);
    shown.sort((a, b) => turn(a.style) - turn(b.style));
    gl.uniform1f(U.clip, clipHeight());
    for (const { item, style } of shown) {
      const p = item.part;
      const model = partMatrix(p);
      const mvp = M4.mul(vp, model);
      const isLed = /^led/i.test(p.id) && typeof tools !== 'undefined' && tools.fwCompiled;
      const ledMax = isLed ? Math.max(fwLive.ledRgb[0], fwLive.ledRgb[1], fwLive.ledRgb[2]) : 0;
      const ledBoost = ledMax * 0.25;
      const boost = style.boost + ledBoost + ((mj.grab?.part.id===p.id || mech.grab?.part.id===p.id || (sim.grab && looseParts.includes(p))) ? 0.12
        : mech.hoverId===p.id ? 0.05 : 0.0);
      gl.depthMask(!style.ghost);
      if (style.ghost) gl.enable(gl.CULL_FACE); else gl.disable(gl.CULL_FACE);

      gl.uniformMatrix4fv(U.model, false, model);
      gl.uniformMatrix4fv(U.mvp, false, mvp);
      if (shadeMode !== 'wire' || activeTab === 'try') {
        if (style.rim) { gl.depthMask(false); drawRim(item, mvp, cssW, cssH); gl.depthMask(true); }
        gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(1.0, 1.0);
        gl.uniform1i(U.mode, 0);
        gl.uniform1f(U.alpha, style.alpha);
        gl.uniform1f(U.boost, boost);
        if (isLed && ledMax > 0.04) gl.uniform4f(U.tint, fwLive.ledRgb[0], fwLive.ledRgb[1], fwLive.ledRgb[2], 0.92);
        else gl.uniform4f(U.tint, ...(style.tint || [0, 0, 0, 0]));
        gl.bindVertexArray(item.gpu.vao); gl.drawArrays(gl.TRIANGLES, 0, item.gpu.count);
        gl.uniform4f(U.tint, 0, 0, 0, 0);
        gl.disable(gl.POLYGON_OFFSET_FILL);
      }
      // Crisp CAD crease edges!
      const edgeVao = (style.terra || (shadeMode === 'wire' && activeTab !== 'try')) ? item.edgesTerra : item.edgesDark;
      if (edgeVao) {
        gl.uniform1i(U.mode, 1);
        gl.uniform1f(U.alpha, style.edge ? style.edge : shadeMode==='wire' && activeTab!=='try' ? 0.85 : activeTab==='try' ? 0.38 : 0.62);
        gl.bindVertexArray(edgeVao.vao); gl.drawArrays(gl.LINES, 0, edgeVao.count);
      }
    }
    // Knolled waiting parts resting on the workbench cutting mat during Build it -> Assembly (P0.3)
    if (activeTab === 'build' && buildMode === 'assembly') {
      gl.depthMask(true); gl.disable(gl.CULL_FACE);
      for (const item of partMeshes) {
        const p = item.part;
        if ((p.process !== 'print' && p.process !== 'fdm') || assemblyRole(p) !== null) continue;
        const km = knollSlotMap.get(p.id);
        if (!km) continue;
        gl.uniformMatrix4fv(U.model, false, km);
        gl.uniformMatrix4fv(U.mvp, false, M4.mul(vp, km));
        gl.enable(gl.POLYGON_OFFSET_FILL); gl.polygonOffset(1.0, 1.0);
        gl.uniform1i(U.mode, 0); gl.uniform1f(U.alpha, 0.88); gl.uniform1f(U.boost, -0.06);
        gl.bindVertexArray(item.gpu.vao); gl.drawArrays(gl.TRIANGLES, 0, item.gpu.count);
        gl.disable(gl.POLYGON_OFFSET_FILL);
        if (item.edgesDark) {
          gl.uniform1i(U.mode, 1); gl.uniform1f(U.alpha, 0.45);
          gl.bindVertexArray(item.edgesDark.vao); gl.drawArrays(gl.LINES, 0, item.edgesDark.count);
        }
      }
    }
    gl.depthMask(true);
    gl.disable(gl.CULL_FACE);
    gl.uniform1f(U.clip, 1e9);
    if (activeTab === 'try' && extReplay.on) drawMarkers(vp, extMarkers());
    // Render live 3D touchscreen framebuffer directly onto the gadget's display face!
    if (screenPart && screenQuad && screenTexReady && activeTab !== 'build' && shadeMode !== 'wire') {
      const sModel = partMatrix(screenPart);
      const sMvp = M4.mul(vp, sModel);
      const flicker = fwLive.brownout ? (0.35 + 0.55 * Math.abs(Math.sin(now * 0.035))) : 1.0;
      const bright = Math.max(0.18, (fwLive.backlightPct / 100) * flicker);
      gl.useProgram(screenProg);
      gl.activeTexture(gl.TEXTURE0);
      gl.bindTexture(gl.TEXTURE_2D, screenTex);
      gl.uniform1i(SU.tex, 0);
      gl.uniformMatrix4fv(SU.mvp, false, sMvp);
      gl.uniform1f(SU.bright, bright);
      gl.bindVertexArray(screenQuad.vao);
      gl.drawArrays(gl.TRIANGLES, 0, screenQuad.count);
      gl.useProgram(prog);
    }
    if (activeTab === 'try' && mj.on && mj.state.tether) {
      drawDynLines(vp, mj.state.tether.flat(), [0.95,0.55,0.2, 1.0,0.86,0.3]);
    }
    // Live grab spring tether
    if (activeTab === 'try' && sim.grab) {
      const a = bodyPoint(sim.body, sim.grab.localPt), b = sim.grab.target;
      drawDynLines(vp, [a[0],a[1],a[2], b[0],b[1],b[2]], [0.95,0.55,0.2, 1.0,0.86,0.3]);
    }
    drawHand(handState.pose, handState.alpha, vp, eye);
    // Try it floating 3D onboarding callout hint (P0.7) + scale coin label (hidden when hand overlaps!)
    if (activeTab === 'try') {
      const c2 = project2D(vp, refCoinPos, cssW, cssH);
      if (handState.alpha < 0.2 && c2 && c2[0] > 40 && c2[0] < cssW - 40 && c2[1] > 40 && c2[1] < cssH - 95) {
        calloutHtml.push(label('coin', 'Ø22.6 mm scale', c2));
      }
      const userDriving = (mj.on && mj.state?.driving) || mech.auto || mj.grab || mech.grab || sim.grab;
      if (!tryHintDismissed && !userDriving && !tryRotateMode) {
        const tgtPart = DATA.parts.find(p => canGrab(p) && /knob|handle|crank|pin/i.test(p.id))
          || DATA.parts.find(p => canGrab(p));
        if (tgtPart) {
          const m = partMatrix(tgtPart);
          const c = tgtPart.com || [0, 0, 0];
          const wpt = [m[0]*c[0]+m[4]*c[1]+m[8]*c[2]+m[12], m[1]*c[0]+m[5]*c[1]+m[9]*c[2]+m[13], m[2]*c[0]+m[6]*c[1]+m[10]*c[2]+m[14]];
          const h2 = project2D(vp, wpt, cssW, cssH);
          if (h2 && h2[0] > 60 && h2[0] < cssW - 60 && h2[1] > 55 && h2[1] < cssH - 125) {
            calloutHtml.unshift(label('hint', dragHint(tgtPart), h2));
          }
        }
      }
    }
    // 2-Point Measure overlay
    if (isModelTab() && measurePts.length === 2) {
      const [a, b] = measurePts;
      drawDynLines(vp, [a[0],a[1],a[2], b[0],b[1],b[2]], [0.85,0.47,0.34, 0.85,0.47,0.34]);
      const mid = project2D(vp, [(a[0]+b[0])/2, (a[1]+b[1])/2, (a[2]+b[2])/2], cssW, cssH);
      if (mid) calloutHtml.push(label('meas', `${V3.len(V3.sub(b,a)).toFixed(2)} mm`, mid));
    }
  }
  document.getElementById('callouts').innerHTML = calloutHtml.join('');
  placeLabels(cssW, cssH);
  placePins(vp, st, cssW, cssH);
  requestAnimationFrame(drawFrame);
}

