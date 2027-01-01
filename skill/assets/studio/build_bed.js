// What each tab shows ------------------------------------------------------------------------
const cutCount = () => T(`切り出し ${cutParts.length} 部品`, count(cutParts.length, 'cut part'));
const onlyStep = () => hasBed ? T(`${DATA.machine.name} で ${printParts.length} 部品を印刷する`, `Print ${count(printParts.length, 'part')} on ${DATA.machine.name}`)
  : cutParts.length ? T(`${cutParts.length} 部品をレーザーか CNC で切り出す`, `Cut ${count(cutParts.length, 'part')} with a laser or CNC`) : T('部品を組み立てる', 'Put the parts together');
const buildSteps = () => (DATA.steps && DATA.steps.length ? DATA.steps : [{ text: onlyStep() }]);
// A step without parts is about all of them.
const inStep = (s, p) => !s?.parts?.length || s.parts.includes(p.id);
function assemblyRole(p) {
  const steps = buildSteps();
  if (inStep(steps[activeBuildStep], p)) return 'active';
  if (steps.slice(0, activeBuildStep).some(s => inStep(s, p))) return 'past';
  // Without this a part that no step mentions would never appear.
  return !p.layer && !steps.some(s => inStep(s, p)) ? 'past' : null;
}
const asmRun = { scrub: null, auto: false, holdUntil: 0 };
function moveIn() {
  if (asmRun.scrub !== null) return 1 - Math.pow(1 - Math.max(0, Math.min(1, asmRun.scrub)), 3);
  const u = REDUCED.matches ? 1 : Math.min(1, (performance.now() - moveInStart) / MOVE_IN_MS);
  return 1 - Math.pow(1 - u, 3);
}
// The PCB tab shows the board and its cutouts whatever the layer switches of the Editor say.
function boardStyle(p) {
  if (p.layer === 'pcb' || p.layer === 'comp') return { alpha: 1, boost: 0, ghost: false, terra: false };
  if (p.layer === 'cut') return { alpha: 0.62, boost: 0.08, ghost: true, terra: true };
  if (p.layer) return { alpha: 0.55, boost: 0, ghost: true, terra: false };
  const inside = DATA.parts.some(q => q.layer === 'pcb');
  return { alpha: inside ? 0.26 : shadeMode === 'xray' ? 0.38 : 1, boost: 0, ghost: inside, terra: false };
}
// How to draw a part now, or null when it is hidden. Picking uses the same answer.
function partStyle(p) {
  if (activeTab === 'pcb') return boardStyle(p);
  if (p.layer && !layerOn[p.layer]) return null;
  const xray = shadeMode === 'xray' && activeTab !== 'try';
  const style = p.layer === 'ref'
    ? { alpha: xray ? 0.28 : 0.72, boost: -0.04, ghost: xray, terra: false }
    : p.layer === 'keepout'
    ? { alpha: 0.22, boost: 0.06, ghost: true, terra: Boolean(p.keepout?.violated) }
    : { alpha: p.layer ? (p.layer === 'cut' ? 0.4 : p.layer === 'other' ? 0.25 : 0.55) : xray ? 0.38 : 1, boost: 0, ghost: Boolean(p.layer), terra: p.layer === 'cut' };
  if (activeTab === 'build' && buildMode === 'bed') {
    if (p.process !== 'print' && p.process !== 'fdm') return null;
    const step = buildSteps()[activeBuildStep], hot = printParts.filter(q => inStep(step, q));
    if (hot.length && hot.length < printParts.length) {
      style.terra = hot.includes(p);
      style.boost = style.terra ? 0.04 : -0.13;
    }
  } else if (activeTab === 'build') {
    const role = assemblyRole(p);
    if (!role) return null;
    if (role === 'past') Object.assign(style, { alpha: Math.min(style.alpha, 0.35), ghost: true });
  }
  return style;
}

// Print bed: plates side by side, in the exact layout of the 3MF files -------------------------
const PLATE_GAP = 56;
const plateCount = Math.max(1, ...printParts.map(p => Number(p.bed) || 1));
const bedSpan = plateCount * bedW + (plateCount - 1) * PLATE_GAP;
const plateX = i => i * (bedW + PLATE_GAP);
function bedMatrix(p) {
  if (!p.bedM) {
    const place = p.placement ? M4.fromRowMajor(p.placement)
      : M4.translate(bedW/2 - (p.bounds[0][0]+p.bounds[1][0])/2, bedD/2 - (p.bounds[0][1]+p.bounds[1][1])/2, -p.bounds[0][2]);
    p.bedM = M4.mul(M4.translate(plateX((Number(p.bed) || 1) - 1), 0, 0), place);
  }
  return p.bedM;
}
let printTop = 1;
const plateBoxes = Array.from({ length: plateCount }, () => ({ x0: Infinity, y0: Infinity, x1: -Infinity, y1: -Infinity }));
for (const p of printParts) {
  const idx = Math.max(0, Math.min(plateCount - 1, (Number(p.bed) || 1) - 1));
  const ox = plateX(idx), box = plateBoxes[idx], m = bedMatrix(p);
  for (let i = 0; i < p.v.length; i += 3) {
    const vx = p.v[i], vy = p.v[i+1], vz = p.v[i+2];
    const wx = m[0]*vx + m[4]*vy + m[8]*vz + m[12] - ox;
    const wy = m[1]*vx + m[5]*vy + m[9]*vz + m[13];
    const wz = m[2]*vx + m[6]*vy + m[10]*vz + m[14];
    printTop = Math.max(printTop, wz);
    if (wx < box.x0) box.x0 = wx; if (wx > box.x1) box.x1 = wx;
    if (wy < box.y0) box.y0 = wy; if (wy > box.y1) box.y1 = wy;
  }
}
for (const box of plateBoxes) {
  if (!Number.isFinite(box.x0)) Object.assign(box, { x0: bedW * 0.3, y0: bedD * 0.3, x1: bedW * 0.7, y1: bedD * 0.7 });
}

// Stylized CoreXY 3D Printer Diorama for Build it tab (chassis, rear spool, moving gantry & hotend)
const printerFrameH = Math.max(132, Math.min(230, printTop + 74));
function buildPartSoup(partsFn) {
  const pos = [], nor = [], col = [];
  const pushTri = (a, b, c, n, rgb) => {
    pos.push(a[0],a[1],a[2], b[0],b[1],b[2], c[0],c[1],c[2]);
    nor.push(n[0],n[1],n[2], n[0],n[1],n[2], n[0],n[1],n[2]);
    col.push(rgb[0],rgb[1],rgb[2], rgb[0],rgb[1],rgb[2], rgb[0],rgb[1],rgb[2]);
  };
  const addBox = (x0, y0, z0, x1, y1, z1, rgb) => {
    const q = (a, b, c, d, n) => { pushTri(a, b, c, n, rgb); pushTri(a, c, d, n, rgb); };
    q([x0,y0,z1],[x1,y0,z1],[x1,y1,z1],[x0,y1,z1], [0,0,1]);
    q([x0,y1,z0],[x1,y1,z0],[x1,y0,z0],[x0,y0,z0], [0,0,-1]);
    q([x0,y0,z0],[x1,y0,z0],[x1,y0,z1],[x0,y0,z1], [0,-1,0]);
    q([x1,y1,z0],[x0,y1,z0],[x0,y1,z1],[x1,y1,z1], [0,1,0]);
    q([x1,y0,z0],[x1,y1,z0],[x1,y1,z1],[x1,y0,z1], [1,0,0]);
    q([x0,y1,z0],[x0,y0,z0],[x0,y0,z1],[x0,y1,z1], [-1,0,0]);
  };
  const addCylY = (cx, y0, y1, cz, r, segs, rgb) => {
    for (let i = 0; i < segs; i++) {
      const a0 = i * Math.PI * 2 / segs, a1 = (i + 1) * Math.PI * 2 / segs;
      const c0 = Math.cos(a0), s0 = Math.sin(a0), c1 = Math.cos(a1), s1 = Math.sin(a1);
      const p00 = [cx + r*c0, y0, cz + r*s0], p10 = [cx + r*c1, y0, cz + r*s1];
      const p01 = [cx + r*c0, y1, cz + r*s0], p11 = [cx + r*c1, y1, cz + r*s1];
      const nm = [Math.cos((a0+a1)/2), 0, Math.sin((a0+a1)/2)];
      pushTri(p00, p10, p11, nm, rgb); pushTri(p00, p11, p01, nm, rgb);
      pushTri([cx, y0, cz], p10, p00, [0,-1,0], rgb);
      pushTri([cx, y1, cz], p01, p11, [0,1,0], rgb);
    }
  };
  partsFn(addBox, addCylY);
  return makeVao(new Float32Array(pos), new Float32Array(nor), new Float32Array(col));
}

const printerChassis = buildPartSoup((box, cylY) => {
  const fh = printerFrameH;
  const white = [0.87, 0.86, 0.83], dark = [0.21, 0.22, 0.24], rail = [0.17, 0.18, 0.20];
  const steel = [0.72, 0.75, 0.78], foot = [0.14, 0.14, 0.14], terra = [0.85, 0.47, 0.34];
  const redKnob = [0.82, 0.26, 0.22], spoolFlange = [0.90, 0.89, 0.86];
  // Sleek matte-white base deck & rubber feet
  box(-22, -24, -18, bedW + 22, bedD + 24, -4.2, white);
  box(-20, -22, -22.5, -6, -8, -18, foot);
  box(bedW + 6, -22, -22.5, bedW + 20, -8, -18, foot);
  box(-20, bedD + 8, -22.5, -6, bedD + 22, -18, foot);
  box(bedW + 6, bedD + 8, -22.5, bedW + 20, bedD + 22, -18, foot);
  // 4 signature red bed-leveling thumbwheels under the PEI plate corners
  for (const [kx, ky] of [[18, 18], [bedW - 18, 18], [18, bedD - 18], [bedW - 18, bedD - 18]]) {
    box(kx - 9, ky - 9, -4.2, kx + 9, ky + 9, -2.0, redKnob);
  }
  // Front bed lip grip handle
  box(bedW * 0.36, -13.5, -2.0, bedW * 0.64, -7.2, -0.2, rail);
  // Open-front CoreXY chassis: rear towers + steel Z-leadscrews (zero front rail obstruction!)
  box(-20, bedD + 10, -4.2, -10, bedD + 22, fh, dark);
  box(bedW + 10, bedD + 10, -4.2, bedW + 20, bedD + 22, fh, dark);
  box(-20, bedD * 0.54, -4.2, -11, bedD * 0.64, fh, dark);
  box(bedW + 11, bedD * 0.54, -4.2, bedW + 20, bedD * 0.64, fh, dark);
  box(-15, -14, -4.2, -12.5, bedD + 12, 1.5, rail);
  box(bedW + 12.5, -14, -4.2, bedW + 15, bedD + 12, 1.5, rail);
  box(-15.5, bedD * 0.50, -4.2, -13.2, bedD * 0.52, fh - 9, steel);
  box(bedW + 13.2, bedD * 0.50, -4.2, bedW + 15.5, bedD * 0.52, fh - 9, steel);
  // Top portal bridge & cantilevered Y-rails (open front!)
  box(-20, bedD + 10, fh - 9, bedW + 20, bedD + 22, fh, rail);
  box(-20, bedD * 0.54, fh - 9, -10, bedD + 10, fh, rail);
  box(bedW + 10, bedD * 0.54, fh - 9, bedW + 20, bedD + 10, fh, rail);
  // Crisp front OLED status display bezel + teal progress bar + green ready LED
  box(14, -26.2, -15.0, 82, -23.8, -5.0, [0.09, 0.10, 0.12]);
  box(19, -26.5, -11.5, 66, -26.0, -9.4, [0.22, 0.78, 0.80]);
  box(19, -26.5, -8.2, 48, -26.0, -6.8, [0.70, 0.72, 0.75]);
  box(71, -26.5, -11.6, 76, -26.0, -9.2, [0.29, 0.87, 0.50]);
  // Rear spool holder arm + white-flange wound terracotta filament spool
  const sx = bedW * 0.76, sz = fh * 0.68;
  box(sx - 4, bedD + 20, sz - 4, sx + 4, bedD + 46, sz + 4, rail);
  cylY(sx, bedD + 25, bedD + 27.5, sz, 35, 24, spoolFlange);
  cylY(sx, bedD + 43.5, bedD + 46, sz, 35, 24, spoolFlange);
  cylY(sx, bedD + 27.5, bedD + 31.5, sz, 29, 24, terra);
  cylY(sx, bedD + 31.8, bedD + 35.8, sz, 28.4, 24, [0.78, 0.41, 0.29]);
  cylY(sx, bedD + 36.1, bedD + 40.1, sz, 29, 24, terra);
  cylY(sx, bedD + 40.4, bedD + 43.5, sz, 28.4, 24, [0.78, 0.41, 0.29]);
  cylY(sx, bedD + 24.5, bedD + 46.5, sz, 11, 16, dark);
});

const printerWorkMat = buildPartSoup(box => {
  box(bedW + 34, -8, -22.5, bedW + 124, bedD + 8, -20.0, [0.48, 0.36, 0.25]);
  box(bedW + 39, -2, -20.0, bedW + 119, bedD + 2, -18.8, [0.16, 0.28, 0.26]);
});

const printerGantry = buildPartSoup(box => {
  const beam = [0.24, 0.25, 0.27], steel = [0.78, 0.81, 0.84], block = [0.30, 0.31, 0.34];
  // Slim high-clearance X-axis gantry rail (positioned behind nozzle so front parts stay 100% visible)
  box(-14, 2.5, 25, bedW + 14, 10.5, 33, beam);
  box(-14, 1.0, 27.6, bedW + 14, 2.5, 30.0, steel);
  box(-20, -2, 22, -10, 14, 35, block);
  box(bedW + 10, -2, 22, bedW + 20, 14, 35, block);
});

const printerHead = buildPartSoup(box => {
  // Origin (0,0,0) is the exact hotend nozzle tip — tapered brass nozzle + finned heatsink + vented fan
  box(-0.9, -0.9, 0.0, 0.9, 0.9, 1.6, [0.98, 0.72, 0.26]);
  box(-2.0, -2.0, 1.6, 2.0, 2.0, 3.6, [0.94, 0.63, 0.22]);
  box(-3.6, -3.2, 3.6, 3.6, 3.2, 6.4, [0.86, 0.50, 0.18]);
  // Silicone sock & dual cooling ducts
  box(-5.8, -4.8, 6.4, 5.8, 4.8, 11.4, [0.16, 0.17, 0.19]);
  // Main matte toolhead shroud
  box(-10.5, -8.5, 11.4, 10.5, 10.5, 35.5, [0.87, 0.86, 0.83]);
  // Terracotta accent stripe + vented cooling fan grille slats
  box(-10.8, -8.9, 26.8, 10.8, -8.2, 30.0, [0.85, 0.47, 0.34]);
  box(-7.2, -8.9, 13.4, 7.2, -8.2, 24.0, [0.13, 0.14, 0.16]);
  for (let z = 14.8; z <= 22.4; z += 2.4) box(-6.2, -9.1, z, 6.2, -8.8, z + 0.9, [0.28, 0.29, 0.32]);
  // Top PTFE Bowden collar
  box(-2.2, -2.2, 35.5, 2.2, 2.2, 46.5, [0.93, 0.93, 0.90]);
});

// Workbench Cutting Mat & Stable Knolling Slots for Build it -> Assembly (P0.3 & P1.5)
const matHalf = Math.max(radius * 2.15, 115);
const matZ = minB[2] - 0.6;
const assemblyWoodBase = buildPartSoup(box => {
  box(center[0] - matHalf - 10, center[1] - matHalf - 10, matZ - 5.5, center[0] + matHalf + 10, center[1] + matHalf + 10, matZ - 0.8, [0.46, 0.35, 0.25]);
});
const assemblyCuttingMat = buildQuad(center[0] - matHalf, center[1] - matHalf, center[0] + matHalf, center[1] + matHalf, matZ, [0.12, 0.16, 0.17]);
const knollSlotMap = new Map();
(() => {
  // Arrange printable parts cleanly along the visible front-left & front-right mat apron around the assembly
  const items = printParts;
  if (!items.length) return;
  const frontY = minB[1] - 28;
  let cursorX = minB[0] - 32;
  let rowY = frontY;
  const maxX = maxB[0] + 44;
  for (let i = 0; i < items.length; i++) {
    const p = items[i];
    const bw = Math.max(10, p.bounds[1][0] - p.bounds[0][0]);
    const bd = Math.max(10, p.bounds[1][1] - p.bounds[0][1]);
    if (cursorX + bw > maxX) {
      cursorX = minB[0] - 32;
      rowY -= Math.max(bd, 24) + 12;
    }
    const cx = cursorX + bw * 0.5;
    const cy = rowY - bd * 0.5;
    const dx = cx - (p.bounds[0][0] + p.bounds[1][0]) * 0.5;
    const dy = cy - (p.bounds[0][1] + p.bounds[1][1]) * 0.5;
    const dz = matZ + 0.3 - p.bounds[0][2];
    knollSlotMap.set(p.id, M4.translate(dx, dy, dz));
    cursorX += bw + 11;
  }
})();

