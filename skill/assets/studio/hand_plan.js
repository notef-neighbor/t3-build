// Which part the hand of Try it turns, and with which grip it takes something. The way it comes, into neither the model
// nor the desk, is found by the 3D kernel: scripts/t3_kernel/src/grip.rs (what to hold) and plan.rs (how to get there).
let handGrip = null; // 'pinch', 'wrap', 'press' or 'palm' to have only that one; null: whatever fits
const PRESSED = /button|btn|switch|trigger|toggle|pedal|keycap|(^|[_-])(key|lever|tact)([_-]|\d|$)/i;
const GRASPED = /handle|grip|barrel|bottle|mug|(^|[_-])(rod|tube|pole)([_-]|\d|$)/i;

// The part a person would turn: a knob or handle first, then what sits farthest from its own axis.
let foundCrank;
function crankPart() {
  if (foundCrank !== undefined) return foundCrank;
  const span = Math.abs(DATA.driver?.span || 360);
  const rated = DATA.parts.filter(p => p.motion?.degrees && !p.layer && p.v.length).map(p => {
    const { knobs, aside } = T3Kernel.crankEnds(DATA.parts.indexOf(p)), name = /knob|handle|grip/i.test(p.id) ? 8 : /crank|lever/i.test(p.id) ? 2 : 0;
    const score = name + (knobs.some(Boolean) ? 5 : 0) + (Math.abs(p.motion.degrees) === span ? 3 : 0) + Math.min(2, aside / 30);
    return { part: p, ends: knobs.map(knob => ({ knob })), score };
  });
  return foundCrank = rated.sort((a, b) => b.score - a.score)[0] || null;
}

// The name of a part says more than its shape: a button is pressed, however large it is.
function gripFor(part) {
  if (handGrip) return handGrip;
  if (PRESSED.test(part.id)) return 'press';
  const moves = tryIsMech() && !isStill(part.motion);
  return !moves && GRASPED.test(part.id) ? 'wrap' : T3Kernel.suggestGrip(DATA.parts.indexOf(part), moves);
}
// The best way to hold a target, or null if the hand would stick in the model whichever way it comes. A place where
// another grip finds no way in may still have room for two fingers.
function planHand({ part, hit }, place, scene) {
  const ask = grip => T3Kernel.planHand({ part: DATA.parts.indexOf(part), grip, place, hit: hit?.hitCad, normal: hit && hitNormal(hit), runs: tryIsMech(), ...scene });
  const grip = hit ? gripFor(part) : 'pinch';
  return ask(grip) || (hit && !handGrip && grip !== 'pinch' ? ask('pinch') : null);
}
