// The model as the 3D kernel sees it, and how much air there is around it. The math: scripts/t3_kernel/src/space.rs.
const isStill = m => !m || (!m.degrees && !m.frames && !(m.slide || []).some(x => x));
const openRoom = () => T3Kernel.openScene(DATA.parts, radius);
// Air around the model over the whole motion, with or without the part that the hand holds. In mm, negative inside a
// closed shape, for a place in CAD coordinates of the resting model.
const modelSpace = (without = null) => T3Kernel.room(DATA.parts.indexOf(without));
