// Montana preview: reading places off a scan or mesh. Finding the point under the pointer among
// millions, and writing it the way a point input takes it. Everything here works on plain values, as
// in pull.js, which describes a view. Loaded before app.js.
'use strict';

const Read = (() => {
  const REACH_PX = 8;

  // The point that is seen under the pointer in lists of xyz measured from `origin`, as world
  // coordinates, or null. `view.eye` is measured from `origin` too. Of the points near the pointer
  // those of the nearest surface count, and of them the one closest to the pointer.
  function pick(view, lists, [x, y], origin) {
    const { eye, right, up, back } = view;
    const perPx = (2 * view.tan) / view.height;
    const near = [];
    for (const list of lists) {
      for (let i = 0; i < list.length; i += 3) {
        const dx = list[i] - eye[0], dy = list[i + 1] - eye[1], dz = list[i + 2] - eye[2];
        const depth = -(dx * back[0] + dy * back[1] + dz * back[2]);
        if (depth <= 0) continue;
        const px = perPx * depth;
        const sx = view.width / 2 + (dx * right[0] + dy * right[1] + dz * right[2]) / px - x;
        if (sx > REACH_PX || sx < -REACH_PX) continue;
        const sy = view.height / 2 - (dx * up[0] + dy * up[1] + dz * up[2]) / px - y;
        const off = Math.hypot(sx, sy);
        if (off <= REACH_PX) near.push({ list, i, off, depth });
      }
    }
    if (!near.length) return null;
    const front = near.reduce((a, n) => Math.min(a, n.depth), Infinity);
    const reach = front + 6 * REACH_PX * perPx * front;
    const { list, i } = near.filter((n) => n.depth <= reach).reduce((a, b) => (b.off < a.off ? b : a));
    return [0, 1, 2].map((k) => list[i + k] + origin[k]);
  }

  // How many decimals say something about places this far apart: a tenth for a room in millimetres,
  // more for a photo reconstruction a few units across.
  const decimals = (size) => Math.max(1, Math.min(6, 4 - Math.floor(Math.log10(Math.max(size, 1e-9)))));

  const written = (p) => {
    const d = decimals(Math.max(...p.map(Math.abs)));
    return `[${p.map((v) => Number(v.toFixed(d)) + 0).join(', ')}]`;
  };

  const apart = (a, b) => {
    const d = Math.hypot(b[0] - a[0], b[1] - a[1], b[2] - a[2]);
    return String(Number(d.toFixed(decimals(d))));
  };

  return { pick, written, apart };
})();

// For checking these functions outside a browser.
if (typeof module !== 'undefined') module.exports = Read;
