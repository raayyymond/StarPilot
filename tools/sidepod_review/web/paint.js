// Paints the server's drawing commands (CONTRACT.md) on a canvas and finds what is under the mouse.
// Coordinates are pane pixels; the caller has set the canvas transform to the pane size.
"use strict";

const Paint = (() => {
  const FONT = 'system-ui, "Segoe UI", sans-serif';

  function trace(ctx, pts, close) {
    let pen = false;
    ctx.beginPath();
    for (let k = 0; k + 1 < pts.length; k += 2) {
      if (pts[k] === null || pts[k + 1] === null) { pen = false; continue; }
      if (pen) ctx.lineTo(pts[k], pts[k + 1]);
      else ctx.moveTo(pts[k], pts[k + 1]);
      pen = true;
    }
    if (close) ctx.closePath();
  }

  function refOf(c) {
    switch (c[0]) {
      case "line": return c[5];
      case "polygon": return c[5];
      case "circle": return c[5];
      case "text": return c[6];
      default: return null;
    }
  }

  function one(ctx, c, halo) {
    switch (c[0]) {
      case "line": {
        const [, pts, colour, width, dash] = c;
        trace(ctx, pts, false);
        ctx.setLineDash(halo ? [] : dash || []);
        ctx.strokeStyle = halo || colour;
        ctx.lineWidth = halo ? width + 5 : width;
        ctx.stroke();
        break;
      }
      case "polygon": {
        const [, pts, fill, outline, width] = c;
        trace(ctx, pts, true);
        ctx.setLineDash([]);
        if (halo) { ctx.strokeStyle = halo; ctx.lineWidth = (width || 1) + 5; ctx.stroke(); break; }
        if (fill) { ctx.fillStyle = fill; ctx.fill(); }
        if (outline) { ctx.strokeStyle = outline; ctx.lineWidth = width || 1; ctx.stroke(); }
        break;
      }
      case "circle": {
        const [, x, y, r, colour] = c;
        ctx.beginPath();
        ctx.arc(x, y, halo ? r + 3 : r, 0, 2 * Math.PI);
        ctx.fillStyle = halo || colour;
        ctx.fill();
        break;
      }
      case "text": {
        if (halo) break;
        const [, x, y, text, colour, size] = c;
        ctx.font = `bold ${size}px ${FONT}`;
        ctx.textBaseline = "top";
        ctx.setLineDash([]);
        ctx.strokeStyle = "#000";
        ctx.lineWidth = 6;
        ctx.strokeText(text, x, y);
        ctx.fillStyle = colour;
        ctx.fillText(text, x, y);
        break;
      }
    }
  }

  // lists = command lists in draw order; `selected` gets a white edge underneath
  function draw(ctx, lists, selected) {
    ctx.save();
    ctx.lineJoin = "round";
    if (selected) for (const l of lists) for (const c of l) if (refOf(c) === selected) one(ctx, c, "#ffffff");
    for (const l of lists) for (const c of l) one(ctx, c, null);
    ctx.restore();
  }

  function segDist(x, y, x0, y0, x1, y1) {
    const dx = x1 - x0, dy = y1 - y0, n = dx * dx + dy * dy;
    const f = n ? Math.max(0, Math.min(1, ((x - x0) * dx + (y - y0) * dy) / n)) : 0;
    return Math.hypot(x - x0 - f * dx, y - y0 - f * dy);
  }

  function inside(x, y, pts) {
    let hit = false;
    for (let i = 0, j = pts.length - 2; i + 1 < pts.length; j = i, i += 2) {
      if ((pts[i + 1] > y) !== (pts[j + 1] > y) && x < (pts[j] - pts[i]) * (y - pts[i + 1]) / (pts[j + 1] - pts[i + 1]) + pts[i]) hit = !hit;
    }
    return hit;
  }

  // the ref nearest to (x, y) within `tol` pane pixels, or null
  function pick(lists, x, y, tol) {
    let best = null, bestD = tol;
    for (const l of lists) {
      for (const c of l) {
        const ref = refOf(c);
        if (!ref) continue;
        let d = Infinity;
        if (c[0] === "line" || c[0] === "polygon") {
          const p = c[1];
          for (let k = 0; k + 3 < p.length; k += 2) {
            if (p[k] !== null && p[k + 2] !== null) d = Math.min(d, segDist(x, y, p[k], p[k + 1], p[k + 2], p[k + 3]));
          }
          if (c[0] === "polygon") {
            d = Math.min(d, segDist(x, y, p[p.length - 2], p[p.length - 1], p[0], p[1]));
            if (inside(x, y, p)) d = Math.min(d, tol * 0.8);      // an outline under the mouse wins over a filled area
          }
        } else if (c[0] === "circle") {
          d = Math.max(0, Math.hypot(x - c[1], y - c[2]) - c[3]);
        } else if (c[0] === "text") {
          if (x >= c[1] && x <= c[1] + c[3].length * c[5] * 0.6 && y >= c[2] && y <= c[2] + c[5]) d = 0;
        }
        if (d <= bestD) { bestD = d; best = ref; }
      }
    }
    return best;
  }

  return { draw, pick };
})();
