// Orthographic views of the robot base frame. All model coordinates are in mm.
(() => {
  "use strict";

  const planes = { xy: [0, 1], xz: [0, 2], yz: [1, 2] };
  const teal = "#00796f",
    blue = "#2358cf",
    red = "#ce3342",
    amber = "#b7700b";
  const font = '12px system-ui, "Noto Sans CJK SC", sans-serif';
  const mono = '12px ui-monospace, "DejaVu Sans Mono", monospace';
  const rulerX = 42,
    rulerY = 22;
  const clamp = (x, low, high) => Math.max(low, Math.min(x, high));
  const point = (p) =>
    Array.isArray(p) &&
    p.length >= 3 &&
    Number.isFinite(p[0]) &&
    Number.isFinite(p[1]) &&
    Number.isFinite(p[2]);
  const box = (b) => point(b?.min) && point(b.max) && b.min.every((n, i) => n < b.max[i]);

  class TwinMap {
    // A visual editing aid only. An axis centre outside a box says nothing
    // about the CAD meshes, swept volume or cable clearances.
    static insideAnchors(b, points) {
      if (!box(b) || !Array.isArray(points)) return [];
      const inside = [];
      points.slice(0, 6).forEach((p, i) => {
        if (point(p) && [0, 1, 2].every((d) => p[d] >= b.min[d] && p[d] <= b.max[d]))
          inside.push(i);
      });
      return inside;
    }

    constructor(canvas, onDrawBox) {
      this.canvas = canvas;
      this.ctx = canvas.getContext("2d");
      this.onDrawBox = onDrawBox;
      this.axes = planes.xy;
      this.data = {};
      this.drawing = false;
      this.drag = this.cursor = null;
      canvas.style.touchAction = "none";
      canvas.style.cursor = "grab";
      canvas.addEventListener("wheel", (e) => this._wheel(e), { passive: false });
      for (const type of [
        "pointerdown",
        "pointermove",
        "pointerup",
        "pointerleave",
        "pointercancel",
        "lostpointercapture",
      ]) {
        canvas.addEventListener(type, (e) => this._pointer(e));
      }
      this.observer = new ResizeObserver(() => this._resize());
      this.observer.observe(canvas);
      this._resize();
    }

    setPlane(name) {
      if (Array.isArray(planes[name]) && planes[name] !== this.axes) {
        this.axes = planes[name];
        this.reset();
      }
    }

    setDrawing(enabled) {
      if (this.drawing === !!enabled) return;
      this.drawing = !!enabled;
      this._cancel();
    }

    update({ spec, actual, target, path, collision }) {
      this.data = { spec, actual, target, path, collision };
      // Live feedback must never move the camera during a measurement.
      const key = JSON.stringify(spec?.bounds);
      if (this.boundsKey !== key) {
        this.boundsKey = key;
        this.reset();
      } else {
        this._requestPaint();
      }
    }

    reset() {
      this._cancel();
      const { spec, actual, target, collision, path } = this.data;
      const limits = box(spec?.bounds) ? spec.bounds : { min: [-500, -500, -100], max: [500, 500, 550] };
      const [i, j] = this.axes;
      let left = Math.min(0, limits.min[i]),
        right = Math.max(0, limits.max[i]);
      let bottom = Math.min(0, limits.min[j]),
        top = Math.max(0, limits.max[j]);
      for (const points of [actual, target, collision, path]) {
        for (const p of points || []) {
          if (!point(p)) continue;
          left = Math.min(left, p[i]);
          right = Math.max(right, p[i]);
          bottom = Math.min(bottom, p[j]);
          top = Math.max(top, p[j]);
        }
      }
      this.center = [(left + right) / 2, (top + bottom) / 2];
      this.fit = Math.min(
        Math.max(this.w - rulerX - 58, 1) / Math.max(right - left, 1),
        Math.max(this.h - rulerY - 52, 1) / Math.max(top - bottom, 1),
      );
      this.scale = this.fit;
    }

    _resize() {
      if (this.w === this.canvas.clientWidth && this.h === this.canvas.clientHeight) return;
      this.w = this.canvas.clientWidth;
      this.h = this.canvas.clientHeight;
      this.cx = (this.w + rulerX) / 2;
      this.cy = (this.h - rulerY) / 2;
      this.reset();
    }

    _screen(u, v) {
      return [this.cx + (u - this.center[0]) * this.scale, this.cy - (v - this.center[1]) * this.scale];
    }

    _project(p) {
      return this._screen(p[this.axes[0]], p[this.axes[1]]);
    }

    _world([x, y]) {
      return [this.center[0] + (x - this.cx) / this.scale, this.center[1] - (y - this.cy) / this.scale];
    }

    _position(e) {
      const r = this.canvas.getBoundingClientRect();
      return [e.clientX - r.left - this.canvas.clientLeft, e.clientY - r.top - this.canvas.clientTop];
    }

    _wheel(e) {
      e.preventDefault();
      if (this.drag) return;
      this.cursor = this._position(e);
      const before = this._world(this.cursor);
      const delta = e.deltaY * (e.deltaMode === 1 ? 16 : e.deltaMode === 2 ? this.h : 1);
      this.scale = clamp(this.scale * Math.exp(-delta * 0.0016), this.fit / 4, this.fit * 64);
      const after = this._world(this.cursor);
      this.center = this.center.map((n, i) => n + before[i] - after[i]);
      this._requestPaint();
    }

    _cancel() {
      if (this.drag && this.canvas.hasPointerCapture(this.drag.id)) {
        this.canvas.releasePointerCapture(this.drag.id);
      }
      this.drag = this.cursor = null;
      this.canvas.style.cursor = this.drawing ? "crosshair" : "grab";
      this._requestPaint();
    }

    _pointer(e) {
      const drag = this.drag;
      if (!e.isPrimary || (drag && drag.id !== e.pointerId)) return;
      if (e.type === "pointercancel" || e.type === "lostpointercapture") {
        if (drag) this._cancel();
        return;
      }
      if (e.type === "pointerleave") {
        if (!drag) this._cancel();
        return;
      }
      const pos = this._position(e);
      if (!drag && (pos[0] < rulerX || pos[1] > this.h - rulerY)) {
        if (this.cursor) this._cancel();
        return;
      }
      if (e.type === "pointerdown") {
        if (e.button !== 0 || drag) return;
        this.canvas.setPointerCapture(e.pointerId);
        this.drag = { id: e.pointerId, start: pos, center: this.center };
        if (!this.drawing) this.canvas.style.cursor = "grabbing";
      } else if (drag && !this.drawing) {
        this.center = [
          drag.center[0] - (pos[0] - drag.start[0]) / this.scale,
          drag.center[1] + (pos[1] - drag.start[1]) / this.scale,
        ];
      }
      this.cursor = [clamp(pos[0], rulerX, this.w), clamp(pos[1], 0, this.h - rulerY)];
      this._requestPaint();
      if (e.type !== "pointerup" || !drag) return;
      const end = this.cursor;
      this._cancel();
      if (!this.drawing || end.some((x, i) => Math.abs(x - drag.start[i]) < 3)) return;
      const a = this._world(drag.start),
        b = this._world(end);
      this.onDrawBox?.(
        a.map((v, i) => Math.min(v, b[i])),
        a.map((v, i) => Math.max(v, b[i])),
        [...this.axes],
      );
    }

    _requestPaint() {
      if (this.frame) return;
      this.frame = requestAnimationFrame(() => {
        this.frame = null;
        if (this.w > rulerX && this.h > rulerY) this._paint();
      });
    }

    _paint() {
      const { canvas, ctx: c, w, h } = this;
      const dpr = window.devicePixelRatio || 1;
      if (canvas.width !== Math.round(w * dpr) || canvas.height !== Math.round(h * dpr)) {
        canvas.width = Math.round(w * dpr);
        canvas.height = Math.round(h * dpr);
        // Keep an intrinsically sized canvas from growing on every HiDPI resize.
        if (canvas.clientWidth !== w) canvas.style.width = w + "px";
        if (canvas.clientHeight !== h) canvas.style.height = h + "px";
      }
      c.setTransform(canvas.width / w, 0, 0, canvas.height / h, 0, 0);
      c.fillStyle = "#f6faff";
      c.fillRect(0, 0, w, h);
      c.lineCap = c.lineJoin = "round";
      c.textBaseline = "middle";
      this._grid();
      c.save();
      c.beginPath();
      c.rect(rulerX, 0, w - rulerX, h - rulerY);
      c.clip();
      const { spec, path, actual, target, collision } = this.data;
      if (box(spec?.bounds)) this._box(spec.bounds, false);
      for (const zone of spec?.keepouts || []) {
        if (box(zone)) this._box(zone, true);
      }
      const radius = (spec?.tool_radius_mm || 0) * this.scale;
      if (path?.length && path.every(point)) {
        c.beginPath();
        for (const p of path) c.lineTo(...this._project(p));
        if (radius > 1) this._stroke("#7454c426", 2 * radius);
        this._stroke("#7950c6", 2.5);
      }
      const labels = [];
      this._arm(actual, teal, radius, labels);
      this._arm(target, blue, radius, labels);
      this._arm(collision, red, radius, labels);
      const covered = new Set((spec?.keepouts || []).flatMap((b) => TwinMap.insideAnchors(b, actual)));
      for (const i of covered) {
        const [tx, ty] = this._project(actual[i]);
        c.beginPath();
        c.arc(tx, ty, 7, 0, 2 * Math.PI);
        this._stroke(red, 2.5);
        if (tx >= rulerX && tx <= this.w && ty >= 0 && ty <= this.h - rulerY)
          labels.push({ tx, ty, color: red, text: "J" + (i + 1) });
      }
      this._labels(labels);
      c.restore();
      if (this.cursor) this._readout();
    }

    _stroke(color, width, dash = []) {
      const c = this.ctx;
      c.lineWidth = width;
      c.strokeStyle = color;
      c.setLineDash(dash);
      c.stroke();
      c.setLineDash([]);
    }

    _grid() {
      const { ctx: c, w, h, scale } = this;
      const unit = 10 ** Math.floor(Math.log10(56 / scale));
      const step = [1, 2, 5, 10].find((n) => n * unit * scale >= 56) * unit;
      const [ox, oy] = this._screen(0, 0);
      const [u0, v1] = this._world([0, 0]),
        [u1, v0] = this._world([w, h]);
      c.save();
      c.font = mono;
      for (const major of [false, true]) {
        c.beginPath();
        for (let axis = 0; axis < 2; axis++) {
          const min = axis ? v0 : u0,
            max = axis ? v1 : u1;
          for (let i = Math.ceil((5 * min) / step); i <= (5 * max) / step; i++) {
            if ((i % 5 === 0) !== major) continue;
            const value = (i * step) / 5;
            const pos = Math.round(axis ? oy - value * scale : ox + value * scale) + 0.5;
            if (axis) {
              c.moveTo(0, pos);
              c.lineTo(w, pos);
            } else {
              c.moveTo(pos, 0);
              c.lineTo(pos, h);
            }
          }
        }
        this._stroke(major ? "#d3e2ef" : "#e7f0f8", 1);
      }
      c.beginPath();
      c.moveTo(0, oy);
      c.lineTo(w - 7, oy);
      c.moveTo(ox, h);
      c.lineTo(ox, 7);
      this._stroke("#8ba6bd", 1.2);
      c.fillStyle = "#f6faffec";
      c.fillRect(0, 0, rulerX, h);
      c.fillRect(0, h - rulerY, w, rulerY);
      c.fillStyle = "#58748d";
      c.textAlign = "center";
      c.fillText("mm", 21, h - 11);
      const digits = Math.max(0, -Math.floor(Math.log10(step)));
      for (let n = Math.ceil(u0 / step); n <= u1 / step; n++) {
        const x = ox + n * step * scale;
        if (x > 56 && x < w - 18) c.fillText((n * step).toFixed(digits), x, h - 11);
      }
      c.textAlign = "right";
      for (let n = Math.ceil(v0 / step); n <= v1 / step; n++) {
        const y = oy - n * step * scale;
        if (y > 9 && y < h - 30) c.fillText((n * step).toFixed(digits), 37, y, 35);
      }
      c.font = "bold " + font;
      c.fillStyle = "#405f7a";
      if (oy > 22 && oy < h - 28) {
        c.beginPath();
        c.moveTo(w - 5, oy);
        c.lineTo(w - 14, oy - 4);
        c.lineTo(w - 14, oy + 4);
        c.fill();
        c.fillText("XYZ"[this.axes[0]], w - 9, oy - 13);
      }
      if (ox > 47 && ox < w - 20) {
        c.beginPath();
        c.moveTo(ox, 5);
        c.lineTo(ox - 4, 14);
        c.lineTo(ox + 4, 14);
        c.fill();
        c.fillText("XYZ"[this.axes[1]], ox + 18, 13);
      }
      c.restore();
    }

    _box(b, forbidden) {
      const {
        ctx: c,
        scale,
        data: { spec },
      } = this;
      const [x, y2] = this._project(b.min),
        [x2, y] = this._project(b.max);
      const width = x2 - x,
        height = y2 - y;
      c.save();
      c.beginPath();
      c.rect(x, y, width, height);
      c.fillStyle = forbidden ? "#ffa92435" : "#358dcc08";
      c.fill();
      const margin = Math.max(0, spec.margin_mm || 0) * scale;
      if (margin > 0.5) {
        c.save();
        if (forbidden) c.rect(0, 0, this.w, this.h);
        c.clip("evenodd");
        c.beginPath();
        c.rect(x, y, width, height);
        this._stroke(forbidden ? "#e9962230" : "#5c90ba22", 2 * margin);
        c.restore();
        c.beginPath();
        c.rect(x, y, width, height);
      }
      this._stroke(forbidden ? amber : "#6c96b6", 1.5, forbidden ? [] : [7, 4]);
      if (forbidden && x2 >= rulerX && x < this.w && y2 >= 0 && y < this.h - rulerY) {
        c.font = "600 " + font;
        c.fillStyle = "#894c02";
        c.shadowColor = "#fff";
        c.shadowBlur = 3;
        const name = b.name || "禁入区";
        const textWidth = Math.min(c.measureText(name).width, 158);
        const outside = (height < 25 || width < textWidth + 12) && y > 24;
        c.fillText(
          name,
          clamp(x + (outside ? 0 : 6), rulerX + 6, this.w - textWidth - 6),
          clamp(y + (outside ? -10 : 14), 12, this.h - rulerY - 14),
          158,
        );
      }
      c.restore();
    }

    _arm(points, color, radius, labels) {
      if (!points?.length || !points.every(point)) return;
      const c = this.ctx,
        actual = color === teal;
      const joints = points.map((p) => this._project(p));
      const [tx, ty] = joints[joints.length - 1];
      c.save();
      if (radius > 1 && joints.length >= 2) {
        c.beginPath();
        c.moveTo(...joints[joints.length - 2]);
        c.lineTo(tx, ty);
        this._stroke(color + "23", 2 * radius);
      }
      c.beginPath();
      c.moveTo(...this._screen(0, 0));
      for (const p of joints) c.lineTo(...p);
      if (actual) this._stroke("#ffffffeb", 9);
      if (color === red) this._stroke(red + "35", 11);
      this._stroke(color, actual ? 6 : 3, color === blue ? [7, 6] : []);
      for (const [x, y] of joints.slice(0, 6)) {
        c.beginPath();
        c.arc(x, y, actual ? 5 : 3, 0, Math.PI * 2);
        c.fillStyle = "#fff";
        c.fill();
        this._stroke(color, actual ? 2.5 : 1.8);
      }
      c.beginPath();
      c.arc(tx, ty, actual ? 6 : 5, 0, Math.PI * 2);
      c.fillStyle = color;
      c.fill();
      this._stroke("#fff", 2);
      if (tx >= rulerX && tx <= this.w && ty >= 0 && ty <= this.h - rulerY) {
        labels.push({ tx, ty, color, text: actual ? "TCP" : color === blue ? "目标" : "受限姿态" });
      }
      c.restore();
    }

    // Multiple poses can project to exactly the same TCP in a given plane.
    _labels(labels) {
      const c = this.ctx,
        placed = [];
      c.save();
      c.font = "bold " + font;
      for (const { tx, ty, color, text } of labels) {
        const width = c.measureText(text).width;
        const right = tx + width + 16 < this.w;
        const x = right ? tx + 12 : tx - 12 - width;
        const y0 = clamp(ty, 10, this.h - rulerY - 10);
        const fits = (y) =>
          y >= 10 &&
          y < this.h - rulerY - 9 &&
          placed.every((p) => x > p.end + 4 || x + width < p.x - 4 || Math.abs(y - p.y) >= 17);
        const y = [0, 18, -18, 36, -36, 54, -54].map((d) => y0 + d).find(fits) ?? y0;
        placed.push({ x, end: x + width, y });
        if (Math.abs(y - ty) > 12) {
          c.beginPath();
          c.moveTo(tx, ty);
          c.lineTo(tx + (right ? 10 : -10), y);
          this._stroke(color, 1);
        }
        c.lineWidth = 4;
        c.strokeStyle = "#fff";
        c.fillStyle = color;
        c.strokeText(text, x, y);
        c.fillText(text, x, y);
      }
      c.restore();
    }

    _readout() {
      const { ctx: c, drag, cursor, w, h } = this;
      const [x, y] = cursor;
      const values = this._world(cursor);
      const rows = [values.map((n, i) => "XYZ"[this.axes[i]] + " " + n.toFixed(1)).join("   ") + " mm"];
      c.save();
      if (this.drawing && drag) {
        const [x0, y0] = drag.start;
        c.beginPath();
        c.rect(x0, y0, x - x0, y - y0);
        c.fillStyle = "#ffaa222b";
        c.fill();
        this._stroke(amber, 2, [5, 4]);
        const a = this._world(drag.start);
        rows.push(values.map((v, i) => Math.abs(v - a[i]).toFixed(1)).join(" × ") + " mm");
      }
      c.font = mono;
      const width = Math.max(...rows.map((s) => c.measureText(s).width)) + 18;
      const height = 9 + rows.length * 17;
      const left = Math.max(4, x + width + 18 < w ? x + 14 : x - width - 14);
      const top = y - height > 18 ? y - height - 14 : Math.min(h - height - 4, y + 14);
      c.fillStyle = "#19364dec";
      c.beginPath();
      c.roundRect(left, top, width, height, 5);
      c.fill();
      c.fillStyle = "#fff";
      rows.forEach((s, i) => c.fillText(s, left + 9, top + 13 + i * 17));
      c.restore();
    }
  }

  window.TwinMap = TwinMap;
})();
