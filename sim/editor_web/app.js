(() => {
  "use strict";

  const canvas = document.getElementById("fieldCanvas");
  const ctx = canvas.getContext("2d");

  const hudCoords = document.getElementById("hudCoords");
  const hudMeasure = document.getElementById("hudMeasure");
  const hudZoom = document.getElementById("hudZoom");
  const statusBadge = document.getElementById("statusBadge");
  const presetSelect = document.getElementById("presetSelect");
  const trackNameInput = document.getElementById("trackNameInput");

  const els = {
    fieldWidth: document.getElementById("fieldWidth"),
    fieldHeight: document.getElementById("fieldHeight"),
    strokeWidth: document.getElementById("strokeWidth"),
    dashLen: document.getElementById("dashLen"),
    gapLen: document.getElementById("gapLen"),
    startKind: document.getElementById("startKind"),
    startHeading: document.getElementById("startHeading"),
    finishKind: document.getElementById("finishKind"),
    finishHeading: document.getElementById("finishHeading"),
    finishWidth: document.getElementById("finishWidth"),
    finishHeight: document.getElementById("finishHeight"),
    bumpCount: document.getElementById("bumpCount"),
    bumpSpacing: document.getElementById("bumpSpacing"),
    bumpLength: document.getElementById("bumpLength"),
    bumpWidth: document.getElementById("bumpWidth"),
    bumpHeight: document.getElementById("bumpHeight"),
    bumpColor: document.getElementById("bumpColor"),
    obsShape: document.getElementById("obsShape"),
    obsRole: document.getElementById("obsRole"),
    obsDiam: document.getElementById("obsDiam"),
    obsHeight: document.getElementById("obsHeight"),
    obsColor: document.getElementById("obsColor"),
    obsPenalty: document.getElementById("obsPenalty"),
    optGlossiness: document.getElementById("optGlossiness"),
    optFriction: document.getElementById("optFriction"),
    optAmbientIr: document.getElementById("optAmbientIr"),
    optShininess: document.getElementById("optShininess"),
    valGlossiness: document.getElementById("valGlossiness"),
    valFriction: document.getElementById("valFriction"),
    valAmbientIr: document.getElementById("valAmbientIr"),
    lampZ: document.getElementById("lampZ"),
    lampIntensity: document.getElementById("lampIntensity"),
    lampIrRatio: document.getElementById("lampIrRatio"),
    chkSnapGrid: document.getElementById("chkSnapGrid"),
    chkShowGrid: document.getElementById("chkShowGrid"),
    chkEnforceR100: document.getElementById("chkEnforceR100"),
    selectionTitle: document.getElementById("selectionTitle"),
    selectionBody: document.getElementById("selectionBody"),
    objectsSummary: document.getElementById("objectsSummary"),
  };

  let track = createBlankTrack("custom_track");
  let activeTool = "select";
  let selected = null; // { kind: 'start'|'finish'|'stroke'|'invert'|'bump'|'obstacle'|'lamp', index: number }

  // Viewport: world (0,0) at bottom-left, +X right, +Y up, 1 world unit = 1 mm
  let zoom = 0.35;
  let panX = 60;
  let panY = 60;

  let isPanning = false;
  let panStart = { sx: 0, sy: 0, panX: 0, panY: 0 };
  let spaceDown = false;

  // Drawing / dragging state
  let dragState = null;
  let arcDraft = null; // { stage: 'radius'|'end', cx, cy, r, startDeg, endDeg }
  let cursorWorld = { x: 0, y: 0 };

  // Undo / Redo stacks
  const undoStack = [];
  const redoStack = [];

  function cloneTrack(t) {
    return JSON.parse(JSON.stringify(t));
  }

  function pushUndo() {
    undoStack.push(cloneTrack(track));
    if (undoStack.length > 40) undoStack.shift();
    redoStack.length = 0;
  }

  function createBlankTrack(name) {
    return {
      name,
      width_mm: 3000,
      height_mm: 2000,
      line_width_mm: 18.0,
      strokes: [],
      invert_zones: [],
      start_zone: {
        kind: "thin_line",
        cx_mm: 400.0,
        cy_mm: 400.0,
        heading_deg: 0.0,
        width_mm: 300.0,
        height_mm: 300.0,
        line_width_mm: 18.0,
        bar_length_mm: 120.0,
      },
      finish_zone: {
        kind: "border_box",
        cx_mm: 2400.0,
        cy_mm: 1600.0,
        heading_deg: 0.0,
        width_mm: 300.0,
        height_mm: 300.0,
        border_width_mm: 18.0,
        bar_length_mm: 120.0,
      },
      speed_bumps: [],
      obstacles: [],
      optics: {
        white_albedo: 0.9,
        black_albedo: 0.06,
        glossiness: 0.15,
        shininess: 64.0,
        friction_mu: 0.85,
      },
      lighting: {
        ambient_ir: 0.05,
        lamps: [
          {
            x_mm: 1500.0,
            y_mm: 1000.0,
            z_mm: 1500.0,
            intensity: 1.0,
            ir_ratio: 0.35,
            color_rgb: [1.0, 0.97, 0.92],
          },
        ],
      },
    };
  }

  function setStatus(msg, isError = false) {
    statusBadge.textContent = msg;
    statusBadge.classList.toggle("error", isError);
  }

  function worldToScreen(wx, wy) {
    return {
      x: panX + wx * zoom,
      y: canvas.height - (panY + wy * zoom),
    };
  }

  function screenToWorld(sx, sy) {
    return {
      x: (sx - panX) / zoom,
      y: (canvas.height - sy - panY) / zoom,
    };
  }

  function maybeSnap(pt) {
    if (!els.chkSnapGrid.checked) return { x: round1(pt.x), y: round1(pt.y) };
    return {
      x: Math.round(pt.x / 10) * 10,
      y: Math.round(pt.y / 10) * 10,
    };
  }

  function round1(v) {
    return Math.round(v * 10) / 10;
  }

  function snap15Deg(p0, p1) {
    const dx = p1.x - p0.x;
    const dy = p1.y - p0.y;
    const len = Math.hypot(dx, dy);
    if (len < 1e-3) return p1;
    const ang = Math.atan2(dy, dx);
    const step = (15 * Math.PI) / 180;
    const snapped = Math.round(ang / step) * step;
    return {
      x: round1(p0.x + len * Math.cos(snapped)),
      y: round1(p0.y + len * Math.sin(snapped)),
    };
  }

  function fitView() {
    const pad = 48;
    const availW = Math.max(200, canvas.width - pad * 2);
    const availH = Math.max(200, canvas.height - pad * 2);
    zoom = Math.min(availW / track.width_mm, availH / track.height_mm);
    panX = (canvas.width - track.width_mm * zoom) * 0.5;
    panY = (canvas.height - track.height_mm * zoom) * 0.5;
    updateZoomHud();
    render();
  }

  function updateZoomHud() {
    hudZoom.textContent = `Zoom: ${Math.round(zoom * 100)}%`;
  }

  function resizeCanvas() {
    const rect = canvas.parentElement.getBoundingClientRect();
    canvas.width = Math.max(300, Math.floor(rect.width));
    canvas.height = Math.max(200, Math.floor(rect.height));
    render();
  }

  function syncInspectorFromTrack() {
    trackNameInput.value = track.name || "custom_track";
    els.fieldWidth.value = track.width_mm;
    els.fieldHeight.value = track.height_mm;
    els.strokeWidth.value = track.line_width_mm ?? 18;

    els.startKind.value = track.start_zone.kind;
    els.startHeading.value = track.start_zone.heading_deg;
    els.finishKind.value = track.finish_zone.kind;
    els.finishHeading.value = track.finish_zone.heading_deg;
    els.finishWidth.value = track.finish_zone.width_mm;
    els.finishHeight.value = track.finish_zone.height_mm;

    els.optGlossiness.value = track.optics.glossiness;
    els.valGlossiness.textContent = Number(track.optics.glossiness).toFixed(2);
    els.optFriction.value = track.optics.friction_mu;
    els.valFriction.textContent = Number(track.optics.friction_mu).toFixed(2);
    els.optShininess.value = track.optics.shininess;
    els.optAmbientIr.value = track.lighting.ambient_ir;
    els.valAmbientIr.textContent = Number(track.lighting.ambient_ir).toFixed(2);

    renderObjectsSummary();
    renderSelectionPanel();
  }

  function renderObjectsSummary() {
    const box = els.objectsSummary;
    box.innerHTML = "";
    const addRow = (label, kind, index) => {
      const div = document.createElement("div");
      div.className = "obj-item";
      if (selected && selected.kind === kind && selected.index === index) {
        div.classList.add("selected");
      }
      div.textContent = label;
      div.addEventListener("click", () => {
        selected = { kind, index };
        renderSelectionPanel();
        renderObjectsSummary();
        render();
      });
      box.appendChild(div);
    };

    addRow(`Start (${track.start_zone.cx_mm}, ${track.start_zone.cy_mm})`, "start", 0);
    addRow(`Finish (${track.finish_zone.cx_mm}, ${track.finish_zone.cy_mm})`, "finish", 0);
    track.invert_zones.forEach((z, i) =>
      addRow(`Invert #${i + 1} (${Math.round(z.width_mm)}x${Math.round(z.height_mm)})`, "invert", i)
    );
    track.speed_bumps.forEach((b, i) =>
      addRow(`Bumps #${i + 1} (${b.count}x ${b.height_mm}mm)`, "bump", i)
    );
    track.obstacles.forEach((o, i) =>
      addRow(`${o.role === "penalty_prop" ? "Prop" : "Obs"} #${i + 1} (${o.shape})`, "obstacle", i)
    );
    track.lighting.lamps.forEach((l, i) =>
      addRow(`Lamp #${i + 1} (${Math.round(l.x_mm)}, ${Math.round(l.y_mm)}, z=${Math.round(l.z_mm)})`, "lamp", i)
    );
    const strokeInfo = document.createElement("div");
    strokeInfo.style.color = "#8b949e";
    strokeInfo.style.padding = "4px 2px";
    strokeInfo.textContent = `Strokes: ${track.strokes.length}`;
    box.appendChild(strokeInfo);
  }

  function renderSelectionPanel() {
    if (!selected) {
      els.selectionTitle.textContent = `Tool: ${activeTool.toUpperCase()}`;
      els.selectionBody.innerHTML =
        `<div style="color:#8b949e">Click an object on canvas or in Objects Summary to edit properties. Hold <b>Space</b> or Middle-Mouse to pan; Scroll to zoom.</div>`;
      return;
    }

    const { kind, index } = selected;
    els.selectionTitle.textContent = `Selected: ${kind} #${index + 1}`;
    const body = els.selectionBody;
    body.innerHTML = "";

    const addField = (label, value, type, onChange, step = "1") => {
      const wrap = document.createElement("label");
      wrap.style.display = "flex";
      wrap.style.flexDirection = "column";
      wrap.style.gap = "2px";
      wrap.style.fontSize = "11px";
      wrap.style.color = "#8b949e";
      wrap.textContent = label;
      const inp = document.createElement("input");
      inp.type = type;
      inp.value = value;
      if (type === "number") inp.step = step;
      inp.addEventListener("change", () => {
        pushUndo();
        onChange(type === "number" ? parseFloat(inp.value) : inp.value);
        syncInspectorFromTrack();
        render();
      });
      wrap.appendChild(inp);
      return wrap;
    };

    const grid = document.createElement("div");
    grid.className = "form-grid";

    if (kind === "start") {
      grid.appendChild(addField("cx (mm)", track.start_zone.cx_mm, "number", (v) => (track.start_zone.cx_mm = v)));
      grid.appendChild(addField("cy (mm)", track.start_zone.cy_mm, "number", (v) => (track.start_zone.cy_mm = v)));
      grid.appendChild(addField("heading (°)", track.start_zone.heading_deg, "number", (v) => (track.start_zone.heading_deg = v), "5"));
    } else if (kind === "finish") {
      grid.appendChild(addField("cx (mm)", track.finish_zone.cx_mm, "number", (v) => (track.finish_zone.cx_mm = v)));
      grid.appendChild(addField("cy (mm)", track.finish_zone.cy_mm, "number", (v) => (track.finish_zone.cy_mm = v)));
      grid.appendChild(addField("heading (°)", track.finish_zone.heading_deg, "number", (v) => (track.finish_zone.heading_deg = v), "5"));
    } else if (kind === "invert" && track.invert_zones[index]) {
      const z = track.invert_zones[index];
      grid.appendChild(addField("cx (mm)", z.cx_mm, "number", (v) => (z.cx_mm = v)));
      grid.appendChild(addField("cy (mm)", z.cy_mm, "number", (v) => (z.cy_mm = v)));
      grid.appendChild(addField("width (mm)", z.width_mm, "number", (v) => (z.width_mm = Math.max(10, v))));
      grid.appendChild(addField("height (mm)", z.height_mm, "number", (v) => (z.height_mm = Math.max(10, v))));
      grid.appendChild(addField("angle (°)", z.angle_deg, "number", (v) => (z.angle_deg = v), "5"));
    } else if (kind === "bump" && track.speed_bumps[index]) {
      const b = track.speed_bumps[index];
      grid.appendChild(addField("cx (mm)", b.cx_mm, "number", (v) => (b.cx_mm = v)));
      grid.appendChild(addField("cy (mm)", b.cy_mm, "number", (v) => (b.cy_mm = v)));
      grid.appendChild(addField("heading (°)", b.heading_deg, "number", (v) => (b.heading_deg = v), "5"));
      grid.appendChild(addField("count", b.count, "number", (v) => (b.count = Math.max(1, Math.round(v)))));
      grid.appendChild(addField("spacing (mm)", b.spacing_mm, "number", (v) => (b.spacing_mm = Math.max(10, v))));
      grid.appendChild(addField("height (mm)", b.height_mm, "number", (v) => (b.height_mm = Math.max(1, v)), "0.5"));
    } else if (kind === "obstacle" && track.obstacles[index]) {
      const o = track.obstacles[index];
      grid.appendChild(addField("cx (mm)", o.cx_mm, "number", (v) => (o.cx_mm = v)));
      grid.appendChild(addField("cy (mm)", o.cy_mm, "number", (v) => (o.cy_mm = v)));
      grid.appendChild(addField("diam (mm)", o.diameter_mm, "number", (v) => (o.diameter_mm = o.width_mm = o.depth_mm = Math.max(5, v))));
      grid.appendChild(addField("height (mm)", o.height_mm, "number", (v) => (o.height_mm = Math.max(5, v))));
      grid.appendChild(addField("penalty (s)", o.penalty_s, "number", (v) => (o.penalty_s = Math.max(0, v)), "0.5"));
    } else if (kind === "lamp" && track.lighting.lamps[index]) {
      const l = track.lighting.lamps[index];
      grid.appendChild(addField("x (mm)", l.x_mm, "number", (v) => (l.x_mm = v)));
      grid.appendChild(addField("y (mm)", l.y_mm, "number", (v) => (l.y_mm = v)));
      grid.appendChild(addField("z (mm)", l.z_mm, "number", (v) => (l.z_mm = Math.max(60, v))));
      grid.appendChild(addField("intensity", l.intensity, "number", (v) => (l.intensity = Math.max(0, v)), "0.1"));
      grid.appendChild(addField("ir_ratio", l.ir_ratio, "number", (v) => (l.ir_ratio = Math.max(0, v)), "0.05"));
    } else if (kind === "stroke" && track.strokes[index]) {
      const s = track.strokes[index];
      grid.appendChild(addField("width (mm)", s.width_mm, "number", (v) => (s.width_mm = Math.max(2, v))));
      if (s.kind === "dashed" || s.dash_pattern_mm) {
        const d0 = (s.dash_pattern_mm && s.dash_pattern_mm[0]) || 40;
        const d1 = (s.dash_pattern_mm && s.dash_pattern_mm[1]) || 60;
        grid.appendChild(addField("dash (mm)", d0, "number", (v) => (s.dash_pattern_mm = [Math.max(2, v), d1])));
        grid.appendChild(addField("gap (mm)", d1, "number", (v) => (s.dash_pattern_mm = [d0, Math.max(2, v)])));
      }
      if (s.kind === "arc") {
        grid.appendChild(addField("radius (mm)", s.radius_mm, "number", (v) => (s.radius_mm = Math.max(20, v))));
        grid.appendChild(addField("start (°)", s.start_deg, "number", (v) => (s.start_deg = v), "5"));
        grid.appendChild(addField("end (°)", s.end_deg, "number", (v) => (s.end_deg = v), "5"));
      }
    }
    body.appendChild(grid);
  }

  // --- Geometry helpers ---
  function strokeToPoints(s) {
    if (s.kind === "arc" && s.center_mm && s.radius_mm != null) {
      const [cx, cy] = s.center_mm;
      const r = s.radius_mm;
      const a0 = s.start_deg ?? 0;
      const a1 = s.end_deg ?? 0;
      const arcLen = Math.abs(((a1 - a0) * Math.PI) / 180) * r;
      const steps = Math.max(16, Math.ceil(arcLen / 4));
      const pts = [];
      for (let i = 0; i <= steps; i++) {
        const t = i / steps;
        const ang = ((a0 + (a1 - a0) * t) * Math.PI) / 180;
        pts.push([cx + r * Math.cos(ang), cy + r * Math.sin(ang)]);
      }
      return pts;
    }
    return s.points_mm || [];
  }

  function distPointToSeg(px, py, x0, y0, x1, y1) {
    const dx = x1 - x0;
    const dy = y1 - y0;
    const len2 = dx * dx + dy * dy;
    if (len2 < 1e-6) return Math.hypot(px - x0, py - y0);
    const t = Math.max(0, Math.min(1, ((px - x0) * dx + (py - y0) * dy) / len2));
    return Math.hypot(px - (x0 + t * dx), py - (y0 + t * dy));
  }

  function simplifyRdp(pts, eps) {
    if (pts.length <= 2) return pts;
    let maxD = 0;
    let idx = 0;
    const [x0, y0] = pts[0];
    const [x1, y1] = pts[pts.length - 1];
    for (let i = 1; i < pts.length - 1; i++) {
      const d = distPointToSeg(pts[i][0], pts[i][1], x0, y0, x1, y1);
      if (d > maxD) {
        maxD = d;
        idx = i;
      }
    }
    if (maxD > eps) {
      const left = simplifyRdp(pts.slice(0, idx + 1), eps);
      const right = simplifyRdp(pts.slice(idx), eps);
      return left.slice(0, -1).concat(right);
    }
    return [pts[0], pts[pts.length - 1]];
  }

  function hitTest(wx, wy) {
    const tol = Math.max(25, 14 / zoom);
    // Lamps, obstacles, bumps, start, finish, invert, strokes
    for (let i = track.lighting.lamps.length - 1; i >= 0; i--) {
      const l = track.lighting.lamps[i];
      if (Math.hypot(wx - l.x_mm, wy - l.y_mm) <= Math.max(35, tol)) {
        return { kind: "lamp", index: i };
      }
    }
    for (let i = track.obstacles.length - 1; i >= 0; i--) {
      const o = track.obstacles[i];
      if (Math.hypot(wx - o.cx_mm, wy - o.cy_mm) <= Math.max(o.diameter_mm, tol)) {
        return { kind: "obstacle", index: i };
      }
    }
    for (let i = track.speed_bumps.length - 1; i >= 0; i--) {
      const b = track.speed_bumps[i];
      if (Math.hypot(wx - b.cx_mm, wy - b.cy_mm) <= Math.max(80, b.length_mm * 0.6)) {
        return { kind: "bump", index: i };
      }
    }
    if (Math.hypot(wx - track.start_zone.cx_mm, wy - track.start_zone.cy_mm) <= 80) {
      return { kind: "start", index: 0 };
    }
    if (Math.hypot(wx - track.finish_zone.cx_mm, wy - track.finish_zone.cy_mm) <= 160) {
      return { kind: "finish", index: 0 };
    }
    for (let i = track.invert_zones.length - 1; i >= 0; i--) {
      const z = track.invert_zones[i];
      if (
        Math.abs(wx - z.cx_mm) <= z.width_mm * 0.5 &&
        Math.abs(wy - z.cy_mm) <= z.height_mm * 0.5
      ) {
        return { kind: "invert", index: i };
      }
    }
    for (let i = track.strokes.length - 1; i >= 0; i--) {
      const pts = strokeToPoints(track.strokes[i]);
      const w = (track.strokes[i].width_mm || 18) * 0.5 + tol * 0.5;
      for (let j = 0; j < pts.length - 1; j++) {
        if (distPointToSeg(wx, wy, pts[j][0], pts[j][1], pts[j + 1][0], pts[j + 1][1]) <= w) {
          return { kind: "stroke", index: i };
        }
      }
    }
    return null;
  }

  function deleteItem(target) {
    if (!target) return;
    if (target.kind === "stroke") track.strokes.splice(target.index, 1);
    else if (target.kind === "invert") track.invert_zones.splice(target.index, 1);
    else if (target.kind === "bump") track.speed_bumps.splice(target.index, 1);
    else if (target.kind === "obstacle") track.obstacles.splice(target.index, 1);
    else if (target.kind === "lamp") track.lighting.lamps.splice(target.index, 1);
    else return;
    if (selected && selected.kind === target.kind && selected.index === target.index) {
      selected = null;
    }
  }

  // --- Rendering ---
  function drawStrokePath(s) {
    const pts = strokeToPoints(s);
    if (pts.length < 2) return;
    ctx.save();
    ctx.lineWidth = s.width_mm;
    ctx.lineCap = "round";
    ctx.lineJoin = "round";
    if (s.dash_pattern_mm && s.dash_pattern_mm.length >= 2) {
      ctx.setLineDash(s.dash_pattern_mm);
    } else {
      ctx.setLineDash([]);
    }
    ctx.beginPath();
    ctx.moveTo(pts[0][0], pts[0][1]);
    for (let i = 1; i < pts.length; i++) {
      ctx.lineTo(pts[i][0], pts[i][1]);
    }
    ctx.stroke();
    ctx.restore();
  }

  function drawZoneMarkerWorld(z, isFinish, strokeColor) {
    ctx.save();
    ctx.translate(z.cx_mm, z.cy_mm);
    ctx.rotate((z.heading_deg * Math.PI) / 180);
    const lw = isFinish ? z.border_width_mm : z.line_width_mm;
    ctx.fillStyle = strokeColor;
    ctx.strokeStyle = strokeColor;
    if (z.kind === "thin_line") {
      ctx.lineWidth = lw;
      ctx.lineCap = "round";
      ctx.beginPath();
      ctx.moveTo(0, -z.bar_length_mm * 0.5);
      ctx.lineTo(0, z.bar_length_mm * 0.5);
      ctx.stroke();
    } else if (z.kind === "solid_box") {
      ctx.fillRect(-z.width_mm * 0.5, -z.height_mm * 0.5, z.width_mm, z.height_mm);
    } else if (z.kind === "border_box") {
      ctx.lineWidth = lw;
      ctx.strokeRect(
        -z.width_mm * 0.5 + lw * 0.5,
        -z.height_mm * 0.5 + lw * 0.5,
        z.width_mm - lw,
        z.height_mm - lw
      );
    }
    ctx.restore();
  }

  function render() {
    ctx.clearRect(0, 0, canvas.width, canvas.height);

    // Apply world transform: +X right, +Y up, origin bottom-left
    ctx.save();
    ctx.translate(panX, canvas.height - panY);
    ctx.scale(zoom, -zoom);

    // 1. Field white mat
    ctx.fillStyle = "#eef1f5";
    ctx.fillRect(0, 0, track.width_mm, track.height_mm);

    // 2. Grid (100 mm minor, 500 mm major)
    if (els.chkShowGrid.checked) {
      ctx.lineWidth = 1 / zoom;
      for (let x = 0; x <= track.width_mm; x += 100) {
        ctx.strokeStyle = x % 500 === 0 ? "rgba(0,0,0,0.16)" : "rgba(0,0,0,0.06)";
        ctx.beginPath();
        ctx.moveTo(x, 0);
        ctx.lineTo(x, track.height_mm);
        ctx.stroke();
      }
      for (let y = 0; y <= track.height_mm; y += 100) {
        ctx.strokeStyle = y % 500 === 0 ? "rgba(0,0,0,0.16)" : "rgba(0,0,0,0.06)";
        ctx.beginPath();
        ctx.moveTo(0, y);
        ctx.lineTo(track.width_mm, y);
        ctx.stroke();
      }
    }

    // 3. Invert Zones background (black mat)
    track.invert_zones.forEach((z, idx) => {
      ctx.save();
      ctx.translate(z.cx_mm, z.cy_mm);
      ctx.rotate(((z.angle_deg || 0) * Math.PI) / 180);
      ctx.fillStyle = "#14161a";
      ctx.fillRect(-z.width_mm * 0.5, -z.height_mm * 0.5, z.width_mm, z.height_mm);
      if (selected && selected.kind === "invert" && selected.index === idx) {
        ctx.strokeStyle = "#58a6ff";
        ctx.lineWidth = 3 / zoom;
        ctx.strokeRect(-z.width_mm * 0.5, -z.height_mm * 0.5, z.width_mm, z.height_mm);
      }
      ctx.restore();
    });

    // 4. Normal strokes (black)
    track.strokes.forEach((s, idx) => {
      const isSel = selected && selected.kind === "stroke" && selected.index === idx;
      ctx.strokeStyle = isSel ? "#1f6feb" : "#141414";
      drawStrokePath(s);
    });

    // 5. Inverted strokes clipped inside invert zones (white)
    if (track.invert_zones.length > 0) {
      ctx.save();
      ctx.beginPath();
      track.invert_zones.forEach((z) => {
        ctx.save();
        ctx.translate(z.cx_mm, z.cy_mm);
        ctx.rotate(((z.angle_deg || 0) * Math.PI) / 180);
        ctx.rect(-z.width_mm * 0.5, -z.height_mm * 0.5, z.width_mm, z.height_mm);
        ctx.restore();
      });
      // Reconstruct polygon clip without nested transform issue:
      ctx.restore();

      track.invert_zones.forEach((z) => {
        ctx.save();
        ctx.translate(z.cx_mm, z.cy_mm);
        ctx.rotate(((z.angle_deg || 0) * Math.PI) / 180);
        ctx.beginPath();
        ctx.rect(-z.width_mm * 0.5, -z.height_mm * 0.5, z.width_mm, z.height_mm);
        ctx.clip();
        ctx.rotate((-(z.angle_deg || 0) * Math.PI) / 180);
        ctx.translate(-z.cx_mm, -z.cy_mm);
        ctx.strokeStyle = "#f2f4f8";
        track.strokes.forEach((s) => drawStrokePath(s));
        ctx.restore();
      });
    }

    // 6. Start & Finish Zones
    drawZoneMarkerWorld(track.start_zone, false, "#141414");
    drawZoneMarkerWorld(track.finish_zone, true, "#141414");

    // Start overlay: green heading arrow + robot footprint (145 fwd, 60 rear, 165 wide)
    {
      const s = track.start_zone;
      ctx.save();
      ctx.translate(s.cx_mm, s.cy_mm);
      ctx.rotate((s.heading_deg * Math.PI) / 180);
      ctx.strokeStyle = "#2ea043";
      ctx.fillStyle = "rgba(46, 160, 67, 0.16)";
      ctx.lineWidth = 2.5 / zoom;
      ctx.fillRect(-60, -82.5, 205, 165);
      ctx.strokeRect(-60, -82.5, 205, 165);
      // Heading arrow
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(130, 0);
      ctx.lineTo(105, 16);
      ctx.moveTo(130, 0);
      ctx.lineTo(105, -16);
      ctx.stroke();
      ctx.restore();
    }

    // Finish overlay badge
    {
      const f = track.finish_zone;
      ctx.save();
      ctx.strokeStyle = selected?.kind === "finish" ? "#58a6ff" : "rgba(56, 139, 253, 0.6)";
      ctx.lineWidth = 2.5 / zoom;
      ctx.translate(f.cx_mm, f.cy_mm);
      ctx.rotate((f.heading_deg * Math.PI) / 180);
      ctx.strokeRect(-f.width_mm * 0.5, -f.height_mm * 0.5, f.width_mm, f.height_mm);
      ctx.restore();
    }

    // 7. Speed Bump Groups
    const colorMap = {
      white: "#ffffff",
      black: "#22252a",
      yellow: "#f1c40f",
      red: "#e5534b",
    };
    track.speed_bumps.forEach((b, idx) => {
      ctx.save();
      ctx.translate(b.cx_mm, b.cy_mm);
      ctx.rotate((b.heading_deg * Math.PI) / 180);
      const startOffset = -((b.count - 1) * b.spacing_mm) * 0.5;
      for (let i = 0; i < b.count; i++) {
        const bx = startOffset + i * b.spacing_mm;
        ctx.fillStyle = colorMap[b.color] || "#ffffff";
        ctx.strokeStyle = selected?.kind === "bump" && selected.index === idx ? "#58a6ff" : "#f0883e";
        ctx.lineWidth = 2 / zoom;
        ctx.fillRect(bx - b.width_mm * 0.5, -b.length_mm * 0.5, b.width_mm, b.length_mm);
        ctx.strokeRect(bx - b.width_mm * 0.5, -b.length_mm * 0.5, b.width_mm, b.length_mm);
      }
      ctx.restore();
    });

    // 8. Obstacles & Penalty Props
    track.obstacles.forEach((o, idx) => {
      ctx.save();
      ctx.translate(o.cx_mm, o.cy_mm);
      ctx.rotate(((o.yaw_deg || 0) * Math.PI) / 180);
      ctx.fillStyle = colorMap[o.color] || "#f1c40f";
      ctx.strokeStyle =
        selected?.kind === "obstacle" && selected.index === idx
          ? "#58a6ff"
          : o.role === "penalty_prop"
          ? "#f85149"
          : "#111";
      ctx.lineWidth = 2.5 / zoom;
      if (o.shape === "cylinder") {
        ctx.beginPath();
        ctx.arc(0, 0, o.diameter_mm * 0.5, 0, Math.PI * 2);
        ctx.fill();
        ctx.stroke();
      } else {
        ctx.fillRect(-o.width_mm * 0.5, -o.depth_mm * 0.5, o.width_mm, o.depth_mm);
        ctx.strokeRect(-o.width_mm * 0.5, -o.depth_mm * 0.5, o.width_mm, o.depth_mm);
      }
      ctx.restore();
    });

    // 9. Lamps
    track.lighting.lamps.forEach((l, idx) => {
      ctx.save();
      ctx.translate(l.x_mm, l.y_mm);
      const grad = ctx.createRadialGradient(0, 0, 5, 0, 0, 180);
      grad.addColorStop(0, "rgba(255, 220, 120, 0.55)");
      grad.addColorStop(1, "rgba(255, 220, 120, 0.0)");
      ctx.fillStyle = grad;
      ctx.beginPath();
      ctx.arc(0, 0, 180, 0, Math.PI * 2);
      ctx.fill();
      ctx.fillStyle = "#ffd33d";
      ctx.strokeStyle = selected?.kind === "lamp" && selected.index === idx ? "#58a6ff" : "#a37100";
      ctx.lineWidth = 2 / zoom;
      ctx.beginPath();
      ctx.arc(0, 0, 16, 0, Math.PI * 2);
      ctx.fill();
      ctx.stroke();
      ctx.restore();
    });

    // 10. Active Draft Previews
    if (dragState) {
      ctx.save();
      if (dragState.tool === "line" || dragState.tool === "dashed") {
        ctx.strokeStyle = "#1f6feb";
        ctx.lineWidth = Number(els.strokeWidth.value) || 18;
        ctx.lineCap = "round";
        if (dragState.tool === "dashed") {
          ctx.setLineDash([Number(els.dashLen.value) || 40, Number(els.gapLen.value) || 60]);
        }
        ctx.beginPath();
        ctx.moveTo(dragState.p0.x, dragState.p0.y);
        ctx.lineTo(dragState.p1.x, dragState.p1.y);
        ctx.stroke();
      } else if (dragState.tool === "pen" && dragState.pts.length >= 2) {
        ctx.strokeStyle = "#1f6feb";
        ctx.lineWidth = Number(els.strokeWidth.value) || 18;
        ctx.lineCap = "round";
        ctx.lineJoin = "round";
        ctx.beginPath();
        ctx.moveTo(dragState.pts[0][0], dragState.pts[0][1]);
        for (let i = 1; i < dragState.pts.length; i++) ctx.lineTo(dragState.pts[i][0], dragState.pts[i][1]);
        ctx.stroke();
      } else if (dragState.tool === "invert") {
        const x = Math.min(dragState.p0.x, dragState.p1.x);
        const y = Math.min(dragState.p0.y, dragState.p1.y);
        const w = Math.abs(dragState.p1.x - dragState.p0.x);
        const h = Math.abs(dragState.p1.y - dragState.p0.y);
        ctx.fillStyle = "rgba(20, 22, 26, 0.55)";
        ctx.strokeStyle = "#58a6ff";
        ctx.lineWidth = 2 / zoom;
        ctx.fillRect(x, y, w, h);
        ctx.strokeRect(x, y, w, h);
      } else if (dragState.tool === "start" || dragState.tool === "finish") {
        ctx.strokeStyle = "#3fb950";
        ctx.lineWidth = 3 / zoom;
        ctx.beginPath();
        ctx.moveTo(dragState.p0.x, dragState.p0.y);
        ctx.lineTo(dragState.p1.x, dragState.p1.y);
        ctx.stroke();
      }
      ctx.restore();
    }

    if (arcDraft) {
      ctx.save();
      ctx.strokeStyle = "#f0883e";
      ctx.lineWidth = 2 / zoom;
      ctx.beginPath();
      ctx.arc(arcDraft.cx, arcDraft.cy, 8 / zoom, 0, Math.PI * 2);
      ctx.stroke();
      if (arcDraft.stage === "radius") {
        const r = Math.hypot(cursorWorld.x - arcDraft.cx, cursorWorld.y - arcDraft.cy);
        ctx.setLineDash([8 / zoom, 6 / zoom]);
        ctx.beginPath();
        ctx.arc(arcDraft.cx, arcDraft.cy, r, 0, Math.PI * 2);
        ctx.stroke();
      } else if (arcDraft.stage === "end") {
        const sPreview = {
          kind: "arc",
          center_mm: [arcDraft.cx, arcDraft.cy],
          radius_mm: arcDraft.r,
          start_deg: arcDraft.startDeg,
          end_deg: arcDraft.endDeg,
          width_mm: Number(els.strokeWidth.value) || 18,
        };
        ctx.strokeStyle = "#1f6feb";
        drawStrokePath(sPreview);
      }
      ctx.restore();
    }

    // Mat border
    ctx.strokeStyle = "#30363d";
    ctx.lineWidth = 2 / zoom;
    ctx.strokeRect(0, 0, track.width_mm, track.height_mm);

    // 11. Spawn Override / Placed 3D Robot Marker
    if (track.spawn_override) {
      const sp = track.spawn_override;
      ctx.save();
      ctx.translate(sp.x_mm, sp.y_mm);
      ctx.rotate(((sp.heading_deg || 0) * Math.PI) / 180);
      ctx.fillStyle = "rgba(31, 111, 235, 0.28)";
      ctx.strokeStyle = "#58a6ff";
      ctx.lineWidth = 2.5 / zoom;
      ctx.fillRect(-60, -82.5, 205, 165);
      ctx.strokeRect(-60, -82.5, 205, 165);
      ctx.beginPath();
      ctx.moveTo(0, 0);
      ctx.lineTo(130, 0);
      ctx.lineTo(105, -18);
      ctx.moveTo(130, 0);
      ctx.lineTo(105, 18);
      ctx.stroke();
      ctx.restore();
    }

    if (dragState && dragState.tool === "robot_pose") {
      ctx.save();
      ctx.strokeStyle = "#d29922";
      ctx.lineWidth = 3 / zoom;
      ctx.beginPath();
      ctx.arc(dragState.p0.x, dragState.p0.y, 18, 0, Math.PI * 2);
      ctx.moveTo(dragState.p0.x, dragState.p0.y);
      ctx.lineTo(dragState.p1.x, dragState.p1.y);
      ctx.stroke();
      ctx.restore();
    }

    ctx.restore();
  }

  // --- Mouse & Keyboard Events ---
  canvas.addEventListener("contextmenu", (e) => e.preventDefault());

  canvas.addEventListener("wheel", (e) => {
    e.preventDefault();
    const rect = canvas.getBoundingClientRect();
    const sx = e.clientX - rect.left;
    const sy = e.clientY - rect.top;
    const before = screenToWorld(sx, sy);
    const factor = e.deltaY < 0 ? 1.12 : 1 / 1.12;
    zoom = Math.max(0.08, Math.min(4.0, zoom * factor));
    const after = screenToWorld(sx, sy);
    panX += (after.x - before.x) * zoom;
    panY += (after.y - before.y) * zoom;
    updateZoomHud();
    render();
  }, { passive: false });

  canvas.addEventListener("mousedown", (e) => {
    const rect = canvas.getBoundingClientRect();
    const sx = e.clientX - rect.left;
    const sy = e.clientY - rect.top;
    if (e.button === 1 || e.button === 2 || spaceDown) {
      isPanning = true;
      panStart = { sx, sy, panX, panY };
      return;
    }
    if (e.button !== 0) return;

    const rawW = screenToWorld(sx, sy);
    const w = maybeSnap(rawW);

    if (activeTool === "select") {
      const hit = hitTest(rawW.x, rawW.y);
      selected = hit;
      renderSelectionPanel();
      renderObjectsSummary();
      if (hit && hit.kind !== "stroke") {
        pushUndo();
        dragState = { tool: "move", hit, lastW: w };
      }
      render();
      return;
    }

    if (activeTool === "erase") {
      const hit = hitTest(rawW.x, rawW.y);
      if (hit) {
        pushUndo();
        deleteItem(hit);
        syncInspectorFromTrack();
        render();
      }
      return;
    }

    if (activeTool === "line" || activeTool === "dashed" || activeTool === "invert") {
      dragState = { tool: activeTool, p0: w, p1: w };
      render();
      return;
    }

    if (activeTool === "pen") {
      dragState = { tool: "pen", pts: [[w.x, w.y]] };
      render();
      return;
    }

    if (activeTool === "arc") {
      if (!arcDraft) {
        arcDraft = { stage: "radius", cx: w.x, cy: w.y, r: 150, startDeg: 0, endDeg: 90 };
        hudMeasure.textContent = "Arc: click start point on circle (R >= 100 mm)";
      } else if (arcDraft.stage === "radius") {
        let r = Math.hypot(w.x - arcDraft.cx, w.y - arcDraft.cy);
        if (els.chkEnforceR100.checked && r < 100) {
          r = 100;
          setStatus("Arc R clamped to >= 100 mm");
        }
        const startDeg = round1((Math.atan2(w.y - arcDraft.cy, w.x - arcDraft.cx) * 180) / Math.PI);
        arcDraft.r = round1(r);
        arcDraft.startDeg = startDeg;
        arcDraft.endDeg = startDeg;
        arcDraft.stage = "end";
        hudMeasure.textContent = `Arc R=${arcDraft.r}mm: click end angle (Shift=CW)`;
      } else if (arcDraft.stage === "end") {
        pushUndo();
        track.strokes.push({
          kind: "arc",
          points_mm: [],
          width_mm: Number(els.strokeWidth.value) || 18,
          dash_pattern_mm: null,
          center_mm: [arcDraft.cx, arcDraft.cy],
          radius_mm: arcDraft.r,
          start_deg: arcDraft.startDeg,
          end_deg: arcDraft.endDeg,
        });
        arcDraft = null;
        hudMeasure.textContent = "Tool: Arc";
        syncInspectorFromTrack();
        render();
      }
      return;
    }

    if (activeTool === "start" || activeTool === "finish" || activeTool === "robot_pose") {
      dragState = { tool: activeTool, p0: w, p1: w };
      render();
      return;
    }

    if (activeTool === "bump") {
      pushUndo();
      track.speed_bumps.push({
        cx_mm: w.x,
        cy_mm: w.y,
        heading_deg: 0.0,
        count: Number(els.bumpCount.value) || 3,
        spacing_mm: Number(els.bumpSpacing.value) || 100,
        length_mm: Number(els.bumpLength.value) || 100,
        width_mm: Number(els.bumpWidth.value) || 18,
        height_mm: Number(els.bumpHeight.value) || 6,
        color: els.bumpColor.value,
        rgba: null,
      });
      selected = { kind: "bump", index: track.speed_bumps.length - 1 };
      syncInspectorFromTrack();
      render();
      return;
    }

    if (activeTool === "obstacle") {
      pushUndo();
      const d = Number(els.obsDiam.value) || 20;
      track.obstacles.push({
        shape: els.obsShape.value,
        role: els.obsRole.value,
        cx_mm: w.x,
        cy_mm: w.y,
        diameter_mm: d,
        width_mm: d,
        depth_mm: d,
        height_mm: Number(els.obsHeight.value) || 50,
        yaw_deg: 0.0,
        color: els.obsColor.value,
        penalty_s: Number(els.obsPenalty.value) || 5.0,
        mass_g: 30.0,
      });
      selected = { kind: "obstacle", index: track.obstacles.length - 1 };
      syncInspectorFromTrack();
      render();
      return;
    }

    if (activeTool === "lamp") {
      pushUndo();
      track.lighting.lamps.push({
        x_mm: w.x,
        y_mm: w.y,
        z_mm: Number(els.lampZ.value) || 1500,
        intensity: Number(els.lampIntensity.value) || 1.0,
        ir_ratio: Number(els.lampIrRatio.value) || 0.35,
        color_rgb: [1.0, 0.97, 0.92],
      });
      selected = { kind: "lamp", index: track.lighting.lamps.length - 1 };
      syncInspectorFromTrack();
      render();
    }
  });

  canvas.addEventListener("mousemove", (e) => {
    const rect = canvas.getBoundingClientRect();
    const sx = e.clientX - rect.left;
    const sy = e.clientY - rect.top;

    if (isPanning) {
      panX = panStart.panX + (sx - panStart.sx);
      panY = panStart.panY - (sy - panStart.sy);
      render();
      return;
    }

    const rawW = screenToWorld(sx, sy);
    let w = maybeSnap(rawW);
    cursorWorld = w;
    hudCoords.textContent = `X: ${w.x.toFixed(1)} mm | Y: ${w.y.toFixed(1)} mm`;

    if (arcDraft && arcDraft.stage === "end") {
      let ang = (Math.atan2(w.y - arcDraft.cy, w.x - arcDraft.cx) * 180) / Math.PI;
      if (e.shiftKey) {
        // CW sweep
        while (ang > arcDraft.startDeg) ang -= 360;
      } else {
        while (ang < arcDraft.startDeg) ang += 360;
      }
      arcDraft.endDeg = round1(ang);
      hudMeasure.textContent = `Arc R=${arcDraft.r}mm | Sweep=${round1(arcDraft.endDeg - arcDraft.startDeg)}°`;
      render();
      return;
    } else if (arcDraft && arcDraft.stage === "radius") {
      const r = round1(Math.hypot(w.x - arcDraft.cx, w.y - arcDraft.cy));
      hudMeasure.textContent = `Arc Radius: ${r} mm`;
      render();
      return;
    }

    if (!dragState) return;

    if (dragState.tool === "move") {
      const dx = w.x - dragState.lastW.x;
      const dy = w.y - dragState.lastW.y;
      dragState.lastW = w;
      const { kind, index } = dragState.hit;
      if (kind === "start") {
        track.start_zone.cx_mm = round1(track.start_zone.cx_mm + dx);
        track.start_zone.cy_mm = round1(track.start_zone.cy_mm + dy);
      } else if (kind === "finish") {
        track.finish_zone.cx_mm = round1(track.finish_zone.cx_mm + dx);
        track.finish_zone.cy_mm = round1(track.finish_zone.cy_mm + dy);
      } else if (kind === "invert") {
        track.invert_zones[index].cx_mm = round1(track.invert_zones[index].cx_mm + dx);
        track.invert_zones[index].cy_mm = round1(track.invert_zones[index].cy_mm + dy);
      } else if (kind === "bump") {
        track.speed_bumps[index].cx_mm = round1(track.speed_bumps[index].cx_mm + dx);
        track.speed_bumps[index].cy_mm = round1(track.speed_bumps[index].cy_mm + dy);
      } else if (kind === "obstacle") {
        track.obstacles[index].cx_mm = round1(track.obstacles[index].cx_mm + dx);
        track.obstacles[index].cy_mm = round1(track.obstacles[index].cy_mm + dy);
      } else if (kind === "lamp") {
        track.lighting.lamps[index].x_mm = round1(track.lighting.lamps[index].x_mm + dx);
        track.lighting.lamps[index].y_mm = round1(track.lighting.lamps[index].y_mm + dy);
      }
      render();
      return;
    }

    if (dragState.tool === "line" || dragState.tool === "dashed" || dragState.tool === "start" || dragState.tool === "finish" || dragState.tool === "robot_pose") {
      if (e.shiftKey) w = snap15Deg(dragState.p0, w);
      dragState.p1 = w;
      const len = Math.hypot(w.x - dragState.p0.x, w.y - dragState.p0.y);
      const deg = (Math.atan2(w.y - dragState.p0.y, w.x - dragState.p0.x) * 180) / Math.PI;
      hudMeasure.textContent = `Len: ${len.toFixed(1)} mm | Angle: ${deg.toFixed(1)}°`;
      render();
      return;
    }

    if (dragState.tool === "invert") {
      dragState.p1 = w;
      const iw = Math.abs(w.x - dragState.p0.x);
      const ih = Math.abs(w.y - dragState.p0.y);
      hudMeasure.textContent = `Invert Box: ${iw.toFixed(0)} x ${ih.toFixed(0)} mm`;
      render();
      return;
    }

    if (dragState.tool === "pen") {
      const last = dragState.pts[dragState.pts.length - 1];
      if (Math.hypot(w.x - last[0], w.y - last[1]) >= 6.0) {
        dragState.pts.push([w.x, w.y]);
        render();
      }
    }
  });

  window.addEventListener("mouseup", () => {
    if (isPanning) {
      isPanning = false;
      return;
    }
    if (!dragState) return;
    const st = dragState;
    dragState = null;

    if (st.tool === "move") {
      syncInspectorFromTrack();
      render();
      return;
    }

    if (st.tool === "line" || st.tool === "dashed") {
      if (Math.hypot(st.p1.x - st.p0.x, st.p1.y - st.p0.y) >= 5.0) {
        pushUndo();
        track.strokes.push({
          kind: st.tool,
          points_mm: [[st.p0.x, st.p0.y], [st.p1.x, st.p1.y]],
          width_mm: Number(els.strokeWidth.value) || 18,
          dash_pattern_mm:
            st.tool === "dashed"
              ? [Number(els.dashLen.value) || 40, Number(els.gapLen.value) || 60]
              : null,
        });
        syncInspectorFromTrack();
      }
    } else if (st.tool === "pen") {
      if (st.pts.length >= 2) {
        pushUndo();
        const simp = simplifyRdp(st.pts, 1.5);
        track.strokes.push({
          kind: "polyline",
          points_mm: simp.map((p) => [round1(p[0]), round1(p[1])]),
          width_mm: Number(els.strokeWidth.value) || 18,
          dash_pattern_mm: null,
        });
        syncInspectorFromTrack();
      }
    } else if (st.tool === "invert") {
      const w = Math.abs(st.p1.x - st.p0.x);
      const h = Math.abs(st.p1.y - st.p0.y);
      const cx = (st.p0.x + st.p1.x) * 0.5;
      const cy = (st.p0.y + st.p1.y) * 0.5;
      pushUndo();
      track.invert_zones.push({
        kind: "rect",
        cx_mm: round1(cx),
        cy_mm: round1(cy),
        width_mm: w >= 20 ? round1(w) : 400.0,
        height_mm: h >= 20 ? round1(h) : 160.0,
        angle_deg: 0.0,
        points_mm: [],
      });
      selected = { kind: "invert", index: track.invert_zones.length - 1 };
      syncInspectorFromTrack();
    } else if (st.tool === "robot_pose") {
      const len = Math.hypot(st.p1.x - st.p0.x, st.p1.y - st.p0.y);
      const hdg = len >= 15 ? round1((Math.atan2(st.p1.y - st.p0.y, st.p1.x - st.p0.x) * 180) / Math.PI) : 0;
      track.spawn_override = { x_mm: round1(st.p0.x), y_mm: round1(st.p0.y), heading_deg: hdg };
      render();
      fetch("/api/tracks/active/spawn", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(track.spawn_override),
      })
        .then((r) => (r.ok ? r.json() : Promise.reject(new Error("spawn failed"))))
        .then(() => setStatus(`Placed Robot @ (${st.p0.x.toFixed(0)}, ${st.p0.y.toFixed(0)}) mm, ${hdg}°`))
        .catch((err) => setStatus(`Spawn error: ${err.message}`, true));
    } else if (st.tool === "start" || st.tool === "finish") {
      pushUndo();
      const len = Math.hypot(st.p1.x - st.p0.x, st.p1.y - st.p0.y);
      const hdg =
        len >= 12
          ? round1((Math.atan2(st.p1.y - st.p0.y, st.p1.x - st.p0.x) * 180) / Math.PI)
          : st.tool === "start"
          ? Number(els.startHeading.value) || 0
          : Number(els.finishHeading.value) || 0;
      if (st.tool === "start") {
        track.start_zone.cx_mm = st.p0.x;
        track.start_zone.cy_mm = st.p0.y;
        track.start_zone.heading_deg = hdg;
        track.start_zone.kind = els.startKind.value;
        selected = { kind: "start", index: 0 };
      } else {
        track.finish_zone.cx_mm = st.p0.x;
        track.finish_zone.cy_mm = st.p0.y;
        track.finish_zone.heading_deg = hdg;
        track.finish_zone.kind = els.finishKind.value;
        track.finish_zone.width_mm = Number(els.finishWidth.value) || 300;
        track.finish_zone.height_mm = Number(els.finishHeight.value) || 300;
        selected = { kind: "finish", index: 0 };
      }
      syncInspectorFromTrack();
    }
    render();
  });

  // --- Tool Selection & Shortcuts ---
  function selectTool(tool) {
    activeTool = tool;
    arcDraft = null;
    document.querySelectorAll(".tool-btn").forEach((b) => {
      b.classList.toggle("active", b.dataset.tool === tool);
    });
    hudMeasure.textContent = `Tool: ${tool}`;
    renderSelectionPanel();
    render();
  }

  document.querySelectorAll(".tool-btn").forEach((btn) => {
    btn.addEventListener("click", () => selectTool(btn.dataset.tool));
  });

  window.addEventListener("keydown", (e) => {
    if (e.target.tagName === "INPUT" || e.target.tagName === "SELECT") return;
    if (e.code === "Space") {
      spaceDown = true;
      canvas.style.cursor = "grab";
      return;
    }
    if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === "z") {
      e.preventDefault();
      doUndo();
      return;
    }
    if ((e.ctrlKey || e.metaKey) && e.key.toLowerCase() === "y") {
      e.preventDefault();
      doRedo();
      return;
    }
    if (e.key === "Delete" || e.key === "Backspace") {
      if (selected) {
        pushUndo();
        deleteItem(selected);
        syncInspectorFromTrack();
        render();
      }
      return;
    }
    const map = {
      v: "select",
      l: "line",
      a: "arc",
      p: "pen",
      d: "dashed",
      e: "erase",
      i: "invert",
      s: "start",
      f: "finish",
      b: "bump",
      o: "obstacle",
      m: "lamp",
      r: "robot_pose",
    };
    const t = map[e.key.toLowerCase()];
    if (t) selectTool(t);
    if (e.key === "Escape") {
      arcDraft = null;
      dragState = null;
      render();
    }
  });

  window.addEventListener("keyup", (e) => {
    if (e.code === "Space") {
      spaceDown = false;
      canvas.style.cursor = "crosshair";
    }
  });

  function doUndo() {
    if (!undoStack.length) return;
    redoStack.push(cloneTrack(track));
    track = undoStack.pop();
    selected = null;
    syncInspectorFromTrack();
    render();
  }

  function doRedo() {
    if (!redoStack.length) return;
    undoStack.push(cloneTrack(track));
    track = redoStack.pop();
    selected = null;
    syncInspectorFromTrack();
    render();
  }

  // --- Inspector Listeners ---
  els.fieldWidth.addEventListener("change", () => {
    pushUndo();
    track.width_mm = Math.max(300, Math.min(12000, Number(els.fieldWidth.value) || 3000));
    render();
  });
  els.fieldHeight.addEventListener("change", () => {
    pushUndo();
    track.height_mm = Math.max(300, Math.min(12000, Number(els.fieldHeight.value) || 2000));
    render();
  });
  els.startKind.addEventListener("change", () => {
    pushUndo();
    track.start_zone.kind = els.startKind.value;
    render();
  });
  els.startHeading.addEventListener("change", () => {
    pushUndo();
    track.start_zone.heading_deg = Number(els.startHeading.value) || 0;
    render();
  });
  els.finishKind.addEventListener("change", () => {
    pushUndo();
    track.finish_zone.kind = els.finishKind.value;
    render();
  });
  els.finishHeading.addEventListener("change", () => {
    pushUndo();
    track.finish_zone.heading_deg = Number(els.finishHeading.value) || 0;
    render();
  });
  els.finishWidth.addEventListener("change", () => {
    pushUndo();
    track.finish_zone.width_mm = Math.max(100, Number(els.finishWidth.value) || 300);
    render();
  });
  els.finishHeight.addEventListener("change", () => {
    pushUndo();
    track.finish_zone.height_mm = Math.max(100, Number(els.finishHeight.value) || 300);
    render();
  });

  els.optGlossiness.addEventListener("input", () => {
    track.optics.glossiness = parseFloat(els.optGlossiness.value);
    els.valGlossiness.textContent = track.optics.glossiness.toFixed(2);
  });
  els.optFriction.addEventListener("input", () => {
    track.optics.friction_mu = parseFloat(els.optFriction.value);
    els.valFriction.textContent = track.optics.friction_mu.toFixed(2);
  });
  els.optAmbientIr.addEventListener("input", () => {
    track.lighting.ambient_ir = parseFloat(els.optAmbientIr.value);
    els.valAmbientIr.textContent = track.lighting.ambient_ir.toFixed(2);
  });
  els.optShininess.addEventListener("change", () => {
    track.optics.shininess = Math.max(1, parseFloat(els.optShininess.value) || 64);
  });
  els.chkShowGrid.addEventListener("change", render);

  document.getElementById("btnFitView").addEventListener("click", fitView);
  document.getElementById("btnUndo").addEventListener("click", doUndo);
  document.getElementById("btnRedo").addEventListener("click", doRedo);
  document.getElementById("btnDeleteSelected").addEventListener("click", () => {
    if (selected) {
      pushUndo();
      deleteItem(selected);
      syncInspectorFromTrack();
      render();
    }
  });

  // --- API & File I/O ---
  async function refreshPresets() {
    const res = await fetch("/api/tracks");
    const data = await res.json();
    presetSelect.innerHTML = "";
    (data.tracks || []).forEach((name) => {
      const opt = document.createElement("option");
      opt.value = name;
      opt.textContent = name + (name === data.active ? " (active)" : "");
      presetSelect.appendChild(opt);
    });
    if (data.active && data.tracks.includes(data.active)) {
      presetSelect.value = data.active;
    }
  }

  async function loadTrack(url) {
    try {
      const res = await fetch(url);
      if (!res.ok) throw new Error(await res.text());
      track = await res.json();
      selected = null;
      undoStack.length = 0;
      redoStack.length = 0;
      syncInspectorFromTrack();
      fitView();
      setStatus(`Loaded ${track.name}`);
    } catch (err) {
      setStatus(`Load failed: ${err.message}`, true);
    }
  }

  async function saveTrack(activate) {
    const name = (trackNameInput.value || "").trim();
    if (!/^[A-Za-z0-9_-]{1,64}$/.test(name) || name === "active") {
      setStatus("Invalid name (use [A-Za-z0-9_-], not 'active')", true);
      return;
    }
    track.name = name;
    try {
      const res = await fetch(`/api/tracks/${encodeURIComponent(name)}?activate=${activate ? "true" : "false"}`, {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(track),
      });
      if (!res.ok) throw new Error(await res.text());
      const out = await res.json();
      await refreshPresets();
      setStatus(out.activated ? `Saved & Hot-Reloaded (${name})` : `Saved (${name})`);
    } catch (err) {
      setStatus(`Save error: ${err.message}`, true);
    }
  }

  document.getElementById("btnLoadPreset").addEventListener("click", () => {
    if (presetSelect.value) loadTrack(`/api/tracks/${encodeURIComponent(presetSelect.value)}`);
  });
  document.getElementById("btnNewTrack").addEventListener("click", () => {
    pushUndo();
    track = createBlankTrack("custom_track");
    selected = null;
    syncInspectorFromTrack();
    fitView();
    setStatus("New blank field");
  });
  document.getElementById("btnSaveActivate").addEventListener("click", () => saveTrack(true));
  document.getElementById("btnSaveOnly").addEventListener("click", () => saveTrack(false));

  document.getElementById("btnExportJson").addEventListener("click", () => {
    track.name = (trackNameInput.value || track.name || "track").trim();
    const blob = new Blob([JSON.stringify(track, null, 2)], { type: "application/json" });
    const a = document.createElement("a");
    a.href = URL.createObjectURL(blob);
    a.download = `${track.name}.json`;
    a.click();
    URL.revokeObjectURL(a.href);
    setStatus(`Exported ${track.name}.json`);
  });

  const fileInput = document.getElementById("fileImportInput");
  document.getElementById("btnImportJson").addEventListener("click", () => fileInput.click());
  fileInput.addEventListener("change", async () => {
    const f = fileInput.files[0];
    if (!f) return;
    try {
      const parsed = JSON.parse(await f.text());
      pushUndo();
      track = parsed;
      selected = null;
      syncInspectorFromTrack();
      fitView();
      setStatus(`Imported ${f.name}`);
    } catch (err) {
      setStatus(`Import error: ${err.message}`, true);
    }
    fileInput.value = "";
  });

  // --- Robot, CAD (.STEP/.STL) & Sensor Designer Modal ---
  const robotModal = document.getElementById("robotModal");
  const robotDesignerCanvas = document.getElementById("robotDesignerCanvas");
  const rdCtx = robotDesignerCanvas.getContext("2d");
  const cadFileInput = document.getElementById("cadFileInput");
  const cadFileLabel = document.getElementById("cadFileLabel");
  let robotCfg = null;
  let draggingSensorIdx = -1;

  function computeSensorPositions(cfg) {
    const n = Math.max(3, Math.min(16, Number(cfg.sensor_count) || 5));
    const layout = cfg.sensor_layout || "line";
    const xBase = Number(cfg.sensor_x_mm) || 130;
    const spanY = 120;
    if (layout === "custom" && Array.isArray(cfg.custom_sensors_mm) && cfg.custom_sensors_mm.length === n) {
      return cfg.custom_sensors_mm.map((p) => [Number(p[0]), Number(p[1])]);
    }
    const pts = [];
    for (let i = 0; i < n; i++) {
      const frac = n === 1 ? 0 : i / (n - 1) - 0.5; // -0.5..+0.5
      const y = spanY * frac; // left (-) to right (+) in canvas, or +Y left
      if (layout === "arc") {
        const r = Math.max(30, Number(cfg.sensor_arc_radius_mm) || 95);
        const halfSpan = Math.min(Math.PI * 0.42, (spanY * 0.5) / r);
        const theta = frac * 2 * halfSpan;
        pts.push([round1(xBase - r + r * Math.cos(theta)), round1(r * Math.sin(theta))]);
      } else if (layout === "v") {
        const ang = ((Number(cfg.sensor_v_angle_deg) || 30) * Math.PI) / 180;
        const dx = Math.abs(y) * Math.tan(ang);
        pts.push([round1(xBase - dx), round1(y)]);
      } else {
        pts.push([round1(xBase), round1(y)]);
      }
    }
    return pts;
  }

  function renderRobotDesigner() {
    if (!robotCfg) return;
    const w = robotDesignerCanvas.width;
    const h = robotDesignerCanvas.height;
    rdCtx.clearRect(0, 0, w, h);
    const scale = 1.15; // px per mm
    const cx = w * 0.42;
    const cy = h * 0.5;

    // 10mm grid
    rdCtx.strokeStyle = "#161b22";
    rdCtx.lineWidth = 1;
    for (let gx = -200; gx <= 250; gx += 10) {
      const px = cx + gx * scale;
      rdCtx.beginPath();
      rdCtx.moveTo(px, 0);
      rdCtx.lineTo(px, h);
      rdCtx.stroke();
    }
    for (let gy = -200; gy <= 200; gy += 10) {
      const py = cy - gy * scale;
      rdCtx.beginPath();
      rdCtx.moveTo(0, py);
      rdCtx.lineTo(w, py);
      rdCtx.stroke();
    }

    rdCtx.save();
    rdCtx.translate(cx, cy);
    rdCtx.scale(scale, -scale); // +X forward (right), +Y left (up)

    // Chassis outline
    const shape = robotCfg.body_shape || "box";
    const cW = Number(robotCfg.chassis_width_mm) || 165;
    const cF = Number(robotCfg.chassis_front_mm) || 145;
    const cR = Number(robotCfg.chassis_rear_mm) || 60;
    rdCtx.fillStyle = "rgba(88, 166, 255, 0.16)";
    rdCtx.strokeStyle = "#58a6ff";
    rdCtx.lineWidth = 2 / scale;
    if (shape === "circle") {
      rdCtx.beginPath();
      rdCtx.arc(20, 0, cW * 0.5, 0, Math.PI * 2);
      rdCtx.fill();
      rdCtx.stroke();
    } else if (shape === "delta") {
      rdCtx.beginPath();
      rdCtx.moveTo(cF, 0);
      rdCtx.lineTo(-cR, cW * 0.5);
      rdCtx.lineTo(-cR, -cW * 0.5);
      rdCtx.closePath();
      rdCtx.fill();
      rdCtx.stroke();
    } else {
      rdCtx.fillRect(-cR, -cW * 0.5, cF + cR, cW);
      rdCtx.strokeRect(-cR, -cW * 0.5, cF + cR, cW);
    }

    // Wheels
    const tw = Number(robotCfg.wheel_track_mm) || 135;
    const wd = Number(robotCfg.wheel_diameter_mm) || 40;
    rdCtx.fillStyle = "#30363d";
    rdCtx.fillRect(-wd * 0.5, tw * 0.5 - 8, wd, 16);
    rdCtx.fillRect(-wd * 0.5, -tw * 0.5 - 8, wd, 16);

    // Sensors
    const pts = computeSensorPositions(robotCfg);
    pts.forEach((p, idx) => {
      rdCtx.fillStyle = idx === draggingSensorIdx ? "#f0883e" : "#3fb950";
      rdCtx.strokeStyle = "#0d1117";
      rdCtx.lineWidth = 1.5 / scale;
      rdCtx.beginPath();
      rdCtx.arc(p[0], p[1], 6, 0, Math.PI * 2);
      rdCtx.fill();
      rdCtx.stroke();
    });
    rdCtx.restore();
  }

  function syncRobotInputsFromCfg() {
    if (!robotCfg) return;
    document.getElementById("robBodyShape").value = robotCfg.body_shape || "box";
    document.getElementById("robMass").value = robotCfg.mass_g ?? 550;
    document.getElementById("robWheelDia").value = robotCfg.wheel_diameter_mm ?? 40;
    document.getElementById("robTrackW").value = robotCfg.wheel_track_mm ?? 135;
    document.getElementById("robFriction").value = robotCfg.wheel_friction_mu ?? 0.85;
    document.getElementById("robMeshScale").value = robotCfg.mesh_scale ?? 1.0;
    document.getElementById("robMeshOffZ").value = (robotCfg.mesh_offset_mm && robotCfg.mesh_offset_mm[2]) || 0;
    document.getElementById("robMeshRotZ").value = (robotCfg.mesh_rot_deg && robotCfg.mesh_rot_deg[2]) || 0;
    document.getElementById("robSensorCount").value = robotCfg.sensor_count ?? 5;
    document.getElementById("robSensorLayout").value = robotCfg.sensor_layout || "line";
    document.getElementById("robArcR").value = robotCfg.sensor_arc_radius_mm ?? 95;
    document.getElementById("robVAngle").value = robotCfg.sensor_v_angle_deg ?? 30;
    document.getElementById("robSensorH").value = robotCfg.sensor_height_mm ?? 9;
    cadFileLabel.textContent = robotCfg.custom_stl_path ? robotCfg.custom_stl_path.split("/").pop() : "No CAD loaded";
    renderRobotDesigner();
  }

  function updateRobotCfgFromInputs() {
    if (!robotCfg) return;
    robotCfg.body_shape = document.getElementById("robBodyShape").value;
    robotCfg.mass_g = Number(document.getElementById("robMass").value) || 550;
    robotCfg.wheel_diameter_mm = Number(document.getElementById("robWheelDia").value) || 40;
    robotCfg.wheel_track_mm = Number(document.getElementById("robTrackW").value) || 135;
    robotCfg.wheel_friction_mu = Number(document.getElementById("robFriction").value) || 0.85;
    robotCfg.mesh_scale = Number(document.getElementById("robMeshScale").value) || 1.0;
    robotCfg.mesh_offset_mm = [0, 0, Number(document.getElementById("robMeshOffZ").value) || 0];
    robotCfg.mesh_rot_deg = [0, 0, Number(document.getElementById("robMeshRotZ").value) || 0];
    robotCfg.sensor_count = Math.max(3, Math.min(16, Math.round(Number(document.getElementById("robSensorCount").value) || 5)));
    robotCfg.sensor_layout = document.getElementById("robSensorLayout").value;
    robotCfg.sensor_arc_radius_mm = Number(document.getElementById("robArcR").value) || 95;
    robotCfg.sensor_v_angle_deg = Number(document.getElementById("robVAngle").value) || 30;
    robotCfg.sensor_height_mm = Number(document.getElementById("robSensorH").value) || 9;
    if (robotCfg.sensor_layout !== "custom") {
      robotCfg.custom_sensors_mm = computeSensorPositions(robotCfg);
    }
    renderRobotDesigner();
  }

  ["robBodyShape", "robMass", "robWheelDia", "robTrackW", "robFriction", "robMeshScale", "robMeshOffZ", "robMeshRotZ",
   "robSensorCount", "robSensorLayout", "robArcR", "robVAngle", "robSensorH"].forEach((id) => {
    document.getElementById(id).addEventListener("change", updateRobotCfgFromInputs);
  });

  robotDesignerCanvas.addEventListener("mousedown", (e) => {
    if (!robotCfg) return;
    const rect = robotDesignerCanvas.getBoundingClientRect();
    const scale = 1.15;
    const wx = ((e.clientX - rect.left) * (robotDesignerCanvas.width / rect.width) - robotDesignerCanvas.width * 0.42) / scale;
    const wy = (robotDesignerCanvas.height * 0.5 - (e.clientY - rect.top) * (robotDesignerCanvas.height / rect.height)) / scale;
    const pts = computeSensorPositions(robotCfg);
    let best = -1;
    let bestD = 14;
    pts.forEach((p, idx) => {
      const d = Math.hypot(wx - p[0], wy - p[1]);
      if (d < bestD) { bestD = d; best = idx; }
    });
    if (best >= 0) {
      draggingSensorIdx = best;
      robotCfg.custom_sensors_mm = pts;
      robotCfg.sensor_layout = "custom";
      document.getElementById("robSensorLayout").value = "custom";
      renderRobotDesigner();
    }
  });

  window.addEventListener("mousemove", (e) => {
    if (draggingSensorIdx < 0 || !robotCfg) return;
    const rect = robotDesignerCanvas.getBoundingClientRect();
    const scale = 1.15;
    let wx = ((e.clientX - rect.left) * (robotDesignerCanvas.width / rect.width) - robotDesignerCanvas.width * 0.42) / scale;
    let wy = (robotDesignerCanvas.height * 0.5 - (e.clientY - rect.top) * (robotDesignerCanvas.height / rect.height)) / scale;
    wx = Math.round(wx / 5) * 5;
    wy = Math.round(wy / 5) * 5;
    robotCfg.custom_sensors_mm[draggingSensorIdx] = [wx, wy];
    if (document.getElementById("robMirrorLR").checked) {
      const mirrorIdx = robotCfg.custom_sensors_mm.length - 1 - draggingSensorIdx;
      if (mirrorIdx !== draggingSensorIdx) {
        robotCfg.custom_sensors_mm[mirrorIdx] = [wx, -wy];
      }
    }
    renderRobotDesigner();
  });
  window.addEventListener("mouseup", () => { draggingSensorIdx = -1; });

  document.getElementById("btnRobotDesigner").addEventListener("click", async () => {
    try {
      const res = await fetch("/api/robot");
      robotCfg = await res.json();
      syncRobotInputsFromCfg();
      robotModal.classList.remove("hidden");
    } catch (err) {
      setStatus(`Robot load error: ${err.message}`, true);
    }
  });
  document.getElementById("btnCloseRobotModal").addEventListener("click", () => robotModal.classList.add("hidden"));

  document.getElementById("btnUploadCad").addEventListener("click", () => cadFileInput.click());
  cadFileInput.addEventListener("change", async () => {
    const f = cadFileInput.files[0];
    if (!f || !robotCfg) return;
    const unit = document.getElementById("cadUnit").value || "mm";
    try {
      cadFileLabel.textContent = "Converting CAD...";
      const res = await fetch(`/api/cad/upload?filename=${encodeURIComponent(f.name)}&unit=${encodeURIComponent(unit)}`, {
        method: "POST",
        body: await f.arrayBuffer(),
      });
      if (!res.ok) throw new Error(await res.text());
      const out = await res.json();
      robotCfg.custom_stl_path = out.stl_path;
      robotCfg.body_shape = "cad_mesh";
      document.getElementById("robBodyShape").value = "cad_mesh";
      cadFileLabel.textContent = `${out.source_name} (${out.size_mm.map((v) => v.toFixed(0)).join("×")} mm)`;
      setStatus(`CAD imported: ${out.source_name}`);
    } catch (err) {
      cadFileLabel.textContent = "CAD error";
      setStatus(`CAD upload failed: ${err.message}`, true);
    }
    cadFileInput.value = "";
  });

  document.getElementById("btnSaveRobot").addEventListener("click", async () => {
    if (!robotCfg) return;
    updateRobotCfgFromInputs();
    try {
      const res = await fetch("/api/robot", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify(robotCfg),
      });
      if (!res.ok) throw new Error(await res.text());
      setStatus(`Saved robot (${robotCfg.sensor_count} sensors) -> MuJoCo 3D`);
      robotModal.classList.add("hidden");
    } catch (err) {
      setStatus(`Save robot failed: ${err.message}`, true);
    }
  });

  // --- Sensor Sensitivity Lab Modal ---
  const sensorLabModal = document.getElementById("sensorLabModal");
  const sweepChartCanvas = document.getElementById("sweepChartCanvas");
  const scCtx = sweepChartCanvas.getContext("2d");

  document.getElementById("btnSensorLab").addEventListener("click", () => {
    document.getElementById("sweepLineWidth").value = track.line_width_mm || 18;
    sensorLabModal.classList.remove("hidden");
  });
  document.getElementById("btnCloseSensorLab").addEventListener("click", () => sensorLabModal.classList.add("hidden"));

  function drawSweepChart(data) {
    const w = sweepChartCanvas.width;
    const h = sweepChartCanvas.height;
    scCtx.clearRect(0, 0, w, h);
    const offsets = data.offsets_mm || [];
    const series = data.ir_1023_by_eye || [];
    if (!offsets.length || !series.length) return;
    const minX = offsets[0];
    const maxX = offsets[offsets.length - 1];
    const padL = 46, padR = 16, padT = 16, padB = 26;
    const plotW = w - padL - padR;
    const plotH = h - padT - padB;

    scCtx.strokeStyle = "#21262d";
    scCtx.lineWidth = 1;
    [0, 256, 512, 768, 1023].forEach((yv) => {
      const py = padT + plotH * (1 - yv / 1023);
      scCtx.beginPath();
      scCtx.moveTo(padL, py);
      scCtx.lineTo(padL + plotW, py);
      scCtx.stroke();
      scCtx.fillStyle = "#8b949e";
      scCtx.font = "10px monospace";
      scCtx.fillText(String(yv), 6, py + 3);
    });

    const palette = ["#58a6ff", "#3fb950", "#f0883e", "#d29922", "#bc8cff", "#ff7b72", "#79c0ff", "#56d364"];
    series.forEach((vals, idx) => {
      scCtx.strokeStyle = palette[idx % palette.length];
      scCtx.lineWidth = 2;
      scCtx.beginPath();
      vals.forEach((v, i) => {
        const px = padL + ((offsets[i] - minX) / Math.max(1e-6, maxX - minX)) * plotW;
        const py = padT + plotH * (1 - Math.max(0, Math.min(1023, v)) / 1023);
        if (i === 0) scCtx.moveTo(px, py);
        else scCtx.lineTo(px, py);
      });
      scCtx.stroke();
    });
  }

  document.getElementById("btnRunSweep").addEventListener("click", async () => {
    const lw = Number(document.getElementById("sweepLineWidth").value) || 18;
    const stEl = document.getElementById("sweepStatus");
    stEl.textContent = "Đang quét 3D MuJoCo...";
    try {
      const res = await fetch("/api/sensor-lab/sweep", {
        method: "POST",
        headers: { "Content-Type": "application/json" },
        body: JSON.stringify({ line_width_mm: lw }),
      });
      if (!res.ok) throw new Error(await res.text());
      const out = await res.json();
      drawSweepChart(out);
      const tbody = document.querySelector("#sweepResultsTable tbody");
      tbody.innerHTML = "";
      (out.reports || []).forEach((r) => {
        const tr = document.createElement("tr");
        tr.innerHTML = `
          <td>${r.name}</td>
          <td>${r.min_1023}</td>
          <td>${r.max_1023}</td>
          <td>${r.contrast.toFixed(2)}</td>
          <td>${r.snr_db.toFixed(1)}</td>
          <td>${r.edge_sensitivity_per_mm.toFixed(3)}</td>
          <td>${r.recommended_threshold.toFixed(2)}</td>
          <td>${r.status}</td>
        `;
        tbody.appendChild(tr);
      });
      stEl.textContent = `Xong (${out.reports.length} mắt cảm biến, line ${out.line_width_mm} mm)`;
    } catch (err) {
      stEl.textContent = `Lỗi: ${err.message}`;
    }
  });

  window.addEventListener("resize", resizeCanvas);
  (async () => {
    resizeCanvas();
    await refreshPresets();
    await loadTrack("/api/tracks/active");
  })();
})();
