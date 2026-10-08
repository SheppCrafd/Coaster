/* range_scene.js -- the ONE program that draws the screen for the replay of the robot program's runs
 * (view_web.py makes viewer_template.html, which uses this). It depends on nothing else:
 * everything it draws comes from what it is given.
 *
 *   sc  (per-episode scene)  : { bounds:[x0,x1,y0,y1], walls:{xmin,xmax,ymin,ymax|null},
 *                                goal:[x,y,r], cones:[[x,y,r]...],
 *                                robot_half_l, robot_half_w, max_range_m, beam_max_m,
 *                                dr:{ beam_half_deg } }
 *   fr  (per-step frame)     : { x,y,yaw, px,py,pyaw, scan:[sx,sy],
 *                                beam_ang, beam_rng, beam_valid, hold,
 *                                cone_map:[[x,y,r,hits]...]  (perception.ConeMap's current belief) }
 *   opts                     : { accent:"#rrggbb", mini:bool, reduce:bool,
 *                                trail:[[x,y]...], beams:[[sx,sy,ang,rng,valid]...],
 *                                cloud:[[x,y,label]...]  (TRUE world frame, already filtered
 *                                to "so far this episode" by the caller; label "wall"|"cone"|"unknown") }
 */
(function (root) {
  "use strict";

  function hexA(hex, a) {
    hex = String(hex).replace("#", "");
    if (hex.length === 3) hex = hex.split("").map(c => c + c).join("");
    const n = parseInt(hex, 16);
    a = Math.max(0, Math.min(1, a));
    return `rgba(${(n >> 16) & 255},${(n >> 8) & 255},${n & 255},${a})`;
  }

  // Fits the canvas to the screen's pixel density. It only reallocates memory when the size really changes.
  function fit(cv, ctx) {
    const dpr = Math.min(2, window.devicePixelRatio || 1);
    const r = cv.getBoundingClientRect();
    const w = Math.max(1, Math.round(r.width * dpr));
    const h = Math.max(1, Math.round(r.height * dpr));
    if (cv.width !== w || cv.height !== h) { cv.width = w; cv.height = h; }
    ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
    return [r.width, r.height];
  }

  // The taped rectangle, grown out by each side's wall setback, so that the walls (and
  // the beam hits that land on them) show on the screen.
  function viewBounds(sc) {
    const b = sc.bounds, w = sc.walls || {};
    const g = k => (w[k] == null ? 0 : w[k]);
    return [b[0] - g("xmin"), b[1] + g("xmax"), b[2] - g("ymin"), b[3] + g("ymax")];
  }

  function transform(vb, W, H, pad) {
    const [x0, x1, y0, y1] = vb;
    const s = Math.min((W - 2 * pad) / (x1 - x0), (H - 2 * pad) / (y1 - y0));
    const ox = (W - s * (x1 - x0)) / 2, oy = (H - s * (y1 - y0)) / 2;
    return { s, X: x => ox + (x - x0) * s, Y: y => H - (oy + (y - y0) * s) };
  }

  const GOAL = "#46d17f", CONE = "#ff5470", WALL = "#6fa8c9", GHOST = "rgba(143,163,173,";
  // How solid a cone looks as confidence grows: 90% see-through at the first detection, and easing up to
  // solid. It gains quickly at first (a couple of repeat detections already look "real"), then more slowly.
  // This matches how the glow of an old phosphor oscilloscope screen brightens.
  const HITS_TO_FULL = 5;
  function confAlpha(hits) {
    const t = Math.max(0, Math.min(1, (hits || 1) / HITS_TO_FULL));
    return 0.1 + 0.9 * Math.sqrt(t);
  }

  function draw(ctx, tx, sc, fr, opts) {
    opts = opts || {};
    const acc = opts.accent || "#34e0d0";
    const mini = !!opts.mini;
    const reduce = !!opts.reduce;
    const [x0, x1, y0, y1] = sc.bounds;
    const wl = sc.walls || {};
    const vb = viewBounds(sc);
    // A real hit cannot be beyond a wall. Anything further out is drift in the robot's own position counting, so do not draw it.
    const M = 0.15;
    const near = (px, py) => px > vb[0] - M && px < vb[1] + M && py > vb[2] - M && py < vb[3] + M;
    const reach = Math.min((sc.max_range_m || sc.beam_max_m || 12), 6);
    const half = (sc.dr && sc.dr.beam_half_deg > 1) ? sc.dr.beam_half_deg * Math.PI / 180 : 0;

    // ---- the grid lines over the taped rectangle ----
    ctx.strokeStyle = "rgba(120,150,170,.10)"; ctx.lineWidth = 1;
    for (let gx = Math.ceil(x0 * 2) / 2; gx <= x1 + 1e-6; gx += 0.5) {
      ctx.beginPath(); ctx.moveTo(tx.X(gx), tx.Y(y0)); ctx.lineTo(tx.X(gx), tx.Y(y1)); ctx.stroke();
    }
    for (let gy = Math.ceil(y0 * 2) / 2; gy <= y1 + 1e-6; gy += 0.5) {
      ctx.beginPath(); ctx.moveTo(tx.X(x0), tx.Y(gy)); ctx.lineTo(tx.X(x1), tx.Y(gy)); ctx.stroke();
    }
    // the taped edge (thin) and the real walls (bright); a side with no value is an opening
    ctx.strokeStyle = "rgba(150,175,195,.16)"; ctx.lineWidth = 1;
    ctx.strokeRect(tx.X(x0), tx.Y(y1), (x1 - x0) * tx.s, (y1 - y0) * tx.s);
    ctx.strokeStyle = "rgba(150,185,205,.40)"; ctx.lineWidth = mini ? 1 : 2;
    const WX0 = tx.X(x0 - (wl.xmin || 0)), WX1 = tx.X(x1 + (wl.xmax || 0));
    const WY0 = tx.Y(y0 - (wl.ymin || 0)), WY1 = tx.Y(y1 + (wl.ymax || 0));
    if (wl.xmin != null) { ctx.beginPath(); ctx.moveTo(WX0, WY0); ctx.lineTo(WX0, WY1); ctx.stroke(); }
    if (wl.xmax != null) { ctx.beginPath(); ctx.moveTo(WX1, WY0); ctx.lineTo(WX1, WY1); ctx.stroke(); }
    if (wl.ymin != null) { ctx.beginPath(); ctx.moveTo(WX0, WY0); ctx.lineTo(WX1, WY0); ctx.stroke(); }
    if (wl.ymax != null) { ctx.beginPath(); ctx.moveTo(WX0, WY1); ctx.lineTo(WX1, WY1); ctx.stroke(); }
    ctx.lineWidth = 1;

    // ---- the target circle ----
    const [gx, gy, gr] = sc.goal, held = fr && fr.hold > 0;
    ctx.beginPath(); ctx.arc(tx.X(gx), tx.Y(gy), gr * tx.s, 0, 7);
    ctx.fillStyle = held ? "rgba(70,209,127,.18)" : "rgba(70,209,127,.06)"; ctx.fill();
    ctx.strokeStyle = held ? GOAL : "rgba(70,209,127,.42)";
    ctx.setLineDash([4, 4]); ctx.lineWidth = held ? 2 : 1; ctx.stroke(); ctx.setLineDash([]);
    if (!mini) {
      const cx = tx.X(gx), cy = tx.Y(gy);
      ctx.strokeStyle = "rgba(70,209,127,.6)"; ctx.lineWidth = 1;
      ctx.beginPath(); ctx.moveTo(cx - 6, cy); ctx.lineTo(cx + 6, cy);
      ctx.moveTo(cx, cy - 6); ctx.lineTo(cx, cy + 6); ctx.stroke();
      ctx.fillStyle = "rgba(70,209,127,.75)";
      ctx.font = "600 10px 'Saira Semi Condensed','IBM Plex Mono',monospace";
      ctx.textAlign = "center"; ctx.fillText("GOAL", cx, cy - gr * tx.s - 9); ctx.textAlign = "left";
    }

    // ---- The cone map: what perception.ConeMap believes now. Each cone fades in as its own number of
    //      detections grows (from 90% see-through to solid). This is the view of "confidence builds with
    //      repeated detection", and it is separate from the true cones in sc.cones below ----
    const RR = 0.16;
    for (const c of (fr && fr.cone_map) || []) {
      const [ccx, ccy, ccr, hits, locked] = c;
      // A locked cone came from the known course map. It is true from the very first frame, with no confidence
      // left to build, so it is drawn solid. Only a genuine live candidate (never confirmed against the known map)
      // shows the fade-in from faint.
      const a = locked ? 1.0 : confAlpha(hits);
      ctx.beginPath(); ctx.arc(tx.X(ccx), tx.Y(ccy), (ccr + RR) * tx.s, 0, 7);
      ctx.strokeStyle = hexA(CONE, a * 0.25); ctx.lineWidth = 1; ctx.stroke();
      ctx.beginPath(); ctx.arc(tx.X(ccx), tx.Y(ccy), Math.max(mini ? 1 : 2.5, ccr * tx.s), 0, 7);
      ctx.fillStyle = hexA(CONE, a); ctx.fill();
      if (!mini && hits) {
        ctx.fillStyle = hexA(CONE, Math.min(1, a + 0.25));
        ctx.font = "500 9px 'JetBrains Mono',monospace";
        ctx.fillText(String(hits), tx.X(ccx) + 6, tx.Y(ccy) - 6);
      }
    }
    // The true cones (the known standard map) as a faint reference ring only, so that
    // what the ConeMap believes now (above) is what your eye follows
    if (!mini) {
      for (const [ccx, ccy, ccr] of sc.cones) {
        ctx.beginPath(); ctx.arc(tx.X(ccx), tx.Y(ccy), Math.max(2, ccr * tx.s), 0, 7);
        ctx.strokeStyle = "rgba(255,84,112,.20)"; ctx.lineWidth = 1; ctx.stroke();
      }
    }

    // ---- the trail the robot leaves ----
    const trail = opts.trail || [];
    if (trail.length > 1) {
      ctx.lineJoin = "round";
      for (let k = 1; k < trail.length; k++) {
        const a = trail[k - 1], b = trail[k];
        if (!near(a[0], a[1]) || !near(b[0], b[1])) continue;
        ctx.strokeStyle = GHOST + (0.03 + 0.22 * k / trail.length) + ")";
        ctx.lineWidth = mini ? 1 : 1.4;
        ctx.beginPath(); ctx.moveTo(tx.X(a[0]), tx.Y(a[1])); ctx.lineTo(tx.X(b[0]), tx.Y(b[1])); ctx.stroke();
      }
    }

    // ---- The map of obstacles for this run (in the TRUE room frame): every point the beam has measured during the run,
    //      coloured by what perception.classify_scan called it at the time. Wall is steel blue, cone is red, and unclear
    //      is dim (the classifier would not call it either way). These are settled contacts, kept quiet so that the live
    //      sweep, not the map, is what your eye follows. ----
    if (opts.cloud) {
      const rad = mini ? 1 : 1.9;
      for (const [px, py, label] of opts.cloud) {
        if (!near(px, py)) continue;
        ctx.fillStyle = label === "wall" ? hexA(WALL, mini ? 0.45 : 0.55)
                       : label === "cone" ? hexA(CONE, mini ? 0.35 : 0.45)
                       : hexA(acc, mini ? 0.22 : 0.28);
        ctx.beginPath(); ctx.arc(tx.X(px), tx.Y(py), rad, 0, 7); ctx.fill();
      }
    }

    // ---- The sweep that lingers: a bright leading beam with a quickly fading tail. Each ray starts from its OWN
    //      recorded scan start point, so a robot that has moved does not smear it ----
    const beams = opts.beams || [];
    const SHOW = Math.min(beams.length, mini ? 4 : 7);
    for (let i = 0; i < SHOW; i++) {
      const k = beams.length - SHOW + i, last = k === beams.length - 1;
      const [sx, sy, ang, rng, v] = beams[k];
      const age = SHOW < 2 ? 1 : i / (SHOW - 1);
      const rr = v ? Math.min(rng, reach) : 0.45;
      const al = last ? 0.95 : (reduce ? 0.04 : 0.03 + 0.13 * Math.pow(age, 3));
      // ultrasonic: show the width of the cone as two faint edge rays, not a filled slice
      if (half && last && v && !mini) {
        ctx.strokeStyle = hexA(acc, 0.10); ctx.lineWidth = 1;
        for (const e of [-half, half]) {
          ctx.beginPath(); ctx.moveTo(tx.X(sx), tx.Y(sy));
          ctx.lineTo(tx.X(sx + rr * Math.cos(ang + e)), tx.Y(sy + rr * Math.sin(ang + e))); ctx.stroke();
        }
      }
      ctx.strokeStyle = hexA(acc, al); ctx.lineWidth = last ? (mini ? 1.4 : 1.8) : 1;
      ctx.beginPath(); ctx.moveTo(tx.X(sx), tx.Y(sy));
      ctx.lineTo(tx.X(sx + rr * Math.cos(ang)), tx.Y(sy + rr * Math.sin(ang))); ctx.stroke();
    }
    if (beams.length) {
      const [sx, sy, ang, rng, v] = beams[beams.length - 1];
      if (v) {
        const X = tx.X(sx + rng * Math.cos(ang)), Y = tx.Y(sy + rng * Math.sin(ang));
        if (!mini) {
          const grd = ctx.createRadialGradient(X, Y, 0, X, Y, 9);
          grd.addColorStop(0, hexA(acc, 0.5)); grd.addColorStop(1, hexA(acc, 0));
          ctx.fillStyle = grd; ctx.beginPath(); ctx.arc(X, Y, 9, 0, 7); ctx.fill();
        }
        ctx.fillStyle = acc; ctx.beginPath(); ctx.arc(X, Y, mini ? 2 : 3, 0, 7); ctx.fill();
      }
    }

    // ---- a ring for how far the sensor reaches (capped, so that a 12 m LiDAR does not fill the whole screen) ----
    const so = (fr && fr.scan) || (fr ? [fr.x, fr.y] : [0, 0]);
    ctx.strokeStyle = hexA(acc, 0.08); ctx.setLineDash([2, 6]);
    ctx.beginPath(); ctx.arc(tx.X(so[0]), tx.Y(so[1]), reach * tx.s, 0, 7); ctx.stroke(); ctx.setLineDash([]);

    const hl = (sc.robot_half_l || 0.10) * tx.s, hw = (sc.robot_half_w || 0.118) * tx.s;

    // ---- the "ghost": where the robot program BELIEVES it is (px, py, pyaw, which is the position it found, with drift corrected)
    //      next to its true position ----
    if (fr && fr.px != null && Math.hypot(fr.x - fr.px, fr.y - fr.py) > 0.04) {
      const RX = tx.X(fr.x), RY = tx.Y(fr.y), OX = tx.X(fr.px), OY = tx.Y(fr.py);
      ctx.strokeStyle = GHOST + ".3)"; ctx.lineWidth = 1; ctx.setLineDash([2, 3]);
      ctx.beginPath(); ctx.moveTo(RX, RY); ctx.lineTo(OX, OY); ctx.stroke(); ctx.setLineDash([]);
      ctx.save(); ctx.translate(OX, OY); ctx.rotate(-(fr.pyaw || 0));
      ctx.strokeStyle = GHOST + ".34)"; ctx.lineWidth = 1;
      ctx.strokeRect(-hl, -hw, 2 * hl, 2 * hw);
      ctx.beginPath(); ctx.moveTo(hl * 1.4, 0); ctx.lineTo(hl * 0.1, hw * 0.6); ctx.lineTo(hl * 0.1, -hw * 0.6);
      ctx.closePath(); ctx.fillStyle = GHOST + ".28)"; ctx.fill(); ctx.restore();
    }

    // ---- the robot: its true position, as the rectangle of its body turned to face the right way ----
    if (fr) {
      ctx.save(); ctx.translate(tx.X(fr.x), tx.Y(fr.y)); ctx.rotate(-fr.yaw);
      ctx.fillStyle = "#0b0f16"; ctx.fillRect(-hl, -hw, 2 * hl, 2 * hw);
      ctx.strokeStyle = acc; ctx.lineWidth = mini ? 1 : 1.6; ctx.strokeRect(-hl, -hw, 2 * hl, 2 * hw);
      ctx.beginPath(); ctx.moveTo(hl * 1.2, 0); ctx.lineTo(hl * 0.1, hw * 0.6); ctx.lineTo(hl * 0.1, -hw * 0.6);
      ctx.closePath(); ctx.fillStyle = acc; ctx.fill(); ctx.restore();
    }
  }

  root.RangeScene = { fit, transform, viewBounds, draw, hexA, confAlpha };
})(typeof window !== "undefined" ? window : this);
