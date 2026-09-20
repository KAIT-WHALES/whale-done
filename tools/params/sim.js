// 走行シミュレーションの画面（make params の右側）。
//
// tools/sim/ が実機のコードをPCで走らせた結果（軌跡とログ）をコース画像の上で動かし、
// 選んだ値が「どの区間の、どこの話か」を地図とグラフに描く。値と区間の対応は
// tools/params/links.py がソースから調べたもの（model の uses / steps）。
"use strict";

window.Sim = (() => {
  const P = window.Params;  // index.html が用意する（model・値の読み出し・入力欄へ移る）
  const $ = (id) => document.getElementById(id);
  const PALETTE = ["#e6194b", "#4363d8", "#f58231", "#911eb4", "#0aa6c9", "#f032e6", "#9a6324",
    "#1f8a3b", "#c7a200", "#800000", "#3d5a80", "#e76f51"];
  // ETラリーのゲートの色（グラフの色相帯 colorBands() と同じ色にそろえる）
  const GATE_COLORS = { "赤": "#e53935", "青": "#1e6fd9", "黄": "#f2c200" };
  // course_2026.hppの実寸(mm)を、シミュレータ画像の座標(1mm=2単位)へ変換する。
  const COURSE = { widthMm: 2730 * 2, heightMm: 1820 * 2, scale: 2 };
  const WORLD_WIDTH = COURSE.widthMm * COURSE.scale;
  const WORLD_HEIGHT = COURSE.heightMm * COURSE.scale;
  const F = { t: 0, x: 1, y: 2, deg: 3, arm: 4, refl: 5, h: 6, s: 7, v: 8, sonar: 9 };

  const S = {
    open: false, options: null, run: null, runEdits: "", busy: false,
    t: 0, playing: false, speed: 2, follow: false,
    view: { cx: 2730, cy: 1820, scale: 0.1 },
    selStep: -1, selParam: null, hoverStep: -1,
  };
  const course = new Image();
  course.src = "/course.png";
  course.onload = () => draw();

  // ── 便利 ──
  const rad = (d) => (d * Math.PI) / 180;
  const fmtT = (t) => `${t.toFixed(2)}秒`;
  function el(tag, attrs = {}, ...children) {
    const n = document.createElement(tag);
    for (const [k, v] of Object.entries(attrs)) {
      if (k === "class") n.className = v;
      else if (k.startsWith("on")) n.addEventListener(k.slice(2), v);
      else n.setAttribute(k, v);
    }
    for (const c of children) if (c != null) n.append(c);
    return n;
  }
  function paramValue(path, name) {
    const found = P.findItem(path, name);
    return found ? parseFloat(P.valueOf(found.file, found.item)) : NaN;
  }
  const planOfFile = (file) => file.replace(/^src\/Plans\//, "").replace(/\.cpp$/, "");

  // ── 結果の下ごしらえ ──
  function prepare(result) {
    const fr = result.frames;
    const shape = result.meta.shape;
    const cum = new Float64Array(fr.length);
    for (let i = 1; i < fr.length; i++) {
      cum[i] = cum[i - 1] + Math.hypot(fr[i][F.x] - fr[i - 1][F.x], fr[i][F.y] - fr[i - 1][F.y]);
    }
    const idxAt = (t) => {  // t 以下で最後のフレーム
      let lo = 0, hi = fr.length - 1;
      while (lo < hi) {
        const mid = (lo + hi + 1) >> 1;
        if (fr[mid][F.t] <= t) lo = mid; else hi = mid - 1;
      }
      return lo;
    };
    const endT = fr[fr.length - 1][F.t];
    const plans = new Set(result.meta.plans);
    let colorIndex = 0;
    const steps = result.steps.map((s) => {
      const end = s.end ?? endT;
      const st = { ...s, end, i0: idxAt(s.start), i1: idxAt(end), events: [], turnTarget: null };
      st.color = s.skipped ? "#999" : PALETTE[colorIndex++ % PALETTE.length];
      // 台本のどの区間か（ソースの区間と名前で照らす。走らせた台本のファイルに限る）
      st.source = (P.model().steps || []).find((d) => plans.has(planOfFile(d.file)) && new RegExp(d.pattern).test(s.name)) || null;
      return st;
    });
    // ログの中の出来事（検知した・向き直りの目標）を区間に割り当てる
    const logs = result.log.map(([t, line]) => ({ t, line }));
    for (const lg of logs) {
      const st = steps.find((s) => !s.skipped && lg.t >= s.start - 1e-6 && lg.t <= s.end + 1e-6);
      if (!st || !lg.line.startsWith("  ")) continue;
      const m = lg.line.match(/向き直り: 目標 (-?\d+)度/);
      if (m) st.turnTarget = parseFloat(m[1]);
      else st.events.push({ t: lg.t, text: lg.line.trim(), i: idxAt(lg.t) });
    }
    return { ...result, shape, cum, idxAt, endT, steps, logs };
  }

  // 走行体の向き（ジャイロ。起動時0・左まわりで増える）を地図の角度にする
  const headingToMap = (h) => S.run.meta.startHeadingDeg + h;
  const sensorAt = (f, dist) => [f[F.x] + dist * Math.cos(rad(f[F.deg])), f[F.y] - dist * Math.sin(rad(f[F.deg]))];

  // ── 選んだ値が使われている区間 ──
  function paramSteps() {
    if (!S.run || !S.selParam) return [];
    const out = [];
    S.run.steps.forEach((st, k) => {
      if (!st.source) return;
      const uses = st.source.params.filter((p) => p.path === S.selParam.path && p.name === S.selParam.name);
      if (uses.length) out.push({ k, st, methods: [...new Set(uses.map((u) => u.method))] });
    });
    return out;
  }
  const highlighted = () => {
    const set = new Set(paramSteps().map((p) => p.k));
    if (S.selStep >= 0) set.add(S.selStep);
    return set;
  };

  // ── 地図 ──
  const canvas = () => $("simMap");
  function fit(box, pad = 120) {
    const c = canvas();
    const w = c.clientWidth, h = c.clientHeight;
    const bw = Math.max(box[2] - box[0], 200) + pad * 2, bh = Math.max(box[3] - box[1], 200) + pad * 2;
    S.view.scale = Math.min(w / bw, h / bh);
    S.view.cx = (box[0] + box[2]) / 2;
    S.view.cy = (box[1] + box[3]) / 2;
  }
  function boxOf(ranges) {
    const fr = S.run.frames;
    const b = [Infinity, Infinity, -Infinity, -Infinity];
    for (const [i0, i1] of ranges) {
      for (let i = i0; i <= i1; i++) {
        b[0] = Math.min(b[0], fr[i][F.x]); b[1] = Math.min(b[1], fr[i][F.y]);
        b[2] = Math.max(b[2], fr[i][F.x]); b[3] = Math.max(b[3], fr[i][F.y]);
      }
    }
    return b;
  }
  function fitAll() {
    if (S.run) fit(boxOf([[0, S.run.frames.length - 1]]), 250);
    else fit([0, 0, WORLD_WIDTH, WORLD_HEIGHT], 0);
  }
  const toScreen = (x, y) => {
    const c = canvas();
    return [(x - S.view.cx) * S.view.scale + c.clientWidth / 2, (y - S.view.cy) * S.view.scale + c.clientHeight / 2];
  };
  const toWorld = (sx, sy) => {
    const c = canvas();
    return [(sx - c.clientWidth / 2) / S.view.scale + S.view.cx, (sy - c.clientHeight / 2) / S.view.scale + S.view.cy];
  };

  function label(ctx, x, y, text, color = "#1c2230", align = "left") {
    const [sx, sy] = toScreen(x, y);
    ctx.save();
    ctx.setTransform(devicePixelRatio, 0, 0, devicePixelRatio, 0, 0);
    ctx.font = "600 12px system-ui, sans-serif";
    const w = ctx.measureText(text).width + 10;
    const bx = align === "left" ? sx + 8 : sx - w / 2;
    ctx.fillStyle = "rgba(255,255,255,.93)";
    ctx.strokeStyle = color;
    ctx.lineWidth = 1.5;
    ctx.beginPath();
    ctx.roundRect(bx, sy - 11, w, 20, 5);
    ctx.fill();
    ctx.stroke();
    ctx.fillStyle = "#1c2230";
    ctx.fillText(text, bx + 5, sy + 4);
    ctx.restore();
  }
  function dot(ctx, x, y, r, fill, stroke = "#fff") {
    ctx.beginPath();
    ctx.arc(x, y, r / S.view.scale, 0, Math.PI * 2);
    ctx.fillStyle = fill;
    ctx.fill();
    ctx.lineWidth = 1.5 / S.view.scale;
    ctx.strokeStyle = stroke;
    ctx.stroke();
  }
  function arrow(ctx, x, y, deg, len, color, dashed) {
    const ex = x + len * Math.cos(rad(deg)), ey = y - len * Math.sin(rad(deg));
    ctx.save();
    ctx.strokeStyle = color;
    ctx.fillStyle = color;
    ctx.lineWidth = 3 / S.view.scale;
    if (dashed) ctx.setLineDash([8 / S.view.scale, 6 / S.view.scale]);
    ctx.beginPath(); ctx.moveTo(x, y); ctx.lineTo(ex, ey); ctx.stroke();
    ctx.setLineDash([]);
    const a = rad(deg), hs = 14 / S.view.scale;
    ctx.beginPath();
    ctx.moveTo(ex, ey);
    ctx.lineTo(ex - hs * Math.cos(a - 0.45), ey + hs * Math.sin(a - 0.45));
    ctx.lineTo(ex - hs * Math.cos(a + 0.45), ey + hs * Math.sin(a + 0.45));
    ctx.closePath(); ctx.fill();
    ctx.restore();
    return [ex, ey];
  }

  // ETラリーのゲート（コの字）を、脚を結ぶ太い線＋通過順と色のラベルで描く
  function drawGate(ctx, g) {
    const color = GATE_COLORS[g.color] || "#888";
    const [x1, y1] = g.leg1, [x2, y2] = g.leg2;
    const cx = (x1 + x2) / 2, cy = (y1 + y2) / 2;
    const len = Math.hypot(x2 - x1, y2 - y1) || 1;
    const nx = -(y2 - y1) / len, ny = (x2 - x1) / len;  // 脚を結ぶ線に垂直（ラベルをよける向き）
    ctx.save();
    ctx.strokeStyle = color;
    ctx.lineWidth = 7 / S.view.scale;
    ctx.lineCap = "round";
    ctx.beginPath(); ctx.moveTo(x1, y1); ctx.lineTo(x2, y2); ctx.stroke();
    ctx.restore();
    dot(ctx, x1, y1, 5, color);
    dot(ctx, x2, y2, 5, color);
    label(ctx, cx + nx * 60, cy + ny * 60, `${g.order}. ${g.color}`, color, "center");
  }

  function frameAt(t) {
    const fr = S.run.frames;
    const i = S.run.idxAt(t);
    const a = fr[i], b = fr[Math.min(i + 1, fr.length - 1)];
    if (a === b || b[F.t] === a[F.t]) return a;
    const k = (t - a[F.t]) / (b[F.t] - a[F.t]);
    let dd = b[F.deg] - a[F.deg];
    if (dd > 180) dd -= 360; else if (dd < -180) dd += 360;
    return a.map((v, j) => (j === F.deg ? a[F.deg] + dd * k : v + (b[j] - v) * k));
  }
  const stepIndexAt = (t) => S.run.steps.findIndex((s) => !s.skipped && t >= s.start && t < s.end);

  function drawRobot(ctx, f) {
    const sh = S.run.shape;
    ctx.save();
    ctx.translate(f[F.x], f[F.y]);
    ctx.rotate(-rad(f[F.deg]));
    // 距離センサの見える範囲
    const sonar = f[F.sonar];
    const reach = sonar >= 0 ? sonar : 400;
    ctx.fillStyle = sonar >= 0 ? "rgba(255,140,0,.28)" : "rgba(255,140,0,.10)";
    ctx.beginPath();
    ctx.moveTo(sh.sonar, 0);
    ctx.arc(sh.sonar, 0, reach, -rad(12), rad(12));
    ctx.closePath(); ctx.fill();
    // 車体と車輪
    ctx.fillStyle = "rgba(40,48,64,.82)";
    ctx.strokeStyle = "#fff";
    ctx.lineWidth = 2 / S.view.scale;
    ctx.beginPath(); ctx.roundRect(-sh.rear, -sh.width / 2, sh.front + sh.rear, sh.width, 12); ctx.fill(); ctx.stroke();
    ctx.fillStyle = "#111";
    for (const side of [-1, 1]) ctx.fillRect(-28, side * sh.tread / 2 - 8, 56, 16);
    // 向き
    ctx.fillStyle = "#fff";
    ctx.beginPath(); ctx.moveTo(sh.front - 8, 0); ctx.lineTo(sh.front - 34, -14); ctx.lineTo(sh.front - 34, 14); ctx.closePath(); ctx.fill();
    ctx.restore();
    // カラーセンサ（見えている色で塗る。アームを上げると前を向く）
    const raised = f[F.arm] > 45;
    const [cx, cy] = sensorAt(f, raised ? sh.front : sh.colorSensor);
    dot(ctx, cx, cy, 6, hsvCss(f[F.h], f[F.s], f[F.v]), raised ? "#f0a" : "#ff0");
  }
  function hsvCss(h, s, v) {
    return `hsl(${h} ${s}% ${Math.max(4, v * (1 - s / 200))}%)`;
  }

  function draw() {
    const c = canvas();
    if (!c || !S.open) return;
    const dpr = devicePixelRatio || 1;
    if (c.width !== Math.round(c.clientWidth * dpr) || c.height !== Math.round(c.clientHeight * dpr)) {
      c.width = Math.round(c.clientWidth * dpr);
      c.height = Math.round(c.clientHeight * dpr);
    }
    const ctx = c.getContext("2d");
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.fillStyle = "#16361f";
    ctx.fillRect(0, 0, c.width, c.height);
    const sc = S.view.scale * dpr;
    ctx.setTransform(sc, 0, 0, sc, c.width / 2 - S.view.cx * sc, c.height / 2 - S.view.cy * sc);
    if (course.complete) ctx.drawImage(course, 0, 0, course.naturalWidth * 2, course.naturalHeight * 2);

    // コース全体の基準枠。添付PDFは1/2縮尺なので、実寸は5460×3640mm。
    ctx.save();
    ctx.strokeStyle = "rgba(255,255,255,.9)";
    ctx.lineWidth = 4 / S.view.scale;
    ctx.setLineDash([16 / S.view.scale, 10 / S.view.scale]);
    ctx.strokeRect(0, 0, WORLD_WIDTH, WORLD_HEIGHT);
    ctx.setLineDash([]);
    ctx.restore();
    label(ctx, 0, 0, "原点 (0,0) mm", "#fff");
    label(ctx, WORLD_WIDTH, WORLD_HEIGHT, "(5460,3640) mm", "#fff", "center");

    // ETラリーのゲート配置（実機・走行の状態によらず決まる、コース上の固定位置）
    const gates = (S.options && S.options.rallyGates && S.options.rallyGates[$("simCourse").value]) || [];
    for (const g of gates) drawGate(ctx, g);

    if (!S.run) return;

    const fr = S.run.frames;
    const hl = highlighted();
    const dim = hl.size > 0;
    // 軌跡（区間ごとの色）
    S.run.steps.forEach((st, k) => {
      if (st.skipped || st.i1 <= st.i0) return;
      const on = hl.has(k) || k === S.hoverStep;
      ctx.globalAlpha = dim && !on ? 0.28 : 1;
      ctx.strokeStyle = st.color;
      ctx.lineWidth = (on ? 6 : 3) / S.view.scale;
      ctx.lineJoin = ctx.lineCap = "round";
      ctx.beginPath();
      ctx.moveTo(fr[st.i0][F.x], fr[st.i0][F.y]);
      for (let i = st.i0 + 1; i <= st.i1; i++) ctx.lineTo(fr[i][F.x], fr[i][F.y]);
      ctx.stroke();
      // 選んだ区間は、カラーセンサの通った跡も描く（その場旋回は車軸が動かないので、こちらで見える）
      if (on) {
        const cs = S.run.shape.colorSensor;
        ctx.lineWidth = 2 / S.view.scale;
        ctx.setLineDash([4 / S.view.scale, 4 / S.view.scale]);
        ctx.beginPath();
        for (let i = st.i0; i <= st.i1; i++) {
          const [sx, sy] = sensorAt(fr[i], cs);
          if (i === st.i0) ctx.moveTo(sx, sy); else ctx.lineTo(sx, sy);
        }
        ctx.stroke();
        ctx.setLineDash([]);
      }
      // 区間の終わり（カラーセンサの位置）
      const [ex, ey] = sensorAt(fr[st.i1], S.run.shape.colorSensor);
      dot(ctx, ex, ey, on ? 5 : 3.5, st.color);
    });
    ctx.globalAlpha = 1;

    // はじめのボトルの位置（うすく）
    S.run.meta.bottleSetup.forEach((b) => {
      ctx.beginPath(); ctx.arc(b.x, b.y, b.r, 0, Math.PI * 2);
      ctx.setLineDash([6 / S.view.scale, 5 / S.view.scale]);
      ctx.lineWidth = 1.5 / S.view.scale; ctx.strokeStyle = "rgba(0,0,0,.45)"; ctx.stroke();
      ctx.setLineDash([]);
    });

    // 選んだ区間・値の説明を地図に描く
    for (const k of hl) overlayStep(ctx, k);

    // いまの位置
    const f = frameAt(S.t);
    const cur = stepIndexAt(S.t);
    if (cur >= 0 && S.run.steps[cur].turnTarget !== null) {
      const target = headingToMap(S.run.steps[cur].turnTarget);
      arrow(ctx, f[F.x], f[F.y], target, 260, "#e0245e", true);
      label(ctx, f[F.x] + 260 * Math.cos(rad(target)), f[F.y] - 260 * Math.sin(rad(target)),
        `目標の向き ${S.run.steps[cur].turnTarget}°`, "#e0245e");
    }
    S.run.meta.bottles.forEach((b, j) => {
      const bx = f[10 + j * 2], by = f[11 + j * 2];
      ctx.beginPath(); ctx.arc(bx, by, b.r, 0, Math.PI * 2);
      ctx.fillStyle = `rgb(${b.rgb.join(",")})`; ctx.fill();
      ctx.lineWidth = 3 / S.view.scale; ctx.strokeStyle = "#fff"; ctx.stroke();
    });
    drawRobot(ctx, f);
    for (const k of hl) overlayLabels(ctx, k);
  }

  // 選んだ値が「どこの話か」を描く（書き方ごとに描き方を変える）
  function overlayStep(ctx, k) {
    const st = S.run.steps[k];
    if (st.skipped) return;
    const fr = S.run.frames;
    const sh = S.run.shape;
    const uses = S.selParam ? paramSteps().find((p) => p.k === k) : null;
    if (!uses) return;
    const v = paramValue(S.selParam.path, S.selParam.name);
    const name = S.selParam.name;
    for (const method of uses.methods) {
      if ((method === "untilMm" || method === "untilBlackLine") && /Mm$/.test(name) && isFinite(v)) {
        // 区間の始まりから v mm 進んだ所
        const base = S.run.cum[st.i0];
        let i = st.i0;
        while (i < fr.length - 1 && S.run.cum[i] - base < v) i++;
        ctx.strokeStyle = "#fff";
        ctx.lineWidth = 10 / S.view.scale;
        ctx.globalAlpha = 0.55;
        ctx.beginPath(); ctx.moveTo(fr[st.i0][F.x], fr[st.i0][F.y]);
        for (let j = st.i0 + 1; j <= i; j++) ctx.lineTo(fr[j][F.x], fr[j][F.y]);
        ctx.stroke();
        ctx.globalAlpha = 1;
        dot(ctx, fr[st.i0][F.x], fr[st.i0][F.y], 5, "#fff", st.color);
        dot(ctx, fr[i][F.x], fr[i][F.y], 8, st.color);
      } else if (method === "untilClose" && isFinite(v)) {
        const [sx, sy] = sensorAt(fr[st.i1], sh.sonar);
        ctx.beginPath(); ctx.arc(sx, sy, v, 0, Math.PI * 2);
        ctx.setLineDash([10 / S.view.scale, 7 / S.view.scale]);
        ctx.lineWidth = 3 / S.view.scale; ctx.strokeStyle = "#ff8c00"; ctx.stroke();
        ctx.setLineDash([]);
      } else if ((method === "untilDeg" || method === "until") && /Deg$/.test(name) && isFinite(v)) {
        // 区間の始まりの向きから v 度回った向き（回った向きに合わせる）
        const a0 = fr[st.i0][F.deg];
        let turned = 0;
        for (let i = st.i0 + 1; i <= st.i1; i++) {
          let d = fr[i][F.deg] - fr[i - 1][F.deg];
          if (d > 180) d -= 360; else if (d < -180) d += 360;
          turned += d;
        }
        const dir = turned < 0 ? -1 : 1;
        const x = fr[st.i0][F.x], y = fr[st.i0][F.y], r = 220;
        ctx.fillStyle = "rgba(224,36,94,.16)";
        ctx.beginPath(); ctx.moveTo(x, y);
        ctx.arc(x, y, r, -rad(a0), -rad(a0 + dir * v), dir > 0);
        ctx.closePath(); ctx.fill();
        arrow(ctx, x, y, a0, r, "rgba(0,0,0,.5)", true);
        arrow(ctx, x, y, a0 + dir * v, r, "#e0245e", false);
      } else if (method === "turnTo" && st.turnTarget !== null) {
        const f1 = fr[st.i1];
        arrow(ctx, f1[F.x], f1[F.y], headingToMap(st.turnTarget), 240, "#e0245e", true);
      } else if (method === "untilSec" && isFinite(v)) {
        const i = S.run.idxAt(st.start + v);
        if (i <= st.i1 + 1) dot(ctx, fr[i][F.x], fr[i][F.y], 8, "#6a5acd");
      }
    }
    // 色の検知・距離センサの検知などの出来事
    for (const ev of st.events) {
      const [ex, ey] = sensorAt(fr[ev.i], fr[ev.i][F.arm] > 45 ? sh.front : sh.colorSensor);
      dot(ctx, ex, ey, 6, "#ffd400", "#000");
    }
  }

  function overlayLabels(ctx, k) {
    const st = S.run.steps[k];
    if (st.skipped) return;
    const fr = S.run.frames;
    const sh = S.run.shape;
    const f1 = fr[st.i1];
    label(ctx, f1[F.x], f1[F.y], `${st.name}：${st.reason || "終わらなかった"}`, st.color);
    const uses = S.selParam ? paramSteps().find((p) => p.k === k) : null;
    if (uses) {
      const v = P.findItem(S.selParam.path, S.selParam.name);
      const val = v ? P.valueOf(v.file, v.item) : "?";
      const name = S.selParam.name;
      for (const method of uses.methods) {
        if ((method === "untilMm" || method === "untilBlackLine") && /Mm$/.test(name)) {
          const base = S.run.cum[st.i0];
          let i = st.i0;
          while (i < fr.length - 1 && S.run.cum[i] - base < parseFloat(val)) i++;
          label(ctx, fr[i][F.x], fr[i][F.y],
            method === "untilBlackLine" ? `${name} = ${val}mm（ここから黒線を見る）` : `${name} = ${val}mm 進んだ所`, st.color);
        } else if (method === "untilClose") {
          const [sx, sy] = sensorAt(f1, sh.sonar);
          label(ctx, sx, sy - parseFloat(val), `${name} = ${val}mm（距離センサがこれより近くを見たら）`, "#ff8c00", "center");
        } else if ((method === "untilDeg" || method === "until") && /Deg$/.test(name)) {
          label(ctx, fr[st.i0][F.x], fr[st.i0][F.y], `${name} = ${val}°（区間の始まりの向きから）`, "#e0245e");
        } else if (method === "turnTo" && st.turnTarget !== null) {
          label(ctx, f1[F.x], f1[F.y] + 26 / S.view.scale, `目標の向き ${st.turnTarget}°`, "#e0245e");
        } else if (method === "untilSec") {
          const i = S.run.idxAt(st.start + parseFloat(val));
          if (i <= st.i1 + 1) label(ctx, fr[i][F.x], fr[i][F.y], `${name} = ${val}秒の時点`, "#6a5acd");
        } else if (/Power$/.test(name)) {
          const mid = fr[(st.i0 + st.i1) >> 1];
          label(ctx, mid[F.x], mid[F.y], `${name} = ${val}`, st.color);
        }
      }
    }
    for (const ev of st.events) {
      const [ex, ey] = sensorAt(fr[ev.i], fr[ev.i][F.arm] > 45 ? sh.front : sh.colorSensor);
      label(ctx, ex, ey, ev.text, "#b08c00");
    }
  }

  // ── タイムラインとセンサのグラフ ──
  function drawTimeline() {
    const c = $("simTimeline");
    if (!c || !S.run) return;
    const dpr = devicePixelRatio || 1;
    c.width = c.clientWidth * dpr; c.height = c.clientHeight * dpr;
    const ctx = c.getContext("2d");
    ctx.scale(dpr, dpr);
    const w = c.clientWidth, h = c.clientHeight, T = S.run.endT || 1;
    const hl = highlighted();
    ctx.clearRect(0, 0, w, h);
    ctx.fillStyle = "rgba(128,128,128,.15)";
    ctx.fillRect(0, 6, w, h - 12);
    S.run.steps.forEach((st, k) => {
      if (st.skipped) return;
      const x0 = (st.start / T) * w, x1 = Math.max(x0 + 1.5, (st.end / T) * w);
      ctx.globalAlpha = hl.size && !hl.has(k) ? 0.3 : 1;
      ctx.fillStyle = st.color;
      ctx.fillRect(x0, hl.has(k) ? 2 : 6, x1 - x0 - 0.5, hl.has(k) ? h - 4 : h - 12);
    });
    ctx.globalAlpha = 1;
    const x = (S.t / T) * w;
    ctx.fillStyle = "#000"; ctx.fillRect(x - 1, 0, 2, h);
    ctx.fillStyle = "#fff"; ctx.fillRect(x - 0.5, 0, 1, h);
    $("simTime").textContent = `${fmtT(S.t)} / ${fmtT(T)}`;
  }

  function colorBands() {
    const g = (n) => paramValue("src/Color.hpp", n);
    return [
      ["赤", g("kRedMinH"), 360, "#e53935"], ["赤", 0, g("kRedMaxH"), "#e53935"],
      ["黄", g("kYellowMinH"), g("kYellowMaxH"), "#f2c200"], ["緑", g("kGreenMinH"), g("kGreenMaxH"), "#2e9d4b"],
      ["青", g("kBlueMinH"), g("kBlueMaxH"), "#1e6fd9"],
    ];
  }

  function drawChart() {
    const c = $("simChart");
    if (!c || !S.run) return;
    const dpr = devicePixelRatio || 1;
    c.width = c.clientWidth * dpr; c.height = c.clientHeight * dpr;
    const ctx = c.getContext("2d");
    ctx.scale(dpr, dpr);
    const w = c.clientWidth, h = c.clientHeight;
    ctx.clearRect(0, 0, w, h);
    let t0, t1;
    if (S.selStep >= 0) {
      const st = S.run.steps[S.selStep];
      t0 = st.start - 0.3; t1 = st.end + 0.3;
    } else {
      t0 = S.t - 4; t1 = S.t + 4;
    }
    t0 = Math.max(0, t0); t1 = Math.min(S.run.endT, Math.max(t1, t0 + 0.5));
    const fr = S.run.frames;
    const i0 = S.run.idxAt(t0), i1 = S.run.idxAt(t1);
    const L = 108, X = (t) => L + ((t - t0) / (t1 - t0)) * (w - L - 8);
    const lanes = [
      { name: "反射光", y: 4, h: (h - 16) / 3 },
      { name: "色相（HSV の h）", y: 8 + (h - 16) / 3, h: (h - 16) / 3 },
      { name: "距離センサ", y: 12 + (2 * (h - 16)) / 3, h: (h - 16) / 3 },
    ];
    ctx.font = "11px system-ui, sans-serif";
    const textColor = getComputedStyle(document.body).color;
    for (const lane of lanes) {
      ctx.fillStyle = "rgba(128,128,128,.10)";
      ctx.fillRect(L, lane.y, w - L - 8, lane.h);
      ctx.fillStyle = textColor;
      ctx.fillText(lane.name, 6, lane.y + 13);
    }
    // 区間の区切り
    S.run.steps.forEach((st) => {
      if (st.skipped || st.end < t0 || st.start > t1) return;
      ctx.fillStyle = st.color;
      ctx.fillRect(X(Math.max(st.start, t0)), h - 3, X(Math.min(st.end, t1)) - X(Math.max(st.start, t0)), 3);
    });
    // 1. 反射光と目標（黒と白の中間）
    const la = lanes[0], ry = (v) => la.y + la.h - (v / 100) * la.h;
    const target = S.run.meta.target;
    ctx.strokeStyle = "#e0245e"; ctx.setLineDash([5, 4]);
    ctx.beginPath(); ctx.moveTo(L, ry(target)); ctx.lineTo(w - 8, ry(target)); ctx.stroke(); ctx.setLineDash([]);
    ctx.fillStyle = "#e0245e"; ctx.fillText(`目標 ${target}（これより暗いと黒線）`, 6, ry(target) + 4 > la.y + la.h ? la.y + la.h : ry(target) + 14);
    ctx.strokeStyle = textColor; ctx.lineWidth = 1.5;
    ctx.beginPath();
    for (let i = i0; i <= i1; i++) (i === i0 ? ctx.moveTo : ctx.lineTo).call(ctx, X(fr[i][F.t]), ry(fr[i][F.refl]));
    ctx.stroke();
    // 2. 色相と色の範囲（src/Color.hpp の値。入力中の値で描く）
    const lb = lanes[1], hy = (v) => lb.y + lb.h - (v / 360) * lb.h;
    for (const [nm, a, b, col] of colorBands()) {
      if (!isFinite(a) || !isFinite(b)) continue;
      ctx.fillStyle = col; ctx.globalAlpha = 0.18;
      ctx.fillRect(L, hy(b), w - L - 8, hy(a) - hy(b));
      ctx.globalAlpha = 1;
    }
    const chroma = paramValue("src/Color.hpp", "kChromaMinS");
    for (let i = i0; i <= i1; i++) {
      const f = fr[i];
      ctx.fillStyle = f[F.s] < chroma || f[F.v] <= paramValue("src/Color.hpp", "kBlackMaxV") ? "rgba(128,128,128,.5)" : hsvCss(f[F.h], f[F.s], f[F.v]);
      ctx.fillRect(X(f[F.t]) - 1.2, hy(f[F.h]) - 1.2, 2.4, 2.4);
    }
    // 3. 距離センサ（0〜500mm）と、選んだ区間の untilClose のしきい値
    const lc = lanes[2], MAX = 500, sy = (v) => lc.y + lc.h - (Math.min(v, MAX) / MAX) * lc.h;
    ctx.strokeStyle = "#ff8c00"; ctx.lineWidth = 1.5;
    ctx.beginPath();
    let pen = false;
    for (let i = i0; i <= i1; i++) {
      const v = fr[i][F.sonar];
      if (v < 0) { pen = false; continue; }
      (pen ? ctx.lineTo : ctx.moveTo).call(ctx, X(fr[i][F.t]), sy(v));
      pen = true;
    }
    ctx.stroke();
    const near = [];
    S.run.steps.forEach((st) => {
      if (st.skipped || !st.source || st.end < t0 || st.start > t1) return;
      for (const p of st.source.params) {
        if (p.method === "untilClose" && /Mm$/.test(p.name)) near.push({ st, p, v: paramValue(p.path, p.name) });
      }
    });
    for (const { st, p, v } of near) {
      if (!isFinite(v)) continue;
      ctx.strokeStyle = st.color; ctx.setLineDash([5, 4]);
      ctx.beginPath(); ctx.moveTo(X(Math.max(st.start, t0)), sy(v)); ctx.lineTo(X(Math.min(st.end, t1)), sy(v)); ctx.stroke();
      ctx.setLineDash([]);
      ctx.fillStyle = st.color; ctx.fillText(`${p.name} ${v}mm`, X(Math.max(st.start, t0)) + 3, sy(v) - 3);
    }
    // いまの時刻
    if (S.t >= t0 && S.t <= t1) {
      ctx.fillStyle = textColor; ctx.fillRect(X(S.t) - 0.75, 0, 1.5, h);
    }
    ctx.fillStyle = textColor;
    ctx.fillText(fmtT(t0), L, h - 5);
    ctx.textAlign = "right"; ctx.fillText(fmtT(t1), w - 8, h - 5); ctx.textAlign = "left";
  }

  // ── 区間の一覧・ログ ──
  function renderSteps() {
    const box = $("simSteps");
    box.replaceChildren();
    if (!S.run) return;
    const hl = highlighted();
    const cur = stepIndexAt(S.t);
    S.run.steps.forEach((st, k) => {
      const planParams = st.source ? st.source.params.filter((p) => p.path.startsWith("src/Plans/")) : [];
      const shared = st.source ? new Set(st.source.params.filter((p) => !p.path.startsWith("src/Plans/")).map((p) => p.name)).size : 0;
      const chips = el("div", { class: "sim-chips" },
        ...[...new Map(planParams.map((p) => [p.name, p])).values()].map((p) => el("button", {
          class: "sim-chip" + (S.selParam && S.selParam.name === p.name && S.selParam.path === p.path ? " on" : ""),
          title: `${p.path} の ${p.name}（.${p.method}）`,
          onclick: (e) => { e.stopPropagation(); P.focusParam(p.path, p.name); selectParam(p.path, p.name); },
        }, `${p.name} ${valueText(p.path, p.name)}`)),
        shared ? el("span", { class: "sim-shared", title: "走り方・色の判定など、全体に効く値" }, `＋全体の値${shared}個`) : null);
      box.append(el("div", {
        class: "sim-step" + (st.skipped ? " skipped" : "") + (hl.has(k) ? " hl" : "") + (k === cur ? " cur" : ""),
        onclick: () => selectStep(k),
        onmouseenter: () => { S.hoverStep = k; draw(); },
        onmouseleave: () => { S.hoverStep = -1; draw(); },
      },
        el("span", { class: "sw", style: `background:${st.color}` }),
        el("span", { class: "nm" }, st.name),
        el("span", { class: "tm" }, st.skipped ? "飛ばした" : `${st.start.toFixed(1)}–${st.end.toFixed(1)}s`),
        el("span", { class: "rs" + (/時間切れ|終わらなかった/.test(st.reason || "終わらなかった") ? " warn" : "") }, st.skipped ? "" : st.reason || "終わらなかった"),
        planParams.length || shared ? chips : null));
    });
  }
  function valueText(path, name) {
    const f = P.findItem(path, name);
    return f ? P.valueOf(f.file, f.item) : "";
  }

  function renderLog() {
    const box = $("simLog");
    box.replaceChildren();
    if (!S.run) return;
    // 同じ形の行（数字だけ違う）が続いたらまとめる（毎周期のセンサ記録など）
    const shapeOf = (s) => s.replace(/-?\d+(\.\d+)?/g, "#");
    let last = null;
    for (const lg of S.run.logs) {
      const shape = shapeOf(lg.line);
      if (last && last.shape === shape && !/^\[/.test(lg.line)) {
        last.count++;
        last.node.lastChild.textContent = ` ×${last.count}`;
        continue;
      }
      const node = el("div", { class: "sim-logline" + (/^\[/.test(lg.line) ? " step" : ""), onclick: () => seek(lg.t) },
        el("span", { class: "tm" }, lg.t.toFixed(2)), el("span", {}, lg.line), el("span", { class: "cnt" }));
      box.append(node);
      last = { shape, count: 1, node };
    }
  }

  // ── 操作 ──
  function seek(t) {
    if (!S.run) return;
    S.t = Math.max(0, Math.min(S.run.endT, t));
    if (S.follow) {
      const f = frameAt(S.t);
      S.view.cx = f[F.x]; S.view.cy = f[F.y];
    }
    refresh(false);
  }
  function refresh(full = true) {
    if (!S.run) { draw(); return; }
    draw();
    drawTimeline();
    drawChart();
    if (full) renderSteps();
    else {
      const cur = stepIndexAt(S.t);
      document.querySelectorAll(".sim-step").forEach((n, k) => n.classList.toggle("cur", k === cur));
    }
  }
  function selectStep(k) {
    S.selStep = S.selStep === k ? -1 : k;
    if (S.selStep >= 0) {
      const st = S.run.steps[k];
      if (!st.skipped) fit(boxOf([[st.i0, st.i1]]), 260);
      playStep(st);
    }
    P.markStepParams(S.selStep >= 0 && S.run.steps[S.selStep].source ? S.run.steps[S.selStep].source.params : []);
    refresh();
  }

  async function selectParam(path, name) {
    const same = S.selParam && S.selParam.path === path && S.selParam.name === name;
    S.selParam = same ? null : { path, name };
    S.selStep = -1;
    if (!S.open) setOpen(true);
    await loadOptions();
    // その値を使う区間が、まだ走らせていない台本にしかないなら、その台本から走らせる
    // （例: 相撲の値を見るのに、スタートから周回とデリバリーを走らせなくてよい）
    if (S.selParam && (!S.run || !paramSteps().length)) {
      const found = P.findItem(path, name);
      const files = [...new Set((found ? found.item.uses || [] : []).map((u) => planOfFile(u.file)))];
      const first = S.options.plans.findIndex((p) => files.includes(p));
      if (first >= 0) {
        document.querySelectorAll("#simPlans input").forEach((box, i) => { box.checked = i >= first; });
        $("simStart").value = "";
        await runSim();
        return;
      }
    }
    if (!S.run) { await runSim(); return; }
    focusParam();
  }
  function focusParam() {
    const ps = paramSteps();
    $("simParamInfo").replaceChildren();
    if (S.selParam) {
      const found = P.findItem(S.selParam.path, S.selParam.name);
      const uses = found ? found.item.uses || [] : [];
      const msg = ps.length ? `${S.selParam.name} を使う区間を太く描いています（${ps.length}か所）`
        : uses.length ? `${S.selParam.name} を使う区間（${[...new Set(uses.map((u) => u.step))].join("、")}）は、今回走らせた中にありません`
        : `${S.selParam.name} は台本の区間から直接は使われていません（全体に効く値かシミュレータの値）`;
      $("simParamInfo").append(el("span", {}, msg), el("button", { class: "linkish", onclick: () => { S.selParam = null; focusParam(); } }, "解除"));
    }
    const shown = ps.filter((p) => !p.st.skipped);
    if (shown.length) {
      // 距離の値（untilClose の円など）が収まるよう、値のぶん余白を広げる
      const v = paramValue(S.selParam.path, S.selParam.name);
      const pad = /Mm$/.test(S.selParam.name) && isFinite(v) ? Math.max(260, v + 120) : 260;
      fit(boxOf(shown.map((p) => [p.st.i0, p.st.i1])), pad);
      playStep(shown[0].st);
    }
    P.markStepParams([]);
    refresh();
  }
  // その区間の始まりから終わりまでを再生して止まる
  function playStep(st) {
    S.playUntil = st.end;
    seek(st.start);
    S.playing = true;
    updatePlay();
  }

  let lastFrame = 0;
  function loop(ts) {
    if (S.playing && S.run) {
      const dt = lastFrame ? (ts - lastFrame) / 1000 : 0;
      S.t += dt * S.speed;
      const stopAt = S.playUntil ?? S.run.endT;
      if (S.t >= stopAt) { S.t = stopAt; S.playing = false; S.playUntil = null; updatePlay(); }
      seek(S.t);
    }
    lastFrame = ts;
    requestAnimationFrame(loop);
  }
  requestAnimationFrame(loop);
  function updatePlay() { $("simPlay").textContent = S.playing ? "⏸" : "▶"; }

  // ── 走らせる ──
  async function loadOptions() {
    if (S.options) return;
    const options = await (await fetch("/api/sim/options")).json();
    if (S.options) return;  // 同時に呼ばれたとき
    S.options = options;
    const plans = $("simPlans");
    plans.replaceChildren(...S.options.plans.map((p) => el("label", {},
      el("input", { type: "checkbox", value: p, checked: "" }), p)));
    $("simStart").replaceChildren(el("option", { value: "" }, "自動（最初の台本から）"),
      ...Object.entries(S.options.presets).map(([k, v]) => el("option", { value: k }, v)));
    draw();  // ゲート配置など、走らせなくても分かる情報を反映する
  }

  async function runSim() {
    if (S.busy) return;
    await loadOptions();
    S.busy = true;
    const status = $("simStatus");
    status.className = "sim-status busy";
    status.textContent = "ビルドして走らせています…";
    $("simRun").disabled = true;
    const plans = [...document.querySelectorAll("#simPlans input:checked")].map((i) => i.value);
    const course = $("simCourse").value;
    const bottles = S.options.bottles[course].map((b) => ({ ...b }));
    bottles[0].color = $("simCarry").value;
    const changes = P.unsavedChanges();
    try {
      const res = await fetch("/api/sim/run", {
        method: "POST",
        headers: { "Content-Type": "application/json", "X-Params-Token": P.token },
        body: JSON.stringify({ plans, course, start: $("simStart").value, bottles, changes }),
      });
      const body = await res.json();
      if (!res.ok) throw new Error(body.error || res.statusText);
      S.run = prepare(body);
      S.runEdits = JSON.stringify(changes);
      S.t = 0;
      S.selStep = -1;
      const end = S.run.meta.end;
      status.className = "sim-status" + (/最後まで/.test(end) ? " ok" : " warn");
      status.textContent = `${fmtT(S.run.endT)}：${end}` + (changes.length ? `（保存前の値 ${changes.length}件を反映）` : "");
      renderLog();
      fitAll();
      if (S.selParam) focusParam(); else refresh();
      S.playing = true;
      updatePlay();
    } catch (e) {
      status.className = "sim-status error";
      status.replaceChildren(el("pre", {}, e.message));
    } finally {
      S.busy = false;
      $("simRun").disabled = false;
      checkStale();
    }
  }

  // 走らせた後に値を変えたら知らせる（地図の目印は入力中の値で描くが、軌跡は古いまま）
  function checkStale() {
    const stale = S.run && JSON.stringify(P.unsavedChanges()) !== S.runEdits;
    $("simStale").hidden = !stale;
  }

  function setOpen(open) {
    S.open = open;
    document.body.classList.toggle("sim-open", open);
    $("sim").hidden = !open;
    $("simToggle").classList.toggle("on", open);
    if (open) {
      loadOptions();
      requestAnimationFrame(() => { if (!S.run) fitAll(); refresh(); });
    }
  }

  // ── 地図のマウス操作 ──
  function bindMap() {
    const c = canvas();
    let drag = null;
    c.addEventListener("wheel", (e) => {
      e.preventDefault();
      const r = c.getBoundingClientRect();
      const [wx, wy] = toWorld(e.clientX - r.left, e.clientY - r.top);
      S.view.scale *= Math.exp(-e.deltaY * 0.0015);
      S.view.scale = Math.max(0.04, Math.min(3, S.view.scale));
      const [nx, ny] = toWorld(e.clientX - r.left, e.clientY - r.top);
      S.view.cx += wx - nx; S.view.cy += wy - ny;
      draw();
    }, { passive: false });
    c.addEventListener("mousedown", (e) => { drag = { x: e.clientX, y: e.clientY, cx: S.view.cx, cy: S.view.cy, moved: false }; });
    window.addEventListener("mousemove", (e) => {
      if (drag) {
        const dx = e.clientX - drag.x, dy = e.clientY - drag.y;
        if (Math.abs(dx) + Math.abs(dy) > 3) drag.moved = true;
        S.view.cx = drag.cx - dx / S.view.scale; S.view.cy = drag.cy - dy / S.view.scale;
        draw();
        return;
      }
      if (e.target !== c) return;
      if (S.run) {
        const hit = nearest(e);
        const tip = $("simTip");
        if (hit) {
          const st = S.run.steps[hit.k];
          tip.hidden = false;
          tip.textContent = `${st.name}　${fmtT(hit.t)}　反射光 ${S.run.frames[hit.i][F.refl]}`;
          tip.style.left = `${e.offsetX + 14}px`; tip.style.top = `${e.offsetY + 10}px`;
        } else tip.hidden = true;
      }
      const [wx, wy] = toWorld(e.offsetX, e.offsetY);
      $("simCoords").textContent = `座標: (${(wx / COURSE.scale).toFixed(0)}, ${(wy / COURSE.scale).toFixed(0)}) mm　原点: 左上`;
    });
    window.addEventListener("mouseup", (e) => {
      if (drag && !drag.moved && e.target === c && S.run) {
        const hit = nearest(e);
        if (hit) { S.playing = false; updatePlay(); seek(hit.t); }
      }
      drag = null;
    });
    c.addEventListener("mouseleave", () => {
      $("simTip").hidden = true;
      $("simCoords").textContent = "原点: 左上 (0,0) mm　コース: 5460 × 3640 mm";
    });
  }
  function nearest(e) {
    const [wx, wy] = toWorld(e.offsetX, e.offsetY);
    const fr = S.run.frames;
    let best = null, bestD = 14 / S.view.scale;
    for (let i = 0; i < fr.length; i += 1) {
      const d = Math.hypot(fr[i][F.x] - wx, fr[i][F.y] - wy);
      if (d < bestD) { bestD = d; best = i; }
    }
    if (best === null) return null;
    const t = fr[best][F.t];
    const k = stepIndexAt(t);
    return k >= 0 ? { i: best, t, k } : null;
  }

  function bindTimeline() {
    const c = $("simTimeline");
    let down = false;
    const at = (e) => { const r = c.getBoundingClientRect(); seek(((e.clientX - r.left) / r.width) * (S.run ? S.run.endT : 0)); };
    c.addEventListener("mousedown", (e) => { down = true; S.playing = false; updatePlay(); at(e); });
    window.addEventListener("mousemove", (e) => { if (down) at(e); });
    window.addEventListener("mouseup", () => { down = false; });
  }

  function init() {
    $("simToggle").addEventListener("click", () => setOpen(!S.open));
    $("simRun").addEventListener("click", runSim);
    $("simPlay").addEventListener("click", () => {
      if (!S.run) return;
      if (S.t >= S.run.endT) S.t = 0;
      S.playing = !S.playing;
      updatePlay();
    });
    $("simSpeed").addEventListener("change", (e) => { S.speed = parseFloat(e.target.value); });
    $("simFollow").addEventListener("change", (e) => { S.follow = e.target.checked; seek(S.t); });
    $("simFit").addEventListener("click", () => { fitAll(); draw(); });
    $("simCourse").addEventListener("change", () => { draw(); runSim(); });
    bindMap();
    bindTimeline();
    window.addEventListener("resize", () => refresh(false));
    document.addEventListener("keydown", (e) => {
      if (!S.open || !S.run || e.target.closest("input, select, textarea")) return;
      if (e.key === " ") { e.preventDefault(); $("simPlay").click(); }
      if (e.key === "ArrowRight") seek(S.t + (e.shiftKey ? 1 : 0.1));
      if (e.key === "ArrowLeft") seek(S.t - (e.shiftKey ? 1 : 0.1));
    });
  }

  return {
    init,
    selectParam,
    onEdit() { if (S.open) { checkStale(); draw(); drawChart(); renderSteps(); } },
    onModel() { if (S.run) { S.run = prepare(S.run); refresh(); } },
    isSelected: (path, name) => !!S.selParam && S.selParam.path === path && S.selParam.name === name,
    state: S,  // 開発者ツールで中身を見るため
  };
})();
