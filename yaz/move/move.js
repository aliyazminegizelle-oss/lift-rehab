// Movement engine: poses, equipment, tempos and drawing for every exercise.
// Each exercise is one entry in EX. pose(p) returns the body position for p = 0 (start) to 1 (end of the lift).
// Load with:  <script type="module" src="move/move.js"></script>   Use with:  Move.mount(element, "bicepCurl")
const D = Math.PI / 180, m = (a, b, p) => a + (b - a) * p;
const add = (a, b) => [a[0] + b[0], a[1] + b[1], a[2] + b[2]];
const sub = (a, b) => [a[0] - b[0], a[1] - b[1], a[2] - b[2]];
const mul = (a, s) => [a[0] * s, a[1] * s, a[2] * s];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
const len = a => Math.hypot(a[0], a[1], a[2]);
const nrm = a => { const l = len(a) || 1; return [a[0] / l, a[1] / l, a[2] / l]; };
const crs = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const lrp = (a, b, p) => [a[0] + (b[0] - a[0]) * p, a[1] + (b[1] - a[1]) * p, a[2] + (b[2] - a[2]) * p];
const two = f => [f(1), f(-1)];

// Body proportions (about 180 units tall)
const SP = 50, SHW = 17, HW = 9, UA = 30, FA = 27, TH = 44, SN = 44, ANK = 8, FT = 13;

function rotY(v, y) { const c = Math.cos(y * D), s = Math.sin(y * D); return [v[0] * c + v[2] * s, v[1], -v[0] * s + v[2] * c]; }
function frame(yaw = 0, lean = 0, roll = 0) {
  const r = roll * D, l = lean * D;
  const R = [Math.cos(r), Math.sin(r), 0], U = [-Math.sin(r), Math.cos(r), 0], F = [0, 0, 1];
  const U2 = add(mul(U, Math.cos(l)), mul(F, Math.sin(l))), F2 = sub(mul(F, Math.cos(l)), mul(U, Math.sin(l)));
  return { R: rotY(R, yaw), U: rotY(U2, yaw), F: rotY(F2, yaw), Rh: rotY([1, 0, 0], yaw), Fh: rotY([0, 0, 1], yaw) };
}
function ik(S, T, a, b, pole) {
  let d = sub(T, S), dl = len(d);
  const u = dl > 1e-6 ? mul(d, 1 / dl) : [0, -1, 0];
  dl = Math.max(Math.abs(a - b) + 0.01, Math.min(a + b - 0.01, dl));
  const ca = Math.max(-1, Math.min(1, (a * a + dl * dl - b * b) / (2 * a * dl))), sa = Math.sqrt(1 - ca * ca);
  let v = sub(pole, mul(u, dot(pole, u)));
  if (len(v) < 1e-5) v = Math.abs(u[1]) < 0.9 ? crs(u, [0, 1, 0]) : crs(u, [1, 0, 0]);
  v = nrm(v);
  return [add(S, add(mul(u, a * ca), mul(v, a * sa))), add(S, mul(u, dl))];
}

function solve(o) {
  let fr = frame(o.yaw || 0, o.lean || 0, o.roll || 0);
  const pel = o.pel || [0, 95, 0];
  if (o.chest) {
    const U = nrm(sub(o.chest, pel)), F = nrm(crs(fr.Rh, U)), R = crs(U, F);
    fr = { ...fr, R, U, F };
  }
  // Spine curl: the pelvis tilts one way and the ribs the other, so the back rounds instead of hinging at the hips.
  let f0 = fr, f2 = fr;
  if (o.curl && !o.chest) { f0 = frame(o.yaw || 0, (o.lean || 0) - o.curl, o.roll || 0); f2 = frame(o.yaw || 0, (o.lean || 0) + o.curl, o.roll || 0); }
  const spine = [f0.U, fr.U, f2.U], hipsF = f0;
  const { R, U, F, Rh, Fh } = f2;
  const L = (x, y, z) => add(add(mul(R, x), mul(U, y)), mul(F, z));
  const ch = add(pel, mul(add(add(spine[0], spine[1]), spine[2]), SP / 3));
  const sh = [add(ch, L(SHW, -2, 0)), add(ch, L(-SHW, -2, 0))];
  const hip = [add(pel, mul(R, HW)), add(pel, mul(R, -HW))];
  const J = { pel, ch, R, U, F, Rh, Fh, spine, hipsF, scap: o.scap || 0, flat: {}, holds: {}, foot: {}, palm: {}, epole: {}, kpole: {}, sha: sh[0], shb: sh[1], hipa: hip[0], hipb: hip[1] };
  const P = (s, i) => {
    if (!Array.isArray(s) || typeof s[0] !== "string") return s;
    const [r, x = 0, y = 0, z = 0] = s;
    switch (r) {
      case "w": return [x, y, z];
      case "sh": return add(sh[i], L(x, y, z));
      case "sha": return add(sh[0], L(x, y, z));
      case "shb": return add(sh[1], L(x, y, z));
      case "ch": return add(ch, L(x, y, z));
      case "pel": return add(pel, L(x, y, z));
      case "shw": return add(sh[i], [x, y, z]);
      case "pw": return add(pel, [x, y, z]);
      case "fl": return add([pel[0], ANK + z, pel[2]], add(mul(Rh, x), mul(Fh, y)));
    }
    return [0, 0, 0];
  };
  const pole = q => q.w ? q.w : L(q[0], q[1], q[2]);
  ["a", "b"].forEach((n, i) => {
    const s = i ? -1 : 1;
    const A = Object.assign({ h: ["sh", s * 3, -55, 3], pole: [0, 0, -1] }, (o.arms || [])[i]);
    const [E, H] = ik(sh[i], P(A.h, i), UA, FA, pole(A.pole));
    J["e" + n] = E; J["h" + n] = H; J.epole[n] = pole(A.pole); J["t3" + n] = P(A.h, i);
    // For the 3D athlete: a palm pressed flat on something ({n: way the palm faces, d: way the fingers point}),
    // a fist round a handle that isn't in props, or a palm direction for a fist.
    // cup: how far the fingers curl (0 flat, 1 fist). dir null: the hand carries on in line with the forearm.
    if (A.flat) J.flat[n] = { n: A.flat, d: A.dir === null ? null : A.dir || [0, 1, 0], cup: A.cup || 0, grab: A.grab };
    if (A.hold) J.holds[n] = A.hold.l ? L(...A.hold.l) : A.hold;
    if (A.palm) J.palm[n] = A.palm.l ? L(...A.palm.l) : A.palm;
    const G = Object.assign({ f: ["fl", s * 10, 1], pole: [0, 0, 1] }, (o.legs || [])[i]);
    const [K, Fp] = ik(hip[i], P(G.f, i), TH, SN, pole(G.pole));
    J["k" + n] = K; J["f" + n] = Fp; J.kpole[n] = pole(G.pole);
    J.foot[n] = { plant: G.heel != null || !Array.isArray(G.toe), heel: G.heel, air: G.air || 0, on: G.on || 0, at: P(G.f, i) };
    let toe;
    if (Array.isArray(G.toe)) toe = add(Fp, mul(nrm(G.toe), FT));
    else { const dy = Math.max(0, Math.min(FT - 0.5, Fp[1] - 1)); toe = add(Fp, add(mul(Fh, Math.sqrt(FT * FT - dy * dy)), [0, -dy, 0])); }
    J["t" + n] = toe;
  });
  J.head = add(ch, L(0, 22, 1.5));
  if (o.head) J.head = add(J.head, L(...o.head));
  const pt = x => typeof x === "string" ? J[x] : Array.isArray(x) ? (typeof x[0] === "string" ? P(x, 0) : x)
    : x && x.j ? add(J[x.j], x.o || [0, 0, 0]) : x && x.mid ? lrp(pt(x.mid[0]), pt(x.mid[1]), 0.5) : x;
  const ax = v => v && v.l ? L(...v.l) : v;
  J.reprop = () => { J.props = (o.props || []).map(q => ({ ...q, a: pt(q.a), b: pt(q.b), at: pt(q.at), axis: ax(q.axis), face: ax(q.face), c3: pt(q.c3) })); };
  J.reprop();
  const refs = (x, h) => x === h || !!(x && (x.j === h || (x.mid && x.mid.includes(h))));
  ["ha", "hb"].forEach(h => (o.props || []).forEach(q => {
    if (!(refs(q.at, h) || refs(q.a, h) || refs(q.b, h))) return;
    J.holds[h[1]] = q.t === "db" ? ax(q.axis) : q.hold ? sub(pt(q.b), pt(q.a)) : (J.holds[h[1]] || true);
  }));
  return J;
}

// Muscle overlays: [center, normal, long axis, half-length, half-width]
function muscle(J, n) {
  const { R, U, F } = J, s = n.endsWith("b") ? -1 : 1, side = n.endsWith("a") || n.endsWith("b");
  const shs = s > 0 ? J.sha : J.shb, hip = s > 0 ? J.hipa : J.hipb, Rs = mul(R, s);
  switch (n.replace(/_[ab]$/, "")) {
    case "lat": return [add(lrp(shs, hip, 0.42), add(mul(F, -5), mul(Rs, 1))), nrm(add(mul(F, -1), mul(Rs, 0.9))), U, 15, 7.5];
    case "pec": return [add(J.ch, add(add(mul(Rs, 8.5), mul(U, -8)), mul(F, 9.5))), nrm(add(F, mul(Rs, 0.15))), R, 9, 7];
    case "cuff": return [add(shs, add(add(mul(F, -7.5), mul(U, -7)), mul(Rs, -4))), nrm(add(mul(F, -1), mul(Rs, 0.2))), R, 8, 6];
    case "serr": return [add(lrp(shs, hip, 0.32), add(mul(Rs, 2), mul(F, 5))), nrm(add(Rs, mul(F, 0.5))), U, 9, 5.5];
    case "rhom": return [add(J.ch, add(mul(F, -9.5), mul(U, -9))), mul(F, -1), U, 11, 8];
    case "abs": return [add(lrp(J.pel, J.ch, 0.42), mul(F, 9)), F, U, 15, 7.5];
    case "glute": return [add(J.pel, add(add(mul(F, -9), mul(U, -3)), mul(Rs, side ? 5 : 0))), mul(F, -1), U, 9, side ? 7 : 12];
  }
  return null;
}

// ---- Rendering ----
const hex = h => [parseInt(h.slice(1, 3), 16), parseInt(h.slice(3, 5), 16), parseInt(h.slice(5, 7), 16)];
const GREY = ["#e4e8ee", "#ffffff", "#c3c9d2", "#8b929d", "#5a606a"].map(hex);
const RED = ["#ff7a6b", "#ff907f", "#e2382c", "#a5171b", "#6c0c10"].map(hex);
const STOPS = [0, 0.2, 0.55, 0.85, 1];
const rgb = (c, b) => `rgb(${Math.min(255, c[0] * b) | 0},${Math.min(255, c[1] * b) | 0},${Math.min(255, c[2] * b) | 0})`;
const LW = nrm([-0.55, 0.75, 0.6]);

function camera(yaw, pitch) {
  const cy = yaw * D, cp = pitch * D;
  const Rs = [Math.cos(cy), 0, -Math.sin(cy)];
  const Us = [-Math.sin(cy) * Math.sin(cp), Math.cos(cp), -Math.cos(cy) * Math.sin(cp)];
  const C = [Math.sin(cy) * Math.cos(cp), Math.sin(cp), Math.cos(cy) * Math.cos(cp)];
  return { Rs, Us, C, p: P => [dot(P, Rs), -dot(P, Us), dot(P, C)] };
}

function points(J) {
  const pts = ["pel", "ch", "head", "ha", "hb", "ea", "eb", "fa", "fb", "ta", "tb", "ka", "kb", "sha", "shb"].map(k => J[k]);
  J.props.forEach(q => { ["a", "b", "at", "c3"].forEach(k => q[k] && pts.push(q[k])); (q.pts || []).forEach(x => pts.push(x)); });
  return pts;
}

// Pose the 3D athlete to a solved frame; J then holds her real joint positions, and the equipment is placed from them.
function body3d(J, ex) {
  const kind = ex && ex.palms;
  if (ex && ex.grip) { J.holds.a = J.holds.a || [1, 0, 0]; J.holds.b = J.holds.b || [1, 0, 0]; }   // overhand on a bar
  // Which way each palm faces when it holds something.
  const face = n => {
    const s = n === "a" ? 1 : -1, u = sub(J["h" + n], J["e" + n]), inn = mul(J.R, -s);
    if (J.palm[n]) return J.palm[n];
    if (ex && ex.grip) return J.F;                       // pull-ups, pulldowns: forward
    switch (kind) {
      case "fwd": return J.F;                            // overhead band work
      case "in": return inn;                             // neutral grip
      case "back": return mul(J.F, -1);                  // deadlift
      case "side": return add(J.F, inn);                 // raises: in at the bottom, forward with thumbs up at the top
      case "up": return crs(mul(J.R, -1), u);            // curls: turns with the forearm
      case "down": return crs(J.R, u);                   // pushdowns, pull-aparts
      case "rot": return mul(crs(J.U, u), -s);           // rotations with the elbow at the side
    }
    return null;
  };
  J.palm = { a: face("a"), b: face("b") };
  window.Fig3D.pose(J);
  J.reprop(); return J;
}

function fit(ex, yaw, pitch, W, H, pad) {
  const cam = camera(yaw, pitch), all = [];
  [0, 0.25, 0.5, 0.75, 1].forEach(p => points(solve(ex.pose(p, 0))).forEach(q => all.push(q)));
  const lo = [1e9, 1e9, 1e9], hi = [-1e9, -1e9, -1e9];
  all.forEach(q => { for (let i = 0; i < 3; i++) { lo[i] = Math.min(lo[i], q[i]); hi[i] = Math.max(hi[i], q[i]); } });
  lo[1] = Math.min(lo[1], 0);
  const c = lrp(lo, hi, 0.5), pc = cam.p(c);
  let x0 = 1e9, x1 = -1e9, y0 = 1e9, y1 = -1e9;
  all.forEach(q => { const r = cam.p(q); x0 = Math.min(x0, r[0] - pc[0]); x1 = Math.max(x1, r[0] - pc[0]); y0 = Math.min(y0, r[1] - pc[1]); y1 = Math.max(y1, r[1] - pc[1]); });
  const s = Math.min((W - 2 * pad) / (x1 - x0 + 30), (H - 2 * pad) / (y1 - y0 + 30));
  // arc samples (world), for the glowing path: traced on the 3D athlete when she is loaded
  const at3 = i => { const J = solve(ex.pose(i / 28, 0)); return window.Fig3D ? body3d(J, ex) : J; };
  const arc = (ex.arc || []).map(k => { const a = []; for (let i = 0; i <= 28; i++) a.push(at3(i)[k]); return a; });
  return { c, s, ox: W / 2 - s * (x0 + x1) / 2, oy: H / 2 - s * (y0 + y1) / 2 + 4, arc, ground: lrp([lo[0], 0, lo[2]], [hi[0], 0, hi[2]], 0.5), span: [hi[0] - lo[0], hi[2] - lo[2]] };
}

function draw(ctx, ex, p, k, v) {
  const { W, H, f } = v, cam = camera(v.yaw, v.pitch), s = f.s, pc = cam.p(f.c);
  const S = P => { const q = cam.p(P); return [(q[0] - pc[0]) * s + f.ox, (q[1] - pc[1]) * s + f.oy, q[2]]; };
  const J = solve(ex.pose(p, k));
  // 3D athlete: pose her to this frame's joints (feet pinned if they are on the floor, else the hips),
  // and let her real hand and foot positions place the equipment.
  const D3 = window.Fig3D && v.three !== false;
  if (D3) body3d(J, ex);
  const Ls = (() => { const x = dot(LW, cam.Rs), y = -dot(LW, cam.Us), l = Math.hypot(x, y) || 1; return [x / l, y / l]; })();
  const items = [];

  // background
  if (v.bg !== false) {
    const g = ctx.createRadialGradient(W * 0.5, H * 0.32, 10, W * 0.5, H * 0.45, Math.max(W, H) * 0.85);
    g.addColorStop(0, "#5b616b"); g.addColorStop(0.45, "#363a41"); g.addColorStop(1, "#1a1c20");
    ctx.fillStyle = g; ctx.fillRect(0, 0, W, H);
  }
  // floor mat and contact shadow
  const gc = [J.pel[0] * 0.5 + (J.fa[0] + J.fb[0]) * 0.25, 0, J.pel[2] * 0.5 + (J.fa[2] + J.fb[2]) * 0.25];
  const mx = Math.max(70, f.span[0] * 0.62), mz = Math.max(55, f.span[1] * 0.7);
  const mat = [[-mx, -mz], [mx, -mz], [mx, mz], [-mx, mz]].map(([x, z]) => S([f.ground[0] + x, 0, f.ground[2] + z]));
  ctx.beginPath(); mat.forEach((q, i) => i ? ctx.lineTo(q[0], q[1]) : ctx.moveTo(q[0], q[1])); ctx.closePath();
  ctx.fillStyle = v.bg === false ? "rgba(51,32,31,.12)" : "#17191c"; ctx.fill(); ctx.strokeStyle = "rgba(255,255,255,.07)"; ctx.lineWidth = 1; ctx.stroke();
  {
    const c = S(gc), a1 = S(add(gc, [40, 0, 0])), a2 = S(add(gc, [0, 0, 28]));
    ctx.save(); ctx.setTransform(...base(ctx, [a1[0] - c[0], a1[1] - c[1], a2[0] - c[0], a2[1] - c[1], c[0], c[1]], v.dpr));
    const g = ctx.createRadialGradient(0, 0, 0, 0, 0, 1); g.addColorStop(0, v.bg === false ? "rgba(51,32,31,.35)" : "rgba(0,0,0,.55)"); g.addColorStop(1, "rgba(0,0,0,0)");
    ctx.fillStyle = g; ctx.beginPath(); ctx.arc(0, 0, 1, 0, 7); ctx.fill(); ctx.restore();
  }

  // body depth range for shading
  const bodyPts = ["sha", "shb", "ea", "eb", "ha", "hb", "ka", "kb", "fa", "fb", "pel", "head"].map(n => cam.p(J[n])[2]);
  const dmin = Math.min(...bodyPts), dmax = Math.max(...bodyPts), br = d => 0.62 + 0.38 * Math.max(0, Math.min(1, (d - dmin) / (dmax - dmin + 1e-3)));
  const hl = new Set(v.muscle === false ? [] : ex.hl || []);

  if (D3) {
    const regions = [...hl].map(n => muscle(J, n)).filter(Boolean);
    items.push({ z: S(J.pel)[2], d: () => { ctx.save(); ctx.setTransform(v.dpr, 0, 0, v.dpr, 0, 0);
      window.Fig3D.render(ctx, { W, H, dpr: v.dpr, cam, c: f.c, s, ox: f.ox, oy: f.oy, hl, regions, p, props: J.props });  ctx.restore(); } });
  } else {
  const cap = (A, B, r1, r2, red) => {
    const a = S(A), b = S(B), z = (a[2] + b[2]) / 2;
    items.push({ z, d: () => capsule(ctx, a, b, r1 * s, r2 * s, br(z), red, Ls) });
  };
  const ball = (C, r, red, dz = 0.3) => { const c = S(C); items.push({ z: c[2] + dz, d: () => sphere(ctx, c, r * s, br(c[2]), red, Ls) }); };

  ["a", "b"].forEach(n => {
    const red = x => hl.has(x + "_" + n) || hl.has(x);
    cap(J["sh" + n], J["e" + n], 5.8, 4.7, red("ua"));
    cap(J["e" + n], J["h" + n], 4.6, 3.5, red("fa"));
    cap(J["hip" + n], J["k" + n], 8.4, 6, red("th"));
    cap(J["k" + n], J["f" + n], 5.9, 4.1, red("sn"));
    cap(J["f" + n], J["t" + n], 4.3, 3.2, false);
    ball(J["sh" + n], red("delt") ? 8 : 6.6, red("delt"), 0.6);
    ball(J["e" + n], 4.8, red("ua") && red("fa"));
    ball(J["h" + n], 4.1, false);
    ball(J["k" + n], 6.1, red("th") && red("sn"));
    ball(J["f" + n], 4.3, false);
  });
  // neck + head
  cap(add(J.ch, mul(J.U, 3)), add(J.ch, mul(J.U, 13)), 4.6, 4.4, false);
  {
    const c = S(J.head), u = S(add(J.head, J.U)), ux = u[0] - c[0], uy = u[1] - c[1], ul = Math.hypot(ux, uy) || 1;
    const fz = dot(J.F, cam.C);
    items.push({ z: c[2] + 2, d: () => egg(ctx, c, [ux / ul, uy / ul], 12.5 * s * Math.max(0.84, Math.min(1, ul / s)), 10.2 * s, br(c[2]), Ls, v.dpr) });
  }
  // torso hull
  {
    const { R, U, F } = J, w = lrp(J.ch, J.pel, 0.62);
    const P3 = [J.sha, J.shb, add(J.ch, mul(F, 9)), add(J.ch, mul(F, -8)), add(J.ch, mul(U, 4)),
      add(w, mul(R, 12)), add(w, mul(R, -12)), add(w, mul(F, 7.5)), add(w, mul(F, -7)),
      J.hipa, J.hipb, add(J.pel, mul(F, 7)), add(J.pel, mul(F, -9)), add(J.pel, mul(U, -5))];
    const P2 = P3.map(S), z = (S(J.ch)[2] + S(J.pel)[2]) / 2;
    items.push({ z, d: () => torso(ctx, hull(P2), 8.5 * s, br(z), Ls) });
    // muscle overlays on the torso
    hl.forEach(n => {
      const M = muscle(J, n); if (!M) return;
      const facing = dot(M[1], cam.C); if (facing < 0.08) return;
      const c = S(M[0]), e1 = nrm(M[2]), e2 = nrm(crs(M[1], e1));
      const p1 = S(add(M[0], mul(e1, M[3] * 1.3))), p2 = S(add(M[0], mul(e2, M[4] * 1.35)));
      items.push({ z: z + 0.5 + facing, d: () => patch(ctx, c, p1, p2, Math.min(1, facing * 2.2), Ls, v.dpr) });
    });
  }
  }

  // props
  J.props.forEach(q => {
    if (D3) return;   // drawn in 3D with her, so everything overlaps correctly
    if (q.t === "line") { const a = S(q.a), b = S(q.b); items.push({ z: (a[2] + b[2]) / 2 + (q.dz || 0), d: () => bar(ctx, a, b, (q.w || 4) * s, q.c || "iron") }); }
    else if (q.t === "band") { const a = S(q.a), b = S(q.b), L3 = len(sub(q.b, q.a)), sag = Math.max(0, 62 - L3) * 0.4, mid = S(add(lrp(q.a, q.b, 0.5), [0, -sag, 0]));
      items.push({ z: Math.max(a[2], b[2]) + 1, d: () => band(ctx, a, b, mid, Math.max(1.8, Math.min(4.6, 4.2 * 46 / Math.max(L3, 20))) * s) }); }
    else if (q.t === "db") { const c = S(q.at); items.push({ z: c[2] + 1.5, d: () => dumbbell(ctx, q.at, nrm(q.axis), S, cam, s, v.dpr) }); }
    else if (q.t === "plate") { const c = S(q.at); items.push({ z: c[2] + (q.dz || 0), d: () => disc(ctx, q.at, nrm(q.axis), q.r, S, cam, v.dpr, "plate") }); }
    else if (q.t === "box") { items.push(...box(ctx, q, S, cam)); }
  });

  items.sort((x, y) => x.z - y.z).forEach(it => it.d());

  // motion arc
  if (v.arc !== false && f.arc.length) {
    ctx.save(); ctx.setLineDash([5 * s, 5 * s]); ctx.lineCap = "round";
    ctx.shadowColor = "rgba(60,130,255,.9)"; ctx.shadowBlur = 10 * s; ctx.strokeStyle = "#5b9bff"; ctx.lineWidth = 2.4 * s;
    f.arc.forEach(a => { ctx.beginPath(); a.forEach((q, i) => { const r = S(q); i ? ctx.lineTo(r[0], r[1]) : ctx.moveTo(r[0], r[1]); }); ctx.stroke(); });
    ctx.restore();
  }
}

function base(ctx, m6, dpr) { return [m6[0] * dpr, m6[1] * dpr, m6[2] * dpr, m6[3] * dpr, m6[4] * dpr, m6[5] * dpr]; }
function grad(ctx, x0, y0, x1, y1, pal, b) { const g = ctx.createLinearGradient(x0, y0, x1, y1); STOPS.forEach((t, i) => g.addColorStop(t, rgb(pal[i], b))); return g; }
function capsule(ctx, a, b, r1, r2, br, red, Ls) {
  const dx = b[0] - a[0], dy = b[1] - a[1], L = Math.hypot(dx, dy), ang = Math.atan2(dy, dx);
  let nx = -dy / (L || 1), ny = dx / (L || 1); if (L < 0.01) { nx = Ls[0]; ny = Ls[1]; }
  if (nx * Ls[0] + ny * Ls[1] < 0) { nx = -nx; ny = -ny; }
  const R = Math.max(r1, r2), mx = (a[0] + b[0]) / 2, my = (a[1] + b[1]) / 2;
  ctx.beginPath(); ctx.arc(b[0], b[1], r2, ang - Math.PI / 2, ang + Math.PI / 2); ctx.arc(a[0], a[1], r1, ang + Math.PI / 2, ang + Math.PI * 1.5); ctx.closePath();
  ctx.fillStyle = grad(ctx, mx + nx * R, my + ny * R, mx - nx * R, my - ny * R, red ? RED : GREY, br); ctx.fill();
}
function sphere(ctx, c, r, br, red, Ls) {
  const g = ctx.createRadialGradient(c[0] + Ls[0] * r * 0.4, c[1] + Ls[1] * r * 0.4, 0, c[0], c[1], r * 1.05);
  const pal = red ? RED : GREY; g.addColorStop(0, rgb(pal[1], br)); g.addColorStop(0.35, rgb(pal[0], br)); g.addColorStop(0.8, rgb(pal[3], br)); g.addColorStop(1, rgb(pal[4], br));
  ctx.fillStyle = g; ctx.beginPath(); ctx.arc(c[0], c[1], r, 0, 7); ctx.fill();
}
function egg(ctx, c, u, ry, rx, br, Ls, dpr) {
  ctx.save(); ctx.setTransform(...base(ctx, [-u[1] * rx, u[0] * rx, -u[0] * ry, -u[1] * ry, c[0], c[1]], dpr));
  const lx = (Ls[0] * -u[1] + Ls[1] * u[0]), ly = -(Ls[0] * u[0] + Ls[1] * u[1]);
  const g = ctx.createRadialGradient(lx * 0.4, ly * 0.4, 0, 0, 0, 1.05);
  g.addColorStop(0, rgb(GREY[1], br)); g.addColorStop(0.4, rgb(GREY[0], br)); g.addColorStop(0.82, rgb(GREY[3], br)); g.addColorStop(1, rgb(GREY[4], br));
  ctx.fillStyle = g; ctx.beginPath(); ctx.arc(0, 0, 1, 0, 7); ctx.fill(); ctx.restore();
}
function hull(P) {
  const pts = P.map(p => [p[0], p[1]]).sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const cr = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
  const lo = [], up = [];
  for (const p of pts) { while (lo.length > 1 && cr(lo[lo.length - 2], lo[lo.length - 1], p) <= 0) lo.pop(); lo.push(p); }
  for (const p of pts.slice().reverse()) { while (up.length > 1 && cr(up[up.length - 2], up[up.length - 1], p) <= 0) up.pop(); up.push(p); }
  return lo.slice(0, -1).concat(up.slice(0, -1));
}
function torso(ctx, H, w, br, Ls) {
  let cx = 0, cy = 0, rad = 0; H.forEach(p => { cx += p[0]; cy += p[1]; }); cx /= H.length; cy /= H.length;
  H.forEach(p => rad = Math.max(rad, Math.hypot(p[0] - cx, p[1] - cy)));
  const g = ctx.createRadialGradient(cx + Ls[0] * rad * 0.35, cy + Ls[1] * rad * 0.35, 0, cx, cy, rad * 1.15);
  g.addColorStop(0, rgb(GREY[1], br)); g.addColorStop(0.35, rgb(GREY[0], br)); g.addColorStop(0.75, rgb(GREY[2], br * 0.92)); g.addColorStop(1, rgb(GREY[4], br));
  ctx.beginPath(); H.forEach((p, i) => i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1])); ctx.closePath();
  ctx.fillStyle = g; ctx.strokeStyle = g; ctx.lineJoin = "round"; ctx.lineWidth = w; ctx.fill(); ctx.stroke();
}
function patch(ctx, c, p1, p2, alpha, Ls, dpr) {
  ctx.save(); ctx.globalAlpha = alpha;
  ctx.setTransform(...base(ctx, [p1[0] - c[0], p1[1] - c[1], p2[0] - c[0], p2[1] - c[1], c[0], c[1]], dpr));
  const g = ctx.createRadialGradient(-0.25, -0.3, 0, 0, 0, 1);
  g.addColorStop(0, "#ff7d6d"); g.addColorStop(0.4, "#e5372a"); g.addColorStop(0.78, "rgba(176,24,26,.85)"); g.addColorStop(1, "rgba(150,16,20,0)");
  ctx.fillStyle = g; ctx.beginPath(); ctx.arc(0, 0, 1, 0, 7); ctx.fill(); ctx.restore();
}
function bar(ctx, a, b, w, kind) {
  const col = { iron: ["#2a2d33", "#4a4f58"], steel: ["#9aa1ab", "#e8ebef"], cable: ["#8f959e", "#c9cdd3"], pad: ["#1d1f24", "#3a3e46"], post: ["#30343b", "#545a64"] }[kind] || ["#2a2d33", "#4a4f58"];
  ctx.lineCap = "round"; ctx.strokeStyle = col[0]; ctx.lineWidth = w;
  ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.lineTo(b[0], b[1]); ctx.stroke();
  if (w > 2.5) { ctx.strokeStyle = col[1]; ctx.lineWidth = Math.max(1, w * 0.28);
    const dx = b[0] - a[0], dy = b[1] - a[1], L = Math.hypot(dx, dy) || 1, o = w * 0.22, nx = dy / L * o, ny = -dx / L * o;
    ctx.beginPath(); ctx.moveTo(a[0] + nx, a[1] - Math.abs(ny)); ctx.lineTo(b[0] + nx, b[1] - Math.abs(ny)); ctx.stroke(); }
}
function band(ctx, a, b, mid, w) {
  const cx = 2 * mid[0] - (a[0] + b[0]) / 2, cy = 2 * mid[1] - (a[1] + b[1]) / 2;
  ctx.lineCap = "round";
  ctx.strokeStyle = "#d9a400"; ctx.lineWidth = w; ctx.beginPath(); ctx.moveTo(a[0], a[1]); ctx.quadraticCurveTo(cx, cy, b[0], b[1]); ctx.stroke();
  ctx.strokeStyle = "#ffe066"; ctx.lineWidth = w * 0.4; ctx.beginPath(); ctx.moveTo(a[0], a[1] - w * 0.18); ctx.quadraticCurveTo(cx, cy - w * 0.18, b[0], b[1] - w * 0.18); ctx.stroke();
}
function disc(ctx, C, n, r, S, cam, dpr, kind) {
  const e1 = nrm(Math.abs(n[1]) < 0.9 ? crs(n, [0, 1, 0]) : crs(n, [1, 0, 0])), e2 = crs(n, e1);
  const c = S(C), a = S(add(C, mul(e1, r))), b = S(add(C, mul(e2, r)));
  ctx.save(); ctx.setTransform(...base(ctx, [a[0] - c[0], a[1] - c[1], b[0] - c[0], b[1] - c[1], c[0], c[1]], dpr));
  const g = ctx.createRadialGradient(-0.3, -0.35, 0, 0, 0, 1);
  if (kind === "plate") { g.addColorStop(0, "#3a5288"); g.addColorStop(0.55, "#1b2a4d"); g.addColorStop(1, "#0a1122"); }
  else { g.addColorStop(0, "#f1f3f6"); g.addColorStop(1, "#7f8691"); }
  ctx.fillStyle = g; ctx.beginPath(); ctx.arc(0, 0, 1, 0, 7); ctx.fill();
  ctx.lineWidth = 0.08; ctx.strokeStyle = "rgba(150,175,230,.55)"; ctx.stroke(); ctx.restore();
}
function dumbbell(ctx, C, n, S, cam, s, dpr) {
  const ends = [-1, 1].map(k => [add(C, mul(n, 10 * k)), add(C, mul(n, 7 * k))]);
  const a = S(add(C, mul(n, -11))), b = S(add(C, mul(n, 11)));
  const parts = [];
  ends.forEach(([o, i]) => { parts.push({ z: S(o)[2], at: o, r: 6.2 }, { z: S(i)[2], at: i, r: 7.4 }); });
  const facing = dot(n, cam.C);
  parts.sort((x, y) => x.z - y.z);
  bar(ctx, a, b, 2.6 * s, "steel");
  parts.forEach(q => disc(ctx, q.at, facing < 0 ? mul(n, -1) : n, q.r, S, cam, dpr, "plate"));
}
function box(ctx, q, S, cam) {
  const [cx, cy, cz] = q.c3, [hx, hy, hz] = q.sz, out = [];
  const faces = [[[1, 0, 0], hx, [0, 1, 0], hy, [0, 0, 1], hz], [[-1, 0, 0], hx, [0, 1, 0], hy, [0, 0, 1], hz],
    [[0, 1, 0], hy, [1, 0, 0], hx, [0, 0, 1], hz], [[0, -1, 0], hy, [1, 0, 0], hx, [0, 0, 1], hz],
    [[0, 0, 1], hz, [1, 0, 0], hx, [0, 1, 0], hy], [[0, 0, -1], hz, [1, 0, 0], hx, [0, 1, 0], hy]];
  faces.forEach(([n, d, u, du, w, dw]) => {
    if (dot(n, cam.C) <= 0.01) return;
    const c = add(q.c3, mul(n, d));
    const pts = [[-1, -1], [1, -1], [1, 1], [-1, 1]].map(([i, j]) => S(add(c, add(mul(u, i * du), mul(w, j * dw)))));
    const lit = 0.55 + 0.45 * Math.max(0, dot(n, LW)), base = hex(q.col || "#2b2e35");
    out.push({ z: S(q.c3)[2] + (q.dz || 0) + dot(n, cam.C) * 0.01, d: () => {
      ctx.beginPath(); pts.forEach((p, i) => i ? ctx.lineTo(p[0], p[1]) : ctx.moveTo(p[0], p[1])); ctx.closePath();
      ctx.fillStyle = rgb(base, lit * 1.25); ctx.fill(); ctx.strokeStyle = "rgba(255,255,255,.06)"; ctx.lineWidth = 1; ctx.stroke();
    } });
  });
  return out;
}

// ---- Tempos: [seconds, label, from, to, easing] ----
const T = {
  rep: [[2, "Out · 2s", 0, 1], [1, "Hold · 1s", 1, 1], [3, "Back · 3s", 1, 0], [0.8, "Reset", 0, 0]],
  lift: [[1.4, "Pull", 0, 1], [0.6, "Squeeze", 1, 1], [2.2, "Lower slowly", 1, 0], [0.6, "Reset", 0, 0]],
  press: [[1.4, "Press", 0, 1], [0.5, "Lockout", 1, 1], [2.2, "Lower · 2s", 1, 0], [0.5, "Reset", 0, 0]],
  curl: [[1.4, "Curl", 0, 1], [0.5, "Squeeze", 1, 1], [2.2, "Lower · 2s", 1, 0], [0.5, "Reset", 0, 0]],
  fly: [[1.6, "Bring together", 0, 1], [0.6, "Squeeze", 1, 1], [2.2, "Open slowly", 1, 0], [0.5, "Reset", 0, 0]],
  plus: [[1.5, "Push apart", 0, 1], [1, "Hold", 1, 1], [1.8, "Sink", 1, 0], [0.6, "Reset", 0, 0]],
  pushdown: [[1.2, "Press down", 0, 1], [0.6, "Lockout", 1, 1], [2, "Return · 2s", 1, 0], [0.4, "Reset", 0, 0]],
  dip: [[2, "Lower slowly", 0, 1], [0.5, "Pause", 1, 1], [1.3, "Press up", 1, 0], [0.5, "Top", 0, 0]],
  slow: [[2.5, "Ease in", 0, 1], [4, "Hold, breathe", 1, 1], [2.5, "Ease out", 1, 0], [0.8, "Reset", 0, 0]],
  breath: [[2.5, "Drop belly", 0, 1], [1.2, "Breathe in", 1, 1], [2.5, "Round your back", 1, 0], [1.2, "Breathe out", 0, 0]],
  circles: [[5, "Circle forward", 0, 1, "even"], [0.2, "Switch", 1, 1], [5, "Circle back", 1, 0, "even"], [0.2, "Switch", 0, 0]],
  swing: [[1, "Swing back", 0, 1], [0.05, "Smooth", 1, 1], [1, "Swing forward", 1, 0], [0.05, "Smooth", 0, 0]],
  hinge: [[2.2, "Hinge back · 2s", 0, 1], [0.5, "Stretch", 1, 1], [1.4, "Drive hips", 1, 0], [0.6, "Stand tall", 0, 0]],
  lunge: [[1.6, "Step back", 0, 1], [0.5, "Hold", 1, 1], [1.4, "Drive up", 1, 0], [0.5, "Reset", 0, 0]],
  thrust: [[1.2, "Drive up", 0, 1], [1, "Squeeze", 1, 1], [1.6, "Lower", 1, 0], [0.4, "Reset", 0, 0]],
  crunch: [[1.4, "Crunch", 0, 1], [0.6, "Squeeze", 1, 1], [2, "Return", 1, 0], [0.4, "Reset", 0, 0]],
  str: [[2.6, "Ease in", 0.15, 1], [3, "Hold 30s, breathe", 1, 1], [2.6, "Relax", 1, 0.15]],
  hold: [[2.2, "Hold, breathe", 0, 1], [2.2, "Hold, breathe", 1, 0]],
  bal: [[1.5, "Hold 30–45s", 0.5, 1], [3, "Hold 30–45s", 1, 0], [1.5, "Hold 30–45s", 0, 0.5]],
  reach: [[2, "Reach · 2s", 0, 1], [0.5, "Tap", 1, 1], [2, "Return · 2s", 1, 0], [0.5, "Reset", 0, 0]],
  hop: [[0.3, "Hop", 0, 1, "up"], [0.3, "Land", 1, 0, "down"], [0.9, "Stick the landing", 0, 0]],
  k2w: [[2, "Drive knee", 0, 1], [2, "Hold", 1, 1], [2, "Back", 1, 0], [0.6, "Reset", 0, 0]],
  calf: [[1.2, "Rise", 0, 1], [0.8, "Hold", 1, 1], [2.5, "Lower slowly", 1, 0], [0.5, "Reset", 0, 0]]
};
const EASE = { even: x => x, up: x => 1 - (1 - x) * (1 - x), down: x => x * x };
const ease = x => x < 0.5 ? 2 * x * x : 1 - (-2 * x + 2) ** 2 / 2;
function at(ex, sec) {
  const tp = T[ex.tp], cyc = tp.reduce((n, q) => n + q[0], 0), k = Math.floor(sec / cyc);
  let t = sec % cyc;
  for (const q of tp) { if (t <= q[0]) return { p: q[2] + (q[3] - q[2]) * (EASE[q[4]] || ease)(Math.min(1, t / q[0])), label: q[1], k, dir: Math.sign(q[3] - q[2]) }; t -= q[0]; }
  const q = tp[tp.length - 1]; return { p: q[3], label: q[1], k, dir: 0 };
}

// ---- Props helpers ----
const DB = (j, axis) => ({ t: "db", at: j, axis });
const bench = (x0, x1, y, z0, z1) => ({ t: "box", c3: [(x0 + x1) / 2, y - 4, (z0 + z1) / 2], sz: [(x1 - x0) / 2, 4, (z1 - z0) / 2], col: "#25282e" });
const KNEEL = x => two(s => ({ f: ["w", x - 44, 7, -9 * s], pole: { w: [0.3, -1, 0] }, toe: [-1, -0.2, 0] }));   // on hands and knees, hips over x
const post = (x, z, h = 215, w = 6) => ({ t: "line", a: [x, 0, z], b: [x, h, z], w, c: "post" });
const legsStand = two(s => ({ f: ["fl", s * 10, 1], pole: [0, 0, 1] }));

// ---- Exercise library ----
const EX = {
  // Rotator cuff
  er: { name: "External rotation pull-apart", cat: "Shoulder", target: "Rotator cuff, back of the shoulder", tp: "rep", palms: "rot", cam: [145, 30], hl: ["cuff_a", "cuff_b"], arc: ["ha", "hb"],
    cue: "Elbows pinned to your sides at 90°. Rotate your forearms out, slow on the way back.",
    pose: p => { const t = m(-8, 62, p) * D; return { arms: two(s => ({ h: ["sh", s * (3 + 34 * Math.sin(t)), -25, 34 * Math.cos(t)], hold: [0, 1, 0], pole: [s * 0.15, -1, -0.2] })), props: [{ t: "band", a: "ha", b: "hb" }] }; } },
  ir: { name: "Banded internal rotation", cat: "Shoulder", target: "Subscapularis, front of the rotator cuff", tp: "rep", palms: "rot", cam: [18, 18], hl: ["pec_a"], arc: ["ha"],
    cue: "Band anchored at elbow height, stand side-on. Pull your hand in across your belly; only the forearm moves.",
    pose: p => { const t = m(58, -52, p) * D; return { arms: [{ h: ["sh", 3 + 34 * Math.sin(t), -25, 34 * Math.cos(t)], hold: [0, 1, 0], pole: [0.15, -1, -0.2] }, {}],
      props: [post(60, 6, 150), { t: "band", a: [59, 117, 6], b: "ha" }] }; } },
  pa: { name: "Face-height pull-apart", cat: "Shoulder", target: "Rear shoulders and mid-back", tp: "rep", palms: "down", cam: [200, 12], hl: ["rhom", "cuff_a", "cuff_b"], arc: ["ha", "hb"],
    cue: "Arms straight out in front at shoulder height. Pull the band apart into a T, squeezing your shoulder blades back and down.",
    pose: p => { const t = m(6, 82, p) * D; return { arms: two(s => ({ h: ["sh", s * 58 * Math.sin(t), 3, 58 * Math.cos(t)], pole: [0, -1, 0] })), props: [{ t: "band", a: "ha", b: "hb" }] }; } },
  d2: { name: "Diagonal pull (D2)", cat: "Shoulder", target: "Rotator cuff and lower traps", tp: "rep", cam: [26, 8], hl: ["cuff_a", "delt_a"], arc: ["ha"],
    cue: "One hand anchors the band at the opposite hip. The other pulls up and out across your body. Thumb points back at the top.",
    pose: p => ({ arms: [{ h: ["ch", m(-12, 40, p), m(-46, 49, p), m(20, 26, p) + 8 * Math.sin(p * Math.PI)], palm: [m(0, -1, p), 0, m(-1, 0.1, p)], pole: [1, -0.3, -0.4] }, { h: ["pel", -21, 4, 21], palm: [0.6, 0, -1], pole: [0, 0, -1] }],
      props: [{ t: "band", a: "hb", b: "ha" }] }) },
  wy: { name: "W to Y raise", cat: "Shoulder", target: "Lower traps and rotator cuff", tp: "rep", palms: "fwd", cam: [196, 6], hl: ["cuff_a", "cuff_b", "rhom"], arc: ["ha", "hb"],
    cue: "Start with elbows bent at your sides and the band taut. Slide overhead into a Y, keeping outward tension. Ribs down.",
    pose: p => ({ arms: two(s => ({ h: ["sh", s * m(17, 24, p), m(-3, 56.5, p), m(13, 4, p)], pole: [s * m(0.2, 1, p), -1, -0.3] })), props: [{ t: "band", a: "ha", b: "hb" }] }) },
  bp: { name: "Banded overhead press", cat: "Shoulder", target: "Shoulders and rotator cuff", tp: "press", palms: "fwd", cam: [22, 5], hl: ["delt_a", "delt_b"], arc: ["ha", "hb"],
    cue: "Hands at shoulder height, elbows out. Press overhead while keeping the band pulled apart. Shoulders stay away from your ears.",
    pose: p => ({ arms: two(s => ({ h: ["sh", s * m(17, 14, p), m(0, 60, p), m(14, 3, p)], pole: [s * m(0.2, 1, p), -1, m(-0.4, 0.2, p)] })), props: [{ t: "band", a: "ha", b: "hb" }] }) },
  pup: { name: "Push-up plus", cat: "Shoulder", target: "Serratus anterior", tp: "plus", cam: [38, 14], hl: ["serr_a", "serr_b"], arc: [],
    cue: "Top of a push-up, arms locked. Let your chest sink between your shoulder blades, then push the floor away.",
    pose: p => ({ yaw: 90, pel: [-3, m(35, 39, p), 0], chest: [48, m(45, 53, p), 0], scap: m(-0.32, 0.3, p),
      arms: two(s => ({ h: ["w", 50, 0, -18 * s], flat: [0, -1, 0], dir: [1, 0, -0.12 * s], pole: { w: [-1, 0, 0] } })),
      legs: two(s => ({ f: ["w", -96, 7, -9 * s], heel: 1.15, pole: { w: [0, -1, 0] }, toe: [0.25, -1, 0] })) }) },
  // Ankle
  k2w: { name: "Knee-to-wall stretch", cat: "Ankle", target: "Calf and ankle mobility", tp: "k2w", cam: [-35, 10], hl: ["sn_a"], arc: ["ka"],
    cue: "Foot flat, toes a hand-width from the wall. Drive your knee forward to touch the wall without the heel lifting.",
    pose: p => ({ yaw: 90, pel: [m(-6, 10, p), m(92, 84, p), 0], lean: 4,
      arms: two(s => ({ h: ["w", 41, 126, -15 * s], flat: [1, 0, 0], dir: [0, 1, 0], pole: { w: [0, -1, 0] } })),
      legs: [{ f: ["w", 16, 8, -9], pole: { w: [1, 0, 0] } }, { f: ["w", -34, 14, 9], pole: { w: [1, 0, 0] } }],
      props: [{ t: "box", c3: [44, 90, 0], sz: [3, 90, 46], col: "#2c3036" }] }) },
  scr: { name: "Single-leg calf raise", cat: "Ankle", target: "Calf", tp: "calf", cam: [120, 6], hl: ["sn_a"], arc: [],
    cue: "Stand on one leg, fingertips on a wall for balance only. Rise onto the ball of your foot, then lower slowly.",
    pose: p => { const lift = m(0, 10, p); return { yaw: 60, pel: [0, 95 + lift * 0.55, 0],
      arms: [{}, { h: ["w", 33, 126, 39], hold: [0, 1, 0], pole: [0, -1, 0] }],
      legs: [{ f: ["fl", 9, 1, lift], pole: [0, 0, 1] }, { f: ["fl", -9, -12, 28], pole: [0, 0, 1], toe: [0, -0.4, -1] }],
      props: [post(33, 39, 170, 4)] }; } },
  ev: { name: "Banded eversion", cat: "Ankle", target: "Peroneals, outside of the lower leg", tp: "rep", cam: [16, 30], hl: ["sn_a"], arc: ["ta"],
    cue: "Sit with the band around your forefoot, anchored on the inside. Turn the sole outward against the band. Knee stays still.",
    pose: p => { const t = m(-12, 30, p) * D; return { pel: [0, 13, 0], lean: -30, head: [0, -1, 9],
      arms: two(s => ({ h: ["fl", s * 24, -39.5, -8], flat: [0, -1, 0], dir: [0.5 * s, 0, -1], pole: [0, 0, -1] })),
      legs: two(s => ({ f: ["fl", s * 10, 78, 1], pole: [0, 1, 0], toe: s > 0 ? [Math.sin(t), Math.cos(t) * 0.95, 0.3] : [-0.1, 0.95, 0.3] })),
      props: [{ t: "band", a: "ta", b: "tb" }] }; } },
  df: { name: "Banded dorsiflexion", cat: "Ankle", target: "Front of the shin", tp: "rep", cam: [160, 12], hl: ["sn_a"], arc: ["ta"],
    cue: "Sit with your leg straight and the band around the top of your foot, anchored in front. Pull your toes toward your shin.",
    pose: p => { const a = m(20, 96, p) * D; return { yaw: 90, pel: [0, 13, 0], lean: -30, head: [0, -1, 9],
      arms: two(s => ({ h: ["fl", s * 24, -39.5, -8], flat: [0, -1, 0], dir: [-1, 0, -0.5 * s], pole: [0, 0, -1] })),
      legs: two(s => ({ f: ["fl", s * 10, 78, s > 0 ? m(8, 2, p) : 4], pole: [0, 1, 0], toe: s > 0 ? [Math.cos(a), Math.sin(a), 0] : [0.6, 0.8, 0] })),
      props: [{ t: "band", a: "ta", b: [150, 8, -10] }, { t: "line", a: [152, 0, -10], b: [152, 26, -10], w: 6, c: "post" }] }; } },
  bal: { name: "Single-leg balance", cat: "Ankle", target: "Ankle stability", tp: "bal", cam: [25, 6], hl: ["sn_a"], arc: [],
    cue: "Stand on the injured leg with a soft knee. Small wobbles are the point. Progress to eyes closed, then a pillow.",
    pose: p => { const w = p * 2 - 1; return { pel: [w * 2.5, 93, 0], roll: w * 3,
      arms: two(s => ({ h: ["sh", s * 26, -44, 4 + w * 3], pole: [s * 0.3, -1, 0] })),
      legs: [{ f: ["w", 9, 8, 1], pole: [0, 0, 1] }, { f: ["fl", -8, 14, 30], pole: [0, 0, 1], toe: [0, -0.3, 1] }] }; } },
  star: { name: "Star reach", cat: "Ankle", target: "Ankle stability and balance", tp: "reach", cam: [30, 22], hl: ["sn_a", "th_a"], arc: ["fb"],
    cue: "Balance on the injured leg and bend that knee as you reach the other foot out for a light tap: forward, sideways, then behind.",
    pose: (p, k = 0) => { const th = [0, 90, 135][k % 3] * D, R = 50 * p, fw = Math.cos(th) * R, lt = -Math.sin(th) * R;
      return { pel: [3 - lt * 0.12, 93 - 13 * p, -fw * 0.12], lean: fw * 0.05,
        arms: two(s => ({ h: ["sh", s * 30, -38, 6], pole: [s * 0.3, -1, 0] })),
        legs: [{ f: ["w", 10, 8, 0], pole: [0, 0, 1] }, { f: ["fl", -9 + lt, fw, m(4, 0, p)], pole: [0, 0, 1] }] }; } },
  hop: { name: "Single-leg hops", cat: "Ankle", target: "Calf, ankle and landing control", tp: "hop", cam: [30, 6], hl: ["sn_a"], arc: ["pel"],
    cue: "Only once the other ankle exercises are pain-free. Two-leg hops first, then one leg. Land softly and hold for 2 seconds.",
    pose: p => { const y = 86 + 21 * p, ay = Math.max(8, y - 86); return { pel: [0, y, 0],
      arms: two(s => ({ h: ["sh", s * 8, m(-40, -18, p), m(-10, 24, p)], pole: [0, -1, -1] })),
      legs: [{ f: ["w", 9, ay, 0], pole: [0, 0, 1], heel: Math.min(0.95, (ay - 8) * 0.12), air: Math.max(0, ay - 13) }, { f: ["pw", -8, -58, -24], pole: [0, 0, 1], toe: [0, -0.6, -1] }] }; } },
  // Pull
  pu: { name: "Pull-ups", cat: "Pull", target: "Lats and upper back", tp: "lift", cam: [200, 4], hl: ["lat_a", "lat_b"], arc: ["sha", "shb"], grip: true,
    cue: "Shoulder-width or neutral grip. Start each rep by pulling your shoulders down. No kipping or shrugging.",
    pose: p => { const y = m(98.5, 138, p); return { pel: [0, y, -3], lean: m(-4, -10, p),
      arms: two(s => ({ h: ["w", s * 30, 206, 0], pole: [s, -0.6, 0.35] })),
      legs: two(s => ({ f: ["pw", s * 2, -74, -26], pole: [0, 0, 1], toe: [0, -0.6, -1] })),
      props: [{ t: "line", a: [-64, 206, 0], b: [64, 206, 0], w: 4, c: "steel" }, post(-66, 0, 212), post(66, 0, 212)] }; } },
  row: { name: "Single-arm DB row", cat: "Pull", target: "Lats and mid-back", tp: "lift", palms: "in", cam: [205, 18], hl: ["lat_a"], arc: ["ea"],
    cue: "Drive the elbow toward your hip. Don't let the shoulder roll forward at the bottom.",
    pose: p => ({ yaw: 90, lean: 76, pel: [0, 86, 0],
      arms: [{ h: ["shw", m(3, -14, p), m(-54, -13, p), m(0, -5, p)], pole: { w: [-0.6, 1, -0.2] } }, { h: ["w", 52, 46, 16], flat: [0, -1, 0], dir: [1, 0, 0.1], pole: { w: [-1, 0, 0.3] } }],
      legs: [{ f: ["w", 4, 8, -11], pole: { w: [1, 0, 0] } }, { f: ["w", -14, 8, 12], pole: { w: [1, 0, 0] } }],
      props: [DB("ha", [1, 0, 0]), bench(30, 100, 46, 2, 30), { t: "line", a: [36, 0, 16], b: [36, 40, 16], w: 4, c: "iron" }, { t: "line", a: [94, 0, 16], b: [94, 40, 16], w: 4, c: "iron" }] }) },
  lpd: { name: "Lat pulldown", cat: "Pull", target: "Lats", tp: "lift", cam: [200, 6], hl: ["lat_a", "lat_b"], arc: ["ha", "hb"], grip: true,
    cue: "Close or neutral grip, pull to your upper chest. Never behind the neck.",
    pose: p => { const y = m(161.5, 104, p), z = m(5, 13, p); return { pel: [0, 54, 0], lean: m(-4, -14, p),
      arms: two(s => ({ h: ["w", s * 34, y, z], pole: [s, -1, 0.25] })),
      legs: two(s => ({ f: ["fl", s * 13, 44, 0], pole: [0, 0, 1] })),
      props: [{ t: "line", a: [0, 240, -4], b: { mid: ["ha", "hb"] }, w: 1.6, c: "cable" }, { t: "line", a: { j: "ha", o: [22, 0, 0] }, b: { j: "hb", o: [-22, 0, 0] }, w: 4, c: "steel", hold: true },
        bench(-20, 20, 43, -18, 14), { t: "line", a: [0, 0, 0], b: [0, 38, 0], w: 6, c: "post" }, { t: "line", a: [-22, 68, 26], b: [22, 68, 26], w: 9, c: "pad" }] }; } },
  fp: { name: "Rope face pull", cat: "Pull", target: "Rear shoulders and rotator cuff", tp: "lift", palms: "in", cam: [-140, 12], hl: ["cuff_a", "cuff_b", "rhom"], arc: ["ha", "hb"],
    cue: "Pull to your face and finish with hands beside your ears, rotating outward. Pause for a second.",
    pose: p => ({ yaw: 90, pel: [0, 93, 0], lean: -4,
      arms: two(s => ({ h: ["sh", s * m(-11, 9, p), m(6, 19, p), m(46, 6, p)], pole: [s, m(-0.4, 0.2, p), m(0, -0.8, p)], hold: [0, 1, 0] })),
      legs: [{ f: ["fl", 10, 14], pole: [0, 0, 1] }, { f: ["fl", -10, -18], pole: [0, 0, 1] }],
      props: [{ t: "line", a: "ha", b: [108, 156, 0], w: 1.6, c: "cable" }, { t: "line", a: "hb", b: [108, 156, 0], w: 1.6, c: "cable" }, post(112, 0, 220)] }) },
  hc: { name: "Hammer curls", cat: "Pull", target: "Biceps and forearms", tp: "curl", palms: "in", cam: [62, 6], hl: ["ua_a", "ua_b"], arc: ["ha"],
    cue: "Palms facing in, elbows still at your sides. No swinging.",
    pose: p => { const t = m(4, 132, p) * D, ax = { l: [0, Math.sin(t), Math.cos(t)] };
      return { arms: two(s => ({ h: ["sh", s * 10, -22.5 - 34 * Math.cos(t), 34 * Math.sin(t)], pole: [0, -1, -0.6] })), props: [DB("ha", ax), DB("hb", ax)] }; } },
  bc: { name: "Bicep curls", cat: "Pull", target: "Biceps", tp: "curl", palms: "up", cam: [24, 6], hl: ["ua_a", "ua_b"], arc: ["ha", "hb"],
    cue: "Palms up, full range, two seconds on the way down.",
    pose: p => { const t = m(30, 130, p) * D;
      return { arms: two(s => ({ h: ["sh", s * 10, -22.5 - 34 * Math.cos(t), 34 * Math.sin(t)], pole: [0, -1, -0.6] })), props: [DB("ha", { l: [1, 0, 0] }), DB("hb", { l: [1, 0, 0] })] }; } },
  sler: { name: "Side-lying external rotation", cat: "Shoulder", target: "Rotator cuff, back of the shoulder", tp: "rep", cam: [-12, 22], hl: ["cuff_a", "delt_a"], arc: ["ha"],
    cue: "Towel under the elbow, 2–5 lb dumbbell. Rotate the forearm up slowly; stop before the shoulder rolls back.",
    pose: p => { const t = m(-48, 62, p) * D; return { roll: 87, pel: [24, 20, 0],
      arms: [{ h: ["w", -2, 44 + 34 * Math.sin(t), 34 * Math.cos(t)], pole: { w: [1, 0.3, -0.2] } }, { h: ["w", -58, 3, 12], flat: [0, 1, 0], dir: [-0.6, 0, -0.8], pole: { w: [0, 0.35, 1] } }],
      legs: [{ f: ["w", 58, 18, 26], pole: { w: [0, 0, 1] }, toe: [1, -0.1, 0] }, { f: ["w", 60, 9.5, 22], pole: { w: [0, 0, 1] }, toe: [1, -0.1, 0] }],
      props: [DB("ha", [1, 0, 0]), { t: "line", a: [-8, 40, 0], b: [8, 39, 0], w: 6, c: "pad" }] }; } },
  // Stretches
  xb: { name: "Cross-body stretch", cat: "Stretch", target: "Back of the shoulder", tp: "str", cam: [30, 10], hl: ["cuff_a", "delt_a"], arc: [],
    cue: "Pull the arm across your chest at shoulder height. Feel it in the back of the shoulder.",
    pose: p => { const f = m(28, 52, p) * D, e = [-Math.sin(f), 0.06, Math.cos(f)], n = [Math.cos(f), 0, Math.sin(f)];
      return { scap: 0.18, arms: [{ h: ["sha", ...mul(e, 58)], flat: [-n[0], -0.5, -n[2]], dir: null, cup: 0.07, pole: [n[0], -0.8, n[2]] },
        { h: ["sha", ...add(mul(e, 24), mul(n, 5))], grab: 0.12, flat: mul(n, -1), dir: [0.3, 0.95, 0], cup: 0.3, pole: [-0.5, -1, 0.1] }] }; } },
  sl: { name: "Sleeper stretch", cat: "Stretch", target: "Back of the shoulder capsule", tp: "str", cam: [10, 45], hl: ["delt_b"], arc: [],
    cue: "Lie on your side, bottom elbow at 90° in front of you. Gently press the forearm toward the floor. Ease off if it pinches.",
    pose: p => { const t = m(0, 58, p) * D, E = [-25, 5, 24], d = [Math.sin(t), Math.cos(t), 0], n = [Math.cos(t), -Math.sin(t), 0];
      return { roll: 87, pel: [24, 20, 0],
        arms: [{ h: ["w", ...add(add(E, mul(d, 25)), mul(n, -3.5))], flat: n, dir: [0, -0.35, 1], pole: { w: [-0.4, 1, 0.6] } }, { h: ["w", ...add(E, mul(d, 34))], pole: { w: [0, 0, 1] } }],
        legs: [{ f: ["w", 58, 18, 26], pole: { w: [0, 0, 1] }, toe: [1, -0.1, 0] }, { f: ["w", 60, 9.5, 22], pole: { w: [0, 0, 1] }, toe: [1, -0.1, 0] }] }; } },
  dp: { name: "Doorway pec stretch", cat: "Stretch", target: "Chest and front of the shoulder", tp: "str", cam: [55, 12], hl: ["pec_a", "pec_b"], arc: [],
    cue: "Forearms on the door frame, elbows at shoulder height. Step through until the chest opens.",
    pose: p => { const cx = m(22, 40, p); return { yaw: 90, pel: [cx - 2, 93, 0], lean: 6,
      arms: two(s => ({ h: ["w", 35.5, 167, -45 * s], flat: [1, 0, 0], dir: [0, 1, 0], pole: { w: [-0.5, -0.6, -s] } })),
      legs: [{ f: ["w", 56, 8, -9], pole: { w: [1, 0, 0] } }, { f: ["w", 0, 12, 9], pole: { w: [1, 0, 0] } }],
      props: [{ t: "line", a: [39, 0, -46], b: [39, 212, -46], w: 7, c: "post" }, { t: "line", a: [39, 0, 46], b: [39, 212, 46], w: 7, c: "post" }, { t: "line", a: [39, 212, -46], b: [39, 212, 46], w: 7, c: "post" }] }; } },
  lat: { name: "Lat stretch", cat: "Stretch", target: "Lats", tp: "str", cam: [35, 8], hl: ["lat_a", "lat_b"], arc: [],
    cue: "Hold a rack or post at hip height and sit your hips back, letting the side of your back lengthen.",
    pose: p => ({ yaw: 90, pel: [m(12, -10, p), m(92, 74, p), 0], lean: m(42, 72, p),
      arms: two(s => ({ h: ["w", 88, 102 + 5 * s, 0], hold: [0, 1, 0], palm: [0, 0, s], pole: { w: [0, m(-1, 0, p), -s] } })),
      legs: two(s => ({ f: ["w", 30, 8, -10 * s], pole: { w: [1, 0, 0] } })), props: [post(88, 0, 200, 4)] }) },
  // Push
  ibp: { name: "Incline DB press", cat: "Push", target: "Upper chest and front shoulders", tp: "press", palms: "in", cam: [42, 16], hl: ["pec_a", "pec_b"], arc: ["ha", "hb"],
    cue: "Elbows at about 45° from your body, not flared. Lower until the dumbbells reach chest level, then press up and slightly in.",
    pose: p => ({ yaw: 90, pel: [0, 52, 0], lean: -58,
      arms: two(s => ({ h: ["sh", s * m(13, 0, p), m(-8, 4, p), m(10, 56, p)], pole: [s * 0.6, -0.6, -0.6] })),
      legs: two(s => ({ f: ["w", 44, 8, -15 * s], pole: { w: [1, 0.4, 0] } })),
      props: [DB("ha", { l: [0, 1, 0] }), DB("hb", { l: [0, 1, 0] }), { t: "line", a: ["pel", 0, -6, -16], b: ["pel", 0, 72, -16], w: 15, c: "pad", dz: -30, wide: 27, face: { l: [0, 0, 1] } },
        bench(-6, 26, 40, -15, 15), { t: "line", a: [6, 0, 0], b: [6, 34, 0], w: 6, c: "post", dz: -20 }] }) },
  fly: { name: "DB chest fly", cat: "Push", target: "Chest", tp: "fly", palms: "in", cam: [30, 30], hl: ["pec_a", "pec_b"], arc: ["ha", "hb"],
    cue: "Slight bend in the elbows. Open only until your hands reach chest level, not below. Squeeze back together.",
    pose: p => ({ yaw: 90, pel: [24, 54, 0], lean: -90,
      arms: two(s => ({ h: ["sh", s * m(52, -4, p), 2, m(12, 55, p)], pole: [s, -0.2, -0.6] })),
      legs: two(s => ({ f: ["w", 62, 8, -16 * s], pole: { w: [1, 1, 0] } })),
      props: [DB("ha", { l: [0, 1, 0] }), DB("hb", { l: [0, 1, 0] }), bench(-50, 36, 42, -14, 14), { t: "line", a: [0, 0, 0], b: [0, 36, 0], w: 6, c: "post", dz: -20 }] }) },
  cgp: { name: "Close-grip push-up", cat: "Push", target: "Triceps and chest", tp: "press", cam: [35, 14], hl: ["ua_a", "ua_b", "pec_a", "pec_b"], arc: ["ch"],
    cue: "Replaces dips for now. Hands under your shoulders, elbows brushing your sides. Body in one straight line.",
    pose: p => { const cy = m(23, 53, p), Fo = [-80, 17], C = [-80 + Math.sqrt(17400 - (cy - 17) * (cy - 17)), cy], kk = 0.6;
      return { yaw: 90, pel: [Fo[0] + (C[0] - Fo[0]) * kk, Fo[1] + (C[1] - Fo[1]) * kk, 0], chest: [C[0], C[1], 0],
        arms: two(s => ({ h: ["w", 50, 0, -16 * s], flat: [0, -1, 0], dir: [1, 0, 0.12 * s], pole: { w: [-1, 0.4, -s * 0.2] } })),
        legs: two(s => ({ f: ["w", -96, 7, -8 * s], heel: 1.15, pole: { w: [0, -1, 0] }, toe: [0.3, -1, 0] })) }; } },
  sp: { name: "Neutral-grip DB shoulder press", cat: "Push", target: "Shoulders", tp: "press", palms: "in", cam: [28, 6], hl: ["delt_a", "delt_b"], arc: ["ha", "hb"],
    cue: "Seated, palms facing each other, elbows slightly forward. Press straight up without arching your back.",
    pose: p => ({ pel: [0, 54, 0],
      arms: two(s => ({ h: ["sh", s * m(12, 5, p), m(6, 60, p), m(12, 3, p)], pole: [s * m(0.35, 1, p), -1, m(0.5, 0, p)] })),
      legs: two(s => ({ f: ["fl", s * 16, 42, 0], pole: [0, 0, 1] })),
      props: [DB("ha", { l: [0, 0, 1] }), DB("hb", { l: [0, 0, 1] }), { t: "line", a: ["pel", 0, -4, -18], b: ["pel", 0, 60, -18], w: 15, c: "pad", dz: -30, wide: 28, face: { l: [0, 0, 1] } },
        bench(-17, 17, 43, -18, 14), { t: "line", a: [0, 0, 0], b: [0, 38, 0], w: 6, c: "post", dz: -20 }] }) },
  lr: { name: "Lateral raise (scaption)", cat: "Push", target: "Side shoulders and supraspinatus", tp: "press", palms: "side", cam: [25, 8], hl: ["delt_a", "delt_b"], arc: ["ha", "hb"],
    cue: "Raise in line with your shoulder blades, about 30° forward, thumbs up. Stop at shoulder height.",
    pose: p => { const e = m(18, 88, p) * D, a = 30 * D, ax = { l: [0, Math.sin(e), Math.cos(e)] };
      return { arms: two(s => ({ h: ["sh", s * 57 * Math.sin(e) * Math.cos(a), -57 * Math.cos(e), 57 * Math.sin(e) * Math.sin(a)], pole: [s * 0.2, -1, -0.4] })), props: [DB("ha", ax), DB("hb", ax)] }; } },
  tpd: { name: "Tricep pushdown", cat: "Push", target: "Triceps", tp: "pushdown", palms: "down", cam: [40, 8], hl: ["ua_a", "ua_b"], arc: ["ha"],
    cue: "Elbows pinned to your sides. Only the forearms move. Squeeze at the bottom.",
    pose: p => { const t = m(108, 24, p) * D; return { yaw: 90, lean: 10, pel: [0, 93, 0],
      arms: two(s => ({ h: ["sh", s * -3, -23 - 34 * Math.cos(t), 34 * Math.sin(t) + 3], pole: [0, -1, -0.6] })),
      legs: two(s => ({ f: ["fl", s * 10, 4], pole: [0, 0, 1] })),
      props: [{ t: "line", a: [44, 212, 0], b: { mid: ["ha", "hb"] }, w: 1.6, c: "cable" }, { t: "line", a: { j: "ha", o: [0, 0, -6] }, b: { j: "hb", o: [0, 0, 6] }, w: 3, c: "iron", hold: true }, post(50, 0, 225)] }; } },
  // Legs
  rdl: { name: "Romanian deadlift", cat: "Legs", target: "Hamstrings and glutes", tp: "hinge", palms: "back", cam: [40, 6], hl: ["th_a", "th_b", "glute"], arc: ["pel"],
    cue: "Soft knees, push your hips back and keep the bar close to your legs. Stop at mid-shin with a flat back.",
    pose: p => ({ yaw: 90, pel: [m(0, -22, p), m(94, 80, p), 0], lean: m(4, 68, p),
      arms: two(s => ({ h: ["w", m(17, 19, p), m(86, 39, p) + 8 * Math.sin(p * Math.PI), -21 * s], pole: { w: [-1, 0, 0] } })),
      legs: two(s => ({ f: ["w", 8, 8, -11 * s], pole: { w: [1, 0, 0] } })),
      props: [{ t: "line", a: { j: "ha", o: [0, 0, -34] }, b: { j: "hb", o: [0, 0, 34] }, w: 3.4, c: "steel", hold: true },
        { t: "plate", at: { j: "ha", o: [0, 0, -28] }, axis: [0, 0, 1], r: 20 }, { t: "plate", at: { j: "hb", o: [0, 0, 28] }, axis: [0, 0, 1], r: 20 }] }) },
  lc: { name: "Lying leg curl", cat: "Legs", target: "Hamstrings", tp: "curl", cam: [30, 16], hl: ["th_a", "th_b"], arc: ["fa"],
    cue: "Hips pressed into the pad. Curl your heels toward your glutes, lower for two seconds.",
    pose: p => { const t = m(4, 112, p) * D; return { yaw: 90, lean: 90, pel: [-6, 62, 0],
      arms: two(s => ({ h: ["w", 66, 40, -22 * s], hold: [0, 1, 0], palm: [0, 0, s], pole: { w: [-0.4, -0.4, -s] } })),
      legs: two(s => ({ f: ["pw", -39 - 41 * Math.cos(t), 41 * Math.sin(t), -9 * s], pole: { w: [0, -1, 0] }, toe: [-Math.sin(t), -Math.cos(t), 0] })),
      props: [bench(-40, 72, 49, -16, 16), { t: "line", a: { j: "fa", o: [9 * Math.sin(t) + 5 * Math.cos(t), 9 * Math.cos(t) - 5 * Math.sin(t), -6] }, b: { j: "fb", o: [9 * Math.sin(t) + 5 * Math.cos(t), 9 * Math.cos(t) - 5 * Math.sin(t), 6] }, w: 9, c: "pad" }, ...two(s => ({ t: "line", a: [66, 46, -22 * s], b: [66, 32, -22 * s], w: 3, c: "steel" })), { t: "line", a: [66, 45, -22], b: [66, 45, 22], w: 3, c: "iron" }, { t: "line", a: [10, 0, 0], b: [10, 43, 0], w: 6, c: "post", dz: -20 }] }; } },
  rl: { name: "Reverse lunge", cat: "Legs", target: "Quads and glutes", tp: "lunge", palms: "in", cam: [40, 6], hl: ["th_a", "glute"], arc: ["pel"],
    cue: "Step back, lower until both knees are near 90°, front knee over the ankle. Drive through the front heel.",
    pose: p => ({ yaw: 90, pel: [m(4, -26, p), m(95, 52, p), 0], lean: m(2, 8, p),
      arms: two(s => ({ h: ["shw", 2, -55, -11 * s], pole: { w: [-1, 0, 0] } })),
      legs: [{ f: ["w", 14, 8, -10], pole: { w: [1, 0, 0] } }, { f: ["w", m(4, -70, p), m(8, 18, p), 10], pole: { w: [0.3, -1, 0] } }],
      props: [DB("ha", [1, 0, 0]), DB("hb", [1, 0, 0])] }) },
  ht: { name: "Hip thrust", cat: "Legs", target: "Glutes", tp: "thrust", palms: "back", cam: [40, 14], hl: ["glute", "th_a", "th_b"], arc: ["pel"],
    cue: "Upper back on the bench, chin tucked. Drive your hips up until your torso is level, squeeze for a second.",
    pose: p => ({ yaw: 90, pel: [m(2, 10, p), m(22, 58, p), 0], chest: [-42, m(50, 57, p), 0],
      arms: two(s => ({ h: ["pw", 4, 17, -25 * s], hold: [0, 0, 1], pole: { w: [-1, 0.3, -s] } })),
      legs: two(s => ({ f: ["w", 44, 8, -14 * s], pole: { w: [1, 1, 0] } })),
      head: [0, 0, 5], props: [{ t: "line", a: { j: "pel", o: [4, 17, -52] }, b: { j: "pel", o: [4, 17, 52] }, w: 3.4, c: "steel" },
        { t: "plate", at: { j: "pel", o: [4, 17, -42] }, axis: [0, 0, 1], r: 19 }, { t: "plate", at: { j: "pel", o: [4, 17, 42] }, axis: [0, 0, 1], r: 19 },
        { t: "box", c3: [-66, 21, 0], sz: [22, 21, 40], col: "#25282e", dz: -40 }] }) },
  esq: { name: "Heel-elevated goblet squat", cat: "Legs", target: "Quads and glutes", tp: "hinge", palms: "in", cam: [48, 10], hl: ["th_a", "th_b", "glute"], arc: ["pel"],
    pose: p => ({ yaw: 90, pel: [m(0, -15, p), m(95, 48, p), 0], lean: m(2, 24, p),
      arms: two(s => ({ h: ["ch", s * 5, -10, 15], hold: [0, 1, 0], pole: [s * 0.4, -1, 0] })),
      legs: two(s => ({ f: ["w", 0, 13, -13 * s], heel: 0.3, pole: { w: [1, 0.2, -0.3 * s] } })),
      props: [{ t: "db", at: { j: "ch", o: [15, -9, 0] }, axis: [0, 1, 0] },
        { t: "plate", at: [-7, 3, -13], axis: [0, 1, 0], r: 11 }, { t: "plate", at: [-7, 3, 13], axis: [0, 1, 0], r: 11 }] }) },
  lp: { name: "Leg press", cat: "Legs", target: "Quads and glutes", tp: "press", cam: [30, 8], hl: ["th_a", "th_b", "glute"], arc: ["fa"],
    pose: p => { const d = m(50, 77, p), k = 0.7071, fx = -22 + d * k, fy = 36 + d * k, px = fx + 14 * k, py = fy + 14 * k;
      const rail = z => ({ t: "line", a: [-10, 12, z], b: [62, 120, z], w: 4, c: "post" });
      return { yaw: 90, pel: [-22, 36, 0], lean: -42, head: [0, 0, 8],
        arms: two(s => ({ h: ["pw", 2, -2, -23 * s], hold: [1, 0, 0], pole: { w: [-1, 0.4, -0.5 * s] } })),
        legs: two(s => ({ f: ["w", fx, fy, -12 * s], pole: { w: [-0.6, 1, 0] }, toe: [-k, k, 0] })),
        props: [{ t: "line", a: [-34, 27, 0], b: [-10, 27, 0], w: 11, c: "iron" }, { t: "line", a: [-34, 27, 0], b: [-72, 72, 0], w: 11, c: "iron" },
          { t: "line", a: [-30, 0, 0], b: [-30, 24, 0], w: 6, c: "post" }, rail(-32), rail(32),
          { t: "line", a: [px + 24 * k, py - 24 * k, 0], b: [px - 24 * k, py + 24 * k, 0], w: 6, wide: 44, face: [-k, -k, 0], c: "iron" }] }; } },
  cer: { name: "Cable external rotation", cat: "Shoulder", target: "Rotator cuff, back of the shoulder", tp: "rep", palms: "rot", cam: [18, 18], hl: ["cuff_a", "delt_a"], arc: ["ha"],
    pose: p => { const t = m(-42, 52, p) * D; return { arms: [{ h: ["sh", 3 + 34 * Math.sin(t), -25, 34 * Math.cos(t)], hold: [0, 1, 0], pole: [0.15, -1, -0.2] }, {}],
      props: [post(-62, 6, 150), { t: "line", a: [-61, 117, 6], b: "ha", w: 1.6, c: "cable" }] }; } },
  cir: { name: "Cable internal rotation", cat: "Shoulder", target: "Subscapularis, front of the rotator cuff", tp: "rep", palms: "rot", cam: [18, 18], hl: ["pec_a"], arc: ["ha"],
    pose: p => { const t = m(58, -46, p) * D; return { arms: [{ h: ["sh", 3 + 34 * Math.sin(t), -25, 34 * Math.cos(t)], hold: [0, 1, 0], pole: [0.15, -1, -0.2] }, {}],
      props: [post(62, 6, 150), { t: "line", a: [61, 117, 6], b: "ha", w: 1.6, c: "cable" }] }; } },
  sap: { name: "Straight-arm pulldown", cat: "Pull", target: "Lats", tp: "lift", palms: "down", cam: [62, 6], hl: ["lat_a", "lat_b"], arc: ["ha"],
    pose: p => { const t = m(108, 16, p) * D; return { yaw: 90, pel: [0, 92, 0], lean: 14,
      arms: two(s => ({ h: ["sh", s * 3, -55 * Math.cos(t), 55 * Math.sin(t)], hold: [0, 0, 1], pole: [s, 0, -0.3] })),
      props: [{ t: "line", a: "ha", b: "hb", w: 3.4, c: "steel" }, { t: "line", a: "ha", b: [80, 208, 0], w: 1.6, c: "cable" }, { t: "line", a: "hb", b: [80, 208, 0], w: 1.6, c: "cable" }, post(84, 0, 215)] }; } },
  cc: { name: "Cable crunch", cat: "Legs", target: "Abs", tp: "crunch", palms: "in", cam: [40, 8], hl: ["abs"], arc: ["head"],
    cue: "Kneel, rope beside your head. Curl your ribs toward your hips; the hips stay still.",
    pose: p => ({ yaw: 90, pel: [-4, 45, 0], lean: m(8, 52, p), curl: m(4, 32, p),
      arms: two(s => ({ h: ["ch", s * 5, 14, 17], hold: { l: [0, 1, 0.2] }, palm: { l: [-s, 0, -0.8] }, pole: [s * 0.5, -0.8, 0.8] })),
      legs: two(s => ({ f: ["w", -46, 8, -9 * s], pole: { w: [0.2, -1, 0] }, toe: [-1, -0.2, 0] })),
      props: [{ t: "line", a: [88, 206, 0], b: { mid: ["ha", "hb"] }, w: 1.6, c: "cable" }, post(94, 0, 220)] }) },
  pl: { name: "Plank", cat: "Legs", target: "Core", tp: "hold", cam: [30, 14], hl: ["abs"], arc: [],
    cue: "Forearms under your shoulders, body in one line from head to heels. Squeeze glutes, breathe.",
    pose: p => { const C = [46, 31 + p * 1.2, 0], Fo = [-86, 17], kk = 0.6;
      return { yaw: 90, pel: [Fo[0] + (C[0] - Fo[0]) * kk, Fo[1] + (C[1] - Fo[1]) * kk, 0], chest: C,
        arms: two(s => ({ h: ["w", 78, 0, -15 * s], flat: [0, -1, 0], dir: [1, 0, 0], pole: { w: [-0.2, -1, 0] } })),
        legs: two(s => ({ f: ["w", -102, 6, -9 * s], heel: 1.15, pole: { w: [0, -1, 0] }, toe: [0.3, -1, 0] })) }; } },
  // ---- Added for this kit ----
  apu: { name: "Assisted pull-up", cat: "Pull", target: "Lats and upper back", tp: "lift", cam: [205, 6], hl: ["lat_a", "lat_b"], arc: ["sha", "shb"], grip: true,
    pose: p => { const y = m(98.5, 138, p); return { pel: [0, y, -3], lean: m(-3, -8, p),
      arms: two(s => ({ h: ["w", s * 30, 206, 0], pole: [s, -0.6, 0.35] })),
      legs: two(s => ({ f: ["pw", s * 9, -37, -39], pole: [0, -0.6, 1], toe: [0, -0.35, -1] })),
      props: [{ t: "line", a: [-64, 206, 0], b: [64, 206, 0], w: 4, c: "steel" }, post(-66, 0, 212), post(66, 0, 212),
        { t: "box", c3: { j: "ka", o: [-10, -9, -8] }, sz: [20, 3, 14] }, { t: "line", a: { j: "ka", o: [-10, -11, 4] }, b: [0, 62, 46], w: 5, c: "post" }, post(0, 48, 200)] }; } },
  dip: { name: "Assisted dip", cat: "Push", target: "Triceps and chest", tp: "dip", palms: "in", cam: [22, 8], hl: ["ua_a", "ua_b", "pec_a", "pec_b"], arc: ["sha"],
    pose: p => ({ yaw: 90, pel: [m(-1, -11, p), m(111, 87, p), 0], lean: m(5, 22, p),
      arms: two(s => ({ h: ["w", 2, 108, -23 * s], hold: [1, 0, 0], pole: { w: [-1, 0.1, -0.35 * s] } })),
      legs: two(s => ({ f: ["pw", -36, -38, -9 * s], pole: { w: [1, -0.8, 0] }, toe: [-1, -0.3, 0] })),
      props: [...two(s => ({ t: "line", a: [-22, 108, -23 * s], b: [50, 108, -23 * s], w: 4, c: "steel" })), ...two(s => post(50, -23 * s, 150)), { t: "line", a: [50, 150, -23], b: [50, 150, 23], w: 5, c: "post" },
        { t: "box", c3: { j: "ka", o: [-9, -9, 9] }, sz: [14, 3, 20] }, { t: "line", a: { j: "ka", o: [4, -11, 9] }, b: [50, 46, 0], w: 5, c: "post" }, { t: "line", a: [50, 46, -23], b: [50, 46, 23], w: 5, c: "post" }] }) },
  cf: { name: "Cable chest fly", cat: "Push", target: "Chest", tp: "fly", cam: [28, 10], hl: ["pec_a", "pec_b", "delt_a", "delt_b"], arc: ["ha", "hb"],
    pose: p => { const t = m(76, -13, p) * D; return { lean: 8,
      arms: two(s => ({ h: ["sh", s * 54 * Math.sin(t), m(3, 0, p), 54 * Math.cos(t)], hold: [0, 1, 0], palm: [-s * m(0.15, 1, p), 0, m(1, 0.15, p)], pole: [s, -0.5, -1] })),
      legs: [{ f: ["fl", 9, 16], pole: [0, 0, 1] }, { f: ["fl", -9, -16], pole: [0, 0, 1] }],
      props: two(s => ({ t: "line", a: [s * 100, 158, -14], b: s > 0 ? "ha" : "hb", w: 1.6, c: "cable" })).concat(two(s => post(s * 104, -14, 205))) }; } },
  rdd: { name: "Dumbbell Romanian deadlift", cat: "Legs", target: "Hamstrings and glutes", tp: "hinge", palms: "back", cam: [40, 6], hl: ["th_a", "th_b", "glute"], arc: ["pel"],
    pose: p => ({ yaw: 90, pel: [m(0, -22, p), m(94, 80, p), 0], lean: m(4, 68, p),
      arms: two(s => ({ h: ["w", m(17, 21, p), m(86, 42, p) + 8 * Math.sin(p * Math.PI), -19 * s], palm: [-1, 0, 0], pole: { w: [-1, 0, 0] } })),
      legs: two(s => ({ f: ["w", 8, 8, -11 * s], pole: { w: [1, 0, 0] } })),
      props: [DB("ha", [0, 0, 1]), DB("hb", [0, 0, 1])] }) },
  dsp: { name: "Seated dumbbell shoulder press", cat: "Push", target: "Shoulders", tp: "press", palms: "fwd", cam: [28, 6], hl: ["delt_a", "delt_b"], arc: ["ha", "hb"],
    pose: p => ({ pel: [0, 54, 0],
      arms: two(s => ({ h: ["sh", s * m(20, 9, p), m(9, 60, p), m(5, 3, p)], pole: [s * m(0.4, 1, p), -1, m(0.1, 0, p)] })),
      legs: two(s => ({ f: ["fl", s * 16, 42, 0], pole: [0, 0, 1] })),
      props: [DB("ha", { l: [1, 0, 0] }), DB("hb", { l: [1, 0, 0] }), { t: "line", a: ["pel", 0, -4, -18], b: ["pel", 0, 60, -18], w: 15, c: "pad", dz: -30, wide: 28, face: { l: [0, 0, 1] } },
        bench(-17, 17, 43, -18, 14), { t: "line", a: [0, 0, 0], b: [0, 38, 0], w: 6, c: "post", dz: -20 }] }) },
  tpr: { name: "Rope pushdown", cat: "Push", target: "Triceps", tp: "pushdown", palms: "in", cam: [40, 8], hl: ["ua_a", "ua_b"], arc: ["ha"],
    pose: p => { const t = m(108, 36, p) * D, z = m(14, 21, p), up = [m(-0.5, -0.1, p), 1, 0]; return { yaw: 90, lean: 10, pel: [0, 93, 0],
      arms: two(s => ({ h: ["sh", s * (z - 17), -23 - 34 * Math.cos(t), 34 * Math.sin(t) + 3], hold: up, pole: [0, -1, -0.6] })),
      legs: two(s => ({ f: ["fl", s * 10, 4], pole: [0, 0, 1] })),
      props: [{ t: "line", a: [56, 212, 0], b: { j: "ha", o: [m(2, 13, p), 20, z] }, w: 1.6, c: "cable" }, { t: "line", a: { j: "ha", o: [m(2, 13, p), 20, z] }, b: "ha", w: 2.6, c: "iron" }, { t: "line", a: { j: "ha", o: [m(2, 13, p), 20, z] }, b: "hb", w: 2.6, c: "iron" }, post(62, 0, 225)] }; } },
  cr: { name: "Calf raise on a step", cat: "Legs", target: "Calves", tp: "calf", cam: [58, 8], hl: ["sn_a", "sn_b"], arc: [],
    pose: p => { const h = m(-0.32, 0.85, p); return { yaw: 90, pel: [m(-3, 5, p), 107 + m(-3.6, 2.4, p), 0],
      arms: [{ h: ["w", 34, 138, -34], hold: [0, 1, 0], pole: [0, -1, 0] }, {}],
      legs: two(s => ({ f: ["w", 2, 10, -9 * s], heel: h, on: 10, pole: { w: [1, 0, 0] } })),
      props: [{ t: "box", c3: [17, 5, 0], sz: [13, 5, 24] }, post(34, -34, 180, 4)] }; } },
  // ---- Yoga and mobility (Yaz's warm-up flow) ----
  arm: { name: "Arm circles", cat: "Warm-up", target: "Shoulders", tp: "circles", cam: [32, 10], hl: ["delt_a", "delt_b"], arc: ["ha", "hb"],
    pose: p => { const t = p * 720 * D, r = m(7, 17, p); return {
      arms: two(s => ({ h: ["sh", s * 53, 1 - r * Math.cos(t), r * Math.sin(t)], flat: [0, -1, 0], dir: null, cup: 0.12, pole: [0, -0.5, -1] })) }; } },
  cat: { name: "Cat-cow", cat: "Warm-up", target: "Back", tp: "breath", cam: [32, 12], hl: ["rhom", "abs"], arc: [],
    pose: p => ({ yaw: 90, pel: [0, 50, 0], lean: m(102, 88, p), curl: m(34, -28, p), head: [0, m(-5, -5, p), m(15, -13, p)], scap: m(0.25, -0.15, p),
      arms: two(s => ({ h: ["w", 46, 0, -17 * s], flat: [0, -1, 0], dir: [1, 0, 0], pole: { w: [-1, 0, 0] } })), legs: KNEEL(0) }) },
  bird: { name: "Bird dog", cat: "Warm-up", target: "Core and glutes", tp: "slow", cam: [38, 12], hl: ["glute", "abs"], arc: ["hb", "fa"],
    pose: p => { const t = m(0, 92, p) * D, k = KNEEL(0); return { yaw: 90, pel: [0, 50, 0], lean: 88, head: [0, 0, m(0, -4, p)],
      arms: [{ h: ["w", 47, 0, -17], flat: [0, -1, 0], dir: [1, 0, 0], pole: { w: [-1, 0, 0] } },
        { h: ["w", 47 + 55 * Math.sin(t), 51 - m(51, 55, p) * Math.cos(t), 17], flat: [0, -1, 0], dir: [1, 0, 0], pole: { w: [-Math.cos(t), -Math.sin(t), 0.2] } }],
      legs: [{ f: ["w", m(-44, -85, p), m(7, 48, p), -9], pole: { w: [0.3, -1, 0] }, toe: [-1, -0.2, 0] }, k[1]] }; } },
  dog: { name: "Downward dog", cat: "Warm-up", target: "Hamstrings and shoulders", tp: "slow", cam: [28, 10], hl: ["th_a", "th_b", "lat_a", "lat_b"], arc: ["pel"],
    pose: p => ({ yaw: 90, pel: [m(-6, 0, p), m(70, 86, p), 0], lean: m(126, 142, p), head: [0, 0, m(-3, 3, p)],
      arms: two(s => ({ h: ["w", 64, 0, -18 * s], flat: [0, -1, 0], dir: [1, 0, 0], pole: { w: [-0.4, 0, -s] } })),
      legs: two(s => ({ f: ["w", -40, 8, -10 * s], heel: m(0.75, 0.2, p), pole: { w: [1, -0.3, 0] } })) }) },
  child: { name: "Child's pose", cat: "Warm-up", target: "Back and hips", tp: "slow", cam: [35, 14], hl: ["lat_a", "lat_b", "rhom"], arc: ["pel"],
    pose: p => { const t = m(90, 27, p) * D; return { yaw: 90, pel: [30 - 44 * Math.cos(t), 7 + 43 * Math.sin(t), 0], lean: m(88, 90, p), curl: m(0, 14, p), head: [0, -3, m(0, 8, p)],
      arms: two(s => ({ h: ["w", 84, 0, -19 * s], flat: [0, -1, 0], dir: [1, 0, 0], pole: { w: [-1, 0.8, -s * m(0.1, 0.8, p)] } })),
      legs: two(s => ({ f: ["w", -15, 7, -8 * s], pole: { w: [1, -0.4, -0.35 * s] }, toe: [-1, 0, 0] })) }; } },
  puppy: { name: "Puppy pose", cat: "Warm-up", target: "Shoulders and upper back", tp: "slow", cam: [32, 12], hl: ["lat_a", "lat_b", "ua_a", "ua_b"], arc: ["ch"],
    pose: p => ({ yaw: 90, pel: [0, 50, 0], lean: m(88, 119, p), head: [0, 0, m(0, -5, p)],
      arms: two(s => ({ h: ["w", m(54, 95, p), 0, -18 * s], flat: [0, -1, 0], dir: [1, 0, 0], pole: { w: [-1, m(0, 1, p), -0.5 * s] } })), legs: KNEEL(0) }) },
  cobra: { name: "Cobra", cat: "Warm-up", target: "Front of the body, lower back", tp: "slow", cam: [35, 12], hl: ["abs"], arc: ["head"],
    pose: p => ({ yaw: 90, pel: [0, 11, 0], lean: m(88, 58, p), curl: m(0, -29, p), head: [0, 0, m(0, -3, p)],
      arms: two(s => ({ h: ["w", 38, 0, -22 * s], flat: [0, -1, 0], dir: [1, 0, 0], pole: { w: [-1, 0.6, -0.3 * s] } })),
      legs: two(s => ({ f: ["w", -87, 5, -9 * s], pole: { w: [0, -1, 0] }, toe: [-1, -0.15, 0] })) }) },
  chest: { name: "Standing chest opener", cat: "Warm-up", target: "Chest and front of the shoulders", tp: "slow", cam: [84, 8], hl: ["pec_a", "pec_b", "delt_a", "delt_b"], arc: [],
    pose: p => ({ lean: m(0, -7, p), curl: m(0, -8, p), pel: [0, 95, m(0, 4, p)], scap: m(0, -0.25, p), head: [0, 0, m(0, -3, p)],
      arms: two(s => ({ h: ["sh", s * (m(4, -13, p) + 9 * Math.sin(p * Math.PI)), m(-55, -41, p), m(2, -35, p)], flat: [-s, 0, 0], dir: null, cup: m(0.1, 0.45, p), pole: [s * m(0.1, 0.6, p), 0, -1] })) }) },
  tri: { name: "Overhead triceps stretch", cat: "Warm-up", target: "Triceps", tp: "slow", cam: [-38, 8], hl: ["ua_b"], arc: ["hb"],
    pose: p => { const b = Math.sin(p * Math.PI); return { head: [0, 0, m(0, 4, p)],
      arms: [{ h: ["shb", m(37, 6, p), m(-55, 32, p), 3 + 34 * b], flat: [m(-1, 0, p), m(0, -1, p), m(0, -0.2, p)], dir: null, cup: m(0.1, 0.35, p), pole: [1, -0.6, m(-1, 0.3, p)] },
        { h: ["sh", m(2, 9, p), m(63, 3, p), m(4, -16, p)], flat: [m(1, 0, p), 0, m(0, 1, p)], dir: null, cup: 0.1, pole: [-0.1, m(0.2, 1, p), m(1, 0.2, p)] }] }; } },
  swing: { name: "Leg swings", cat: "Warm-up", target: "Hips and hamstrings", tp: "swing", cam: [38, 8], hl: ["th_b", "glute"], arc: ["fb"],
    pose: p => { const t = m(40, -30, p) * D, u = [Math.sin(t), -Math.cos(t)]; return { yaw: 90, lean: m(-3, 7, p), pel: [0, 95, 0],
      arms: [{ h: ["w", 12, 118, -44], hold: [0, 1, 0], pole: { w: [-0.6, -1, 0] } }, { h: ["shw", -4, -53, 12], pole: { w: [-1, 0, 0.3] } }],
      legs: [{ f: ["w", 0, 8, -9], pole: { w: [1, 0, 0] } }, { f: ["w", 81 * u[0], 95 + 81 * u[1], 9], pole: { w: [1, 0.2, 0] }, toe: [Math.cos(t), Math.sin(t) - 0.15, 0] }],
      props: [post(12, -44, 200, 4)] }; } },
  bridge: { name: "Glute bridge", cat: "Warm-up", target: "Glutes", tp: "thrust", cam: [35, 12], hl: ["glute", "th_a", "th_b"], arc: ["pel"],
    pose: p => { const t = m(-1, 31, p) * D; return { yaw: 90, pel: [-46 + 50 * Math.cos(t), 13 + 50 * Math.sin(t), 0], chest: [-46, 13, 0], head: [0, 0, m(1, 11, p)],
      arms: two(s => ({ h: ["w", 6, 0, -27 * s], flat: [0, -1, 0], dir: [1, 0, 0], pole: { w: [0, 0.3, -s] } })),
      legs: two(s => ({ f: ["w", 36, 8, -11 * s], pole: { w: [1, 1, 0] } })) }; } },
  squat: { name: "Deep squat hold", cat: "Warm-up", target: "Hips and thighs", tp: "slow", cam: [42, 8], hl: ["th_a", "th_b", "glute"], arc: ["pel"],
    pose: p => ({ yaw: 90, pel: [m(0, -20, p), m(94, 34, p), 0], lean: m(2, 32, p),
      arms: two(s => ({ h: ["sh", s * m(4, -14, p), m(-55, -13, p), m(3, 27, p) + 8 * Math.sin(p * Math.PI)], flat: [0, 0, s], dir: [Math.sin(p * Math.PI) + 0.2, -Math.cos(p * Math.PI), 0], pole: [s * 0.5, -1, m(-1, 0, p)] })),
      legs: two(s => ({ f: ["w", 0, 8, -15 * s], pole: { w: [1, 0.2, -0.55 * s] } })) }) },
  lunge: { name: "Low lunge", cat: "Warm-up", target: "Front of the hip", tp: "slow", cam: [40, 8], hl: ["th_b", "glute"], arc: ["pel"],
    pose: p => { const t = m(3, 172, p) * D; return { yaw: 90, pel: [m(-4, 16, p), m(50, 45, p), 0], lean: m(2, -5, p), curl: m(0, -5, p),
      arms: two(s => ({ h: ["sh", s * 4, -m(55, 63, p) * Math.cos(t), m(55, 63, p) * Math.sin(t) + 3], flat: [0, 0, s], dir: null, cup: 0.08, pole: [s * 0.4, -Math.sin(t), -Math.cos(t)] })),
      legs: [{ f: ["w", 45, 8, -10], pole: { w: [1, 0.6, 0] } }, { f: ["w", -50, 7, 9], pole: { w: [0.3, -1, 0] }, toe: [-1, -0.2, 0] }] }; } },
  four: { name: "Reclined figure four", cat: "Warm-up", target: "Glutes and hips", tp: "slow", cam: [38, 14], hl: ["glute", "th_b"], arc: [],
    pose: p => { const t = m(94, 134, p) * D, d = [Math.cos(t), Math.sin(t)], n = [-d[1], d[0]], q = m(-8, 24, p) * D, on = (k, o, z) => ["w", d[0] * 44 * k + n[0] * o, 12 + d[1] * 44 * k + n[1] * o, z];
      const kn = [d[0] * 44, 12 + d[1] * 44]; return { yaw: 90, pel: [0, 12, 0], chest: [m(-44, -48, p), m(33, 18, p), 0], head: [0, 0, m(5, 1, p)],
      arms: two(s => ({ h: on(0.36, -9, -9 - 9 * s), flat: [n[0], n[1], 0], dir: [0, 0, s], cup: 0.35, pole: { w: [0, -0.3, -s] } })),
      legs: [{ f: ["w", kn[0] + 43 * Math.cos(q), kn[1] + 43 * Math.sin(q), -9], pole: { w: [n[0], 1, 0] }, toe: [-0.3, 1, 0] },
        { f: on(0.8, 13, -15), pole: { w: [0.4, 0.2, 1] }, toe: [n[0], n[1] + 0.6, 0] }] }; } },
  fold: { name: "Seated forward fold", cat: "Warm-up", target: "Hamstrings and back", tp: "slow", cam: [38, 12], hl: ["th_a", "th_b", "rhom"], arc: ["ch"],
    pose: p => ({ yaw: 90, pel: [0, 12, 0], lean: m(3, 57, p), curl: m(0, 17, p), head: [0, 0, m(0, 6, p)],
      arms: two(s => ({ h: ["w", m(36, 80, p), m(23, 19, p), -11 * s], flat: [0, -1, 0], dir: [1, -0.15, 0], cup: 0.2, pole: { w: [-0.3, m(-0.4, 0.3, p), -s] } })),
      legs: two(s => ({ f: ["w", 84, 10, -9 * s], pole: { w: [0, 1, 0] }, toe: [0.15, 1, 0] })) }) }
};
Object.entries(EX).forEach(([id, e]) => { e.id = id; });

// ---- Yaz's exercise names -> movements ----
const ALIAS = { assistPull: "apu", latPulldown: "lpd", dbRow: "row", facePull: "fp", hammerCurl: "hc", bicepCurl: "bc",
  inclinePress: "ibp", shoulderPress: "dsp", cableFly: "cf", assistDip: "dip", lateralRaise: "lr", pushdown: "tpr",
  rdl: "rdd", hipThrust: "ht", reverseLunge: "rl", legCurl: "lc", calfRaise: "cr", cableCrunch: "cc", lightFacePull: "fp", armPulldown: "sap", cableExtRot: "cer", cableIntRot: "cir", pushUpPlus: "pup", elevatedSquat: "esq", legPress: "lp", plank: "pl", barbellRdl: "rdl",
  armCircles: "arm", catCow: "cat", birdDog: "bird", downDog: "dog", childPose: "child", puppy: "puppy", cobra: "cobra", chestOpener: "chest",
  triceps: "tri", legSwing: "swing", gluteBridge: "bridge", deepSquat: "squat", lowLunge: "lunge", figureFour: "four", forwardFold: "fold" };
const find = id => EX[ALIAS[id] || id];

/* Move.mount(element, "bicepCurl", options) puts the moving athlete inside an element and returns a controller.
   options: labels ["up text", "down text", "hold text"], onPhase(text), playing (true), drag (true), muscle (true),
            arc (true: motion path), background (true: dark studio, false: see-through) */
const live = new Set(), still = matchMedia("(prefers-reduced-motion: reduce)").matches;
const seen = new IntersectionObserver(es => es.forEach(e => { if (e.target._mv) e.target._mv.seen = e.isIntersecting; }));
function mount(el, id, o = {}) {
  const ex = find(id); if (!ex) throw new Error('No movement called "' + id + '". See Move.list().');
  const cv = document.createElement("canvas"); cv.style.cssText = "display:block;width:100%;height:100%;touch-action:pan-y"; el.appendChild(cv);
  const c = { ex, cv, o, g: cv.getContext("2d"), t: 0, spin: 0, W: 0, H: 0, f: null, seen: true, playing: o.playing !== false && !still, dirty: true, text: null };
  cv._mv = c; seen.observe(cv);
  c.ro = new ResizeObserver(() => { const r = cv.getBoundingClientRect(); c.W = r.width; c.H = r.height; c.r = Math.min(2, devicePixelRatio || 1); cv.width = Math.round(c.W * c.r); cv.height = Math.round(c.H * c.r); c.f = null; c.dirty = true; });
  c.ro.observe(cv);
  if (o.drag !== false) {
    let x = null;
    cv.addEventListener("pointerdown", e => { x = e.clientX; c.moved = 0; });
    cv.addEventListener("pointermove", e => { if (x == null) return; const d = e.clientX - x; c.spin += d * 0.45; c.moved += Math.abs(d); x = e.clientX; c.dirty = true; });
    ["pointerup", "pointercancel", "pointerleave"].forEach(t => cv.addEventListener(t, () => { x = null; }));
    cv.addEventListener("click", e => { if (c.moved > 6) e.stopPropagation(); }); // a turn is not a tap
  }
  live.add(c);
  c.gone = () => { live.delete(c); c.ro.disconnect(); seen.unobserve(cv); };
  return { play() { c.playing = true; }, pause() { c.playing = false; }, toggle() { c.playing = !c.playing; return c.playing; }, get playing() { return c.playing; },
    redraw() { c.f = null; c.dirty = true; }, remove() { c.gone(); cv.remove(); } };
}
function paint(c) {
  const { ex, W, H } = c; if (!W || !H) return;
  if (!c.f) c.f = fit(ex, ex.cam[0], ex.cam[1], W, H, Math.max(20, W * 0.07));
  const a = still ? { p: 1, label: "", k: 0 } : at(ex, c.t), L = c.o.labels;
  c.g.setTransform(c.r, 0, 0, c.r, 0, 0); c.g.clearRect(0, 0, W, H);
  draw(c.g, ex, a.p, a.k, { W, H, f: c.f, yaw: ex.cam[0] + c.spin + (still ? 0 : Math.sin(c.t * 0.35) * 7), pitch: ex.cam[1], dpr: c.r, arc: c.o.arc !== false, bg: c.o.background !== false, muscle: c.o.muscle !== false });
  const text = L ? (a.dir > 0 ? L[0] : a.dir < 0 ? L[1] : a.p > 0.5 ? L[2] || L[0] : L[0]) : a.label;
  if (text !== c.text) { c.text = text; if (c.o.onPhase) c.o.onPhase(text); }
  c.dirty = false;
}
let was = 0;
function loop(now) {
  requestAnimationFrame(loop);
  const dt = (now - was) / 1000; if (dt < 0.03) return; was = now;             // 30 frames a second is smooth and spares the battery
  for (const c of live) {
    if (!c.cv.isConnected) { if (c.on) c.gone(); continue; }                 // the page removed it: clean up
    c.on = true; if (!c.seen) continue;
    if (c.playing) c.t += Math.min(dt, 0.1);
    if (c.playing || c.dirty) paint(c);
  }
}
requestAnimationFrame(loop);

const list = () => Object.entries(EX).map(([id, e]) => ({ id, name: e.name, target: e.target, yaz: Object.keys(ALIAS).find(k => ALIAS[k] === id) || null }));
const Move = { mount, list, EX, ALIAS, engine: { solve, draw, fit, at, tempos: T } };
window.Move = Move;

// Load the athlete, then tell the page. If 3D isn't available, a simple mannequin does the same movements instead.
let told = false;
const ready = new Promise(done => {
  const go = three => { if (told) { live.forEach(c => { c.f = null; c.dirty = true; }); return; } told = true; Move.three = three; live.forEach(c => { c.f = null; c.dirty = true; }); done(Move); dispatchEvent(new Event("move-ready")); };
  addEventListener("fig3d-ready", () => { Move.three = true; go(true); });
  setTimeout(() => go(!!window.Fig3D), 12000);
  import("./athlete.js").then(m => { if (!m.supported) go(false); }).catch(() => go(false));
});
Move.ready = ready;
export default Move;
