/* 로봇 셀 안전 사전검토: 계산부 (화면과 무관한 순수 함수)
   - 6축 로봇 순기구학/역기구학, 용접 프로그램 궤적
   - 운전 영역, 정지거리 포함 영역, 최대 도달 영역
   - ISO 13855 안전거리와 점검표 판정
   길이 m, 시간 s. 화면 표시만 mm, ms. */
(function (root, factory) {
  var api = factory();
  if (typeof module === 'object' && module.exports) module.exports = api;
  else root.CellCore = api;
})(typeof self !== 'undefined' ? self : this, function () {
  'use strict';

  var NB = 240;                // 평면 영역을 나타내는 극좌표 구간 수 (1.5도)
  var WALK = 1.6;              // 보행 접근 속도 m/s (ISO 13855)

  // ---------- 로봇 모델 ----------
  var BASE = { d1: 0.45, a1: 0.15, a2: 0.62, a3: 0.12, d4: 0.60, d6: 0.10 };
  BASE.reach = BASE.a1 + BASE.a2 + Math.hypot(BASE.d4, BASE.a3);

  function robotModel(reach, tool) {
    var s = reach / BASE.reach;
    return {
      s: s, reach: reach, tool: tool,
      d1: BASE.d1 * s, a1: BASE.a1 * s, a2: BASE.a2 * s, a3: BASE.a3 * s, d4: BASE.d4 * s, d6: BASE.d6 * s,
      zb: Math.max(0, Math.round((0.76 - BASE.d1 * s) * 100) / 100),   // 받침대 높이: 어깨 축이 작업대 높이쯤 오도록
      rmax: reach + BASE.d6 * s + tool   // 툴 끝이 닿는 최대 수평 반경
    };
  }

  // ---------- 벡터, 회전 ----------
  function rotZ(t) { var c = Math.cos(t), s = Math.sin(t); return [c, -s, 0, s, c, 0, 0, 0, 1]; }
  function rotY(t) { var c = Math.cos(t), s = Math.sin(t); return [c, 0, s, 0, 1, 0, -s, 0, c]; }
  function rotX(t) { var c = Math.cos(t), s = Math.sin(t); return [1, 0, 0, 0, c, -s, 0, s, c]; }
  function mulR(a, b) {
    var o = new Array(9);
    for (var i = 0; i < 3; i++) for (var j = 0; j < 3; j++)
      o[i * 3 + j] = a[i * 3] * b[j] + a[i * 3 + 1] * b[3 + j] + a[i * 3 + 2] * b[6 + j];
    return o;
  }
  function app(r, v) {
    return [r[0] * v[0] + r[1] * v[1] + r[2] * v[2], r[3] * v[0] + r[4] * v[1] + r[5] * v[2], r[6] * v[0] + r[7] * v[1] + r[8] * v[2]];
  }
  function step(T, trans, rot) {
    var p = app(T.r, trans);
    return { r: rot ? mulR(T.r, rot) : T.r, p: [T.p[0] + p[0], T.p[1] + p[1], T.p[2] + p[2]] };
  }
  function norm(v) { var n = Math.hypot(v[0], v[1], v[2]) || 1; return [v[0] / n, v[1] / n, v[2] / n]; }
  function lerp(a, b, t) { return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t, a[2] + (b[2] - a[2]) * t]; }
  function dist(a, b) { return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2]); }
  function clamp(v, lo, hi) { return Math.max(lo, Math.min(hi, v)); }

  // ---------- 순기구학 ----------
  // 좌표: X 전면(개구부 쪽), Y 좌측, Z 위. 툴 축은 플랜지 +X.
  function fk(m, q) {
    var L1 = { r: rotZ(q[0]), p: [0, 0, m.zb] };
    var L2 = step(L1, [m.a1, 0, m.d1], rotY(q[1]));
    var L3 = step(L2, [0, 0, m.a2], rotY(q[2]));
    var L4 = step(L3, [m.d4, 0, m.a3], rotX(q[3]));
    var L5 = step(L4, [0, 0, 0], rotY(q[4]));
    var L6 = step(L5, [m.d6, 0, 0], rotX(q[5]));
    return {
      L1: L1, L2: L2, L3: L3, L4: L4, L5: L5, L6: L6,
      tcp: step(L6, [m.tool, 0, 0], null).p,
      dir: [L6.r[0], L6.r[3], L6.r[6]],
      elbow: step(L3, [0, 0, m.a3], null).p,
      rear: step(L3, [-0.2 * m.s, 0, m.a3], null).p
    };
  }

  // 충돌·거리 계산용 캡슐 (선분 + 반경)
  function capsules(m, f) {
    var s = m.s;
    return [
      [[0, 0, 0], [0, 0, m.zb + m.d1], 0.20 * s],
      [[0, 0, m.zb + m.d1], f.L2.p, 0.15 * s],
      [f.L2.p, f.L3.p, 0.11 * s],
      [f.L3.p, f.elbow, 0.11 * s],
      [f.rear, f.elbow, 0.09 * s],
      [f.elbow, f.L4.p, 0.09 * s],
      [f.L4.p, f.L6.p, 0.07 * s],
      [f.L6.p, f.tcp, 0.03]
    ];
  }

  // ---------- 역기구학 (감쇠 최소제곱, 위치 + 툴 방향) ----------
  var QMIN = [-2.97, -1.2, -1.45, -6.28, -2.18, -6.28];
  var QMAX = [2.97, 2.4, 1.35, 6.28, 2.18, 6.28];

  function solve(A, b) {
    var n = b.length, i, j, k;
    var M = A.map(function (row, r) { return row.concat([b[r]]); });
    for (i = 0; i < n; i++) {
      var piv = i;
      for (j = i + 1; j < n; j++) if (Math.abs(M[j][i]) > Math.abs(M[piv][i])) piv = j;
      var tmp = M[i]; M[i] = M[piv]; M[piv] = tmp;
      var d = M[i][i] || 1e-12;
      for (j = i + 1; j < n; j++) {
        var f = M[j][i] / d;
        if (f !== 0) for (k = i; k <= n; k++) M[j][k] -= f * M[i][k];
      }
    }
    var x = new Array(n);
    for (i = n - 1; i >= 0; i--) {
      var s = M[i][n];
      for (j = i + 1; j < n; j++) s -= M[i][j] * x[j];
      x[i] = s / (M[i][i] || 1e-12);
    }
    return x;
  }

  function ik(m, target, dirT, q0, maxIt) {
    var q = q0.slice(), W = 0.25, h = 1e-6, lam2 = 0.03 * 0.03, err = Infinity;
    function errVec(f) {
      return [target[0] - f.tcp[0], target[1] - f.tcp[1], target[2] - f.tcp[2],
        W * (dirT[0] - f.dir[0]), W * (dirT[1] - f.dir[1]), W * (dirT[2] - f.dir[2])];
    }
    for (var it = 0; it < (maxIt || 40); it++) {
      var f = fk(m, q), e = errVec(f);
      err = Math.hypot(e[0], e[1], e[2]);
      var J = [[], [], [], [], [], []], j, r, c;
      for (j = 0; j < 6; j++) {
        var qq = q.slice(); qq[j] += h;
        var g = fk(m, qq);
        J[0][j] = (g.tcp[0] - f.tcp[0]) / h; J[1][j] = (g.tcp[1] - f.tcp[1]) / h; J[2][j] = (g.tcp[2] - f.tcp[2]) / h;
        J[3][j] = W * (g.dir[0] - f.dir[0]) / h; J[4][j] = W * (g.dir[1] - f.dir[1]) / h; J[5][j] = W * (g.dir[2] - f.dir[2]) / h;
      }
      var A = [];
      for (r = 0; r < 6; r++) {
        A[r] = [];
        for (c = 0; c < 6; c++) {
          var sum = 0;
          for (j = 0; j < 6; j++) sum += J[r][j] * J[c][j];
          A[r][c] = sum + (r === c ? lam2 : 0);
        }
      }
      // 주 작업: 위치와 툴 방향. 남는 자유도(손목 회전)는 0 근처로 당겨 특이점 근처 헛돌기를 막는다.
      var y = solve(A, e), z = [0, 0, 0, -0.5 * q[3], 0, -0.5 * q[5]], Jz = [0, 0, 0, 0, 0, 0];
      for (r = 0; r < 6; r++) for (j = 0; j < 6; j++) Jz[r] += J[r][j] * z[j];
      var A2 = A.map(function (row, ri) { return row.map(function (v, ci) { return ri === ci ? v - lam2 + 1e-9 : v; }); });
      var y2 = solve(A2, Jz), dq = [0, 0, 0, 0, 0, 0], mx = 0;
      for (j = 0; j < 6; j++) {
        var main = 0, back = 0;
        for (r = 0; r < 6; r++) { main += J[r][j] * y[r]; back += J[r][j] * y2[r]; }
        dq[j] = main + (z[j] - back);
        mx = Math.max(mx, Math.abs(dq[j]));
      }
      var sc = mx > 0.25 ? 0.25 / mx : 1;
      for (j = 0; j < 6; j++) q[j] = clamp(q[j] + dq[j] * sc, QMIN[j], QMAX[j]);
      if (mx < 1e-6) break;
    }
    var fe = fk(m, q);
    err = dist(fe.tcp, target);
    return { q: q, err: err };
  }

  // ---------- 용접 프로그램 ----------
  // 겹치기 용접 2줄 + 노즐 청소. 로봇 크기에 비례해 배치하고, 작업 높이는 어깨 축 높이에 맞춘다.
  function layout(m) {
    var s = m.s, th = Math.max(0.75, Math.round((m.zb + m.d1 - 0.025) * 100) / 100);
    return {
      table: { cx: 0.80 * s, cy: 0, dx: 0.70 * s, dy: 1.20 * s, h: th },
      seamX: 0.80 * s, seamHalf: 0.30 * s, seamZ: th + 0.025, seamOff: 0.03,
      cleaner: { x: 0.30 * s, y: -0.75 * s, h: 0.70 },
      tableFront: 0.80 * s + 0.35 * s
    };
  }

  function buildProgram(m, P) {
    var L = layout(m), s = m.s;
    var X = L.seamX, Y = L.seamHalf, Z = L.seamZ, c = L.cleaner, o = L.seamOff;
    // 토치는 거의 수직으로 세운다. 팔뚝 방향과 나란해지는 손목 특이점을 피하기 위해서다.
    var dA = norm([0.05, 0, -1]), dB = norm([-0.3, 0, -0.954]), dn = [0, 0, -1], dH = norm([0.5, 0, -0.87]);
    var home = [0.65 * s, 0, L.table.h + 0.35 * s];
    var vAir = P.vmax / 1.5, vNear = Math.min(0.25, vAir), vWeld = 0.08;
    return [
      { p: home, d: dH, v: 0, tag: 'move' },
      { p: [X - o, -Y, Z + 0.12], d: dA, v: vAir, tag: 'move', ptp: true },
      { p: [X - o, -Y, Z], d: dA, v: vNear, tag: 'move' },
      { p: [X - o, Y, Z], d: dA, v: vWeld, tag: 'weld', seam: 0 },
      { p: [X - o, Y, Z + 0.15], d: dA, v: vNear, tag: 'move' },
      { p: [X + o, Y, Z + 0.15], d: dB, v: vNear, tag: 'move' },
      { p: [X + o, Y, Z], d: dB, v: vNear, tag: 'move' },
      { p: [X + o, -Y, Z], d: dB, v: vWeld, tag: 'weld', seam: 1 },
      { p: [X + o, -Y, Z + 0.15], d: dB, v: vNear, tag: 'move' },
      { p: home, d: dH, v: vAir, tag: 'move', ptp: true, home: true },
      { p: [c.x, c.y, c.h + 0.17], d: dn, v: vAir, tag: 'move', ptp: true },
      { p: [c.x, c.y, c.h + 0.02], d: dn, v: vNear, tag: 'clean' },
      { p: [c.x, c.y, c.h + 0.02], d: dn, v: 0, dwell: 1.0, tag: 'clean' },
      { p: [c.x, c.y, c.h + 0.17], d: dn, v: vNear, tag: 'move' },
      { p: home, d: dH, v: vAir, tag: 'move', ptp: true, home: true }
    ];
  }

  function nlerp(a, b, t) { return norm(lerp(a, b, t)); }

  function sampleProgram(m, prog, P) {
    var dt = 0.02, S = [], worstErr = 0;
    var q = ik(m, prog[0].p, prog[0].d, [0, 0.2, 0.2, 0, 0.9, 0], 400).q;
    var qHome = q.slice();
    S.push({ q: q.slice(), tag: 'move', seam: -1, u: 0 });

    function runSegment(a, b, qStart, qEnd, D) {
      var n = Math.max(2, Math.round(D / dt)), out = [], qc = qStart.slice(), peak = 0, prev = fk(m, qStart).tcp;
      for (var k = 1; k <= n; k++) {
        var u = k / n, e = b.tag === 'weld' ? u : u * u * (3 - 2 * u);
        if (qEnd) qc = qStart.map(function (v, j) { return v + (qEnd[j] - v) * e; });
        else {
          var r = ik(m, lerp(a.p, b.p, e), nlerp(a.d, b.d, e), qc, 12);
          qc = r.q; worstErr = Math.max(worstErr, r.err);
        }
        var tcp = fk(m, qc).tcp;
        peak = Math.max(peak, dist(tcp, prev) / dt); prev = tcp;
        out.push({ q: qc.slice(), tag: b.tag, seam: b.seam === undefined ? -1 : b.seam, u: u });
      }
      return { out: out, peak: peak, q: qc };
    }

    for (var i = 1; i < prog.length; i++) {
      var a = prog[i - 1], b = prog[i];
      var Lc = dist(a.p, b.p), ang = Math.acos(clamp(a.d[0] * b.d[0] + a.d[1] * b.d[1] + a.d[2] * b.d[2], -1, 1));
      var D = b.dwell || Math.max(b.v > 0 ? Lc / b.v : 0, ang / 1.2, 0.3);
      var qEnd = null;
      if (b.ptp) {
        if (b.home) qEnd = qHome;
        else { var r0 = ik(m, b.p, b.d, q, 400); qEnd = r0.q; worstErr = Math.max(worstErr, r0.err); }
      }
      var seg = runSegment(a, b, q, qEnd, D);
      // 축 이동(PTP)은 툴 끝 최고 속도가 설정한 최대 속도와 같아지도록 시간을 맞춘다.
      if (b.ptp && seg.peak > 1e-6) seg = runSegment(a, b, q, qEnd, Math.max(0.3, D * seg.peak / P.vmax));
      for (var k = 0; k < seg.out.length; k++) S.push(seg.out[k]);
      q = seg.q;
    }
    return { dt: dt, samples: S, ikError: worstErr };
  }

  // ---------- 평면 영역 (극좌표 최대 반경) ----------
  function addPoint(h, x, y, r) {
    var rho = Math.hypot(x, y);
    if (rho < 1e-6) return;
    var a = Math.atan2(y, x), half = Math.min(0.6, Math.asin(Math.min(1, r / rho)));
    var k0 = Math.floor((a - half + Math.PI) / (2 * Math.PI) * NB), k1 = Math.floor((a + half + Math.PI) / (2 * Math.PI) * NB);
    var ext = rho + r;
    for (var k = k0; k <= k1; k++) {
      var idx = ((k % NB) + NB) % NB;
      if (h[idx] < ext) h[idx] = ext;
    }
  }
  function binAngle(k) { return -Math.PI + (k + 0.5) * 2 * Math.PI / NB; }

  function extents(h) {
    var e = { front: 0, back: 0, left: 0, right: 0 };
    for (var k = 0; k < NB; k++) {
      var t = binAngle(k), x = h[k] * Math.cos(t), y = h[k] * Math.sin(t);
      if (x > e.front) e.front = x;
      if (-x > e.back) e.back = -x;
      if (y > e.left) e.left = y;
      if (-y > e.right) e.right = -y;
    }
    return e;
  }

  // 개구부(전면 x = front, |y| <= half)에서 영역까지의 최단 거리
  function openingDistance(h, front, half) {
    var best = Infinity, at = [0, 0];
    for (var k = 0; k < NB; k++) {
      var t = binAngle(k), x = h[k] * Math.cos(t), y = h[k] * Math.sin(t);
      var dx = front - x, dy = Math.max(0, Math.abs(y) - half);
      var d = dx <= 0 && dy === 0 ? dx : Math.hypot(dx, dy);   // 음수: 영역이 출입구 밖으로 나옴
      if (d < best) { best = d; at = [x, y]; }
    }
    return { d: best, at: at };
  }

  var trajCache = new Map();   // 최근 궤적 몇 개를 기억해 둔다

  function trajectory(P) {
    var key = [P.reach, P.tool, P.vmax].join('|');
    if (trajCache.has(key)) return trajCache.get(key);
    var m = robotModel(P.reach, P.tool), prog = buildProgram(m, P), tr = sampleProgram(m, prog, P);
    var S = tr.samples, n = S.length, i, c, k;
    for (i = 0; i < n; i++) {
      var f = fk(m, S[i].q), caps = capsules(m, f), pts = [];
      for (c = 0; c < caps.length; c++) for (k = 0; k <= 3; k++) {
        var p = lerp(caps[c][0], caps[c][1], k / 3);
        pts.push([p[0], p[1], p[2], caps[c][2]]);
      }
      S[i].pts = pts; S[i].tcp = f.tcp;
    }
    var peak = 0;
    for (i = 0; i < n; i++) {
      var a = S[Math.max(0, i - 1)].tcp, b = S[Math.min(n - 1, i + 1)].tcp;
      S[i].speed = dist(a, b) / (tr.dt * (Math.min(n - 1, i + 1) - Math.max(0, i - 1)));
      if (S[i].speed > peak) peak = S[i].speed;
    }
    var out = { m: m, prog: prog, dt: tr.dt, samples: S, cycle: n * tr.dt, peak: peak, ikError: tr.ikError };
    if (trajCache.size >= 6) trajCache.delete(trajCache.keys().next().value);
    trajCache.set(key, out);
    return out;
  }

  // ---------- ISO 13855 안전거리 ----------
  // T: 전체 정지 시간(s). 결과 S, C는 mm, K는 mm/s.
  function iso13855(guard, res, T) {
    var K, C, S;
    if (guard === 'curtain') {
      if (res === 'body') { K = 1600; C = 850; S = K * T + C; }
      else {
        C = Math.max(0, 8 * (res - 14)); K = 2000; S = K * T + C;
        if (S > 500) { K = 1600; S = Math.max(500, K * T + C); }
        S = Math.max(100, S);
      }
    } else { K = 1600; C = 0; S = K * T; }
    return { K: K, C: C, S: S, T: T };
  }

  // ---------- 분석 ----------
  function analyze(P) {
    var tr = trajectory(P), m = tr.m, S = tr.samples, n = S.length, L = layout(m);
    var op = new Float64Array(NB).fill(0.2 * m.s), rs = new Float64Array(NB).fill(0.2 * m.s);
    var i, j;
    for (i = 0; i < n; i++) {
      var pts = S[i].pts;
      for (j = 0; j < pts.length; j++) addPoint(op, pts[j][0], pts[j][1], pts[j][3]);
      if (i === 0 || i === n - 1) continue;
      var A = S[i - 1].pts, B = S[i + 1].pts, vel = [], vmaxPt = 0;
      for (j = 0; j < pts.length; j++) {
        var v = [(B[j][0] - A[j][0]) / (2 * tr.dt), (B[j][1] - A[j][1]) / (2 * tr.dt)];
        vel.push(v); vmaxPt = Math.max(vmaxPt, Math.hypot(v[0], v[1]));
      }
      // 반응 시간 동안은 그대로 움직이고, 그 뒤 등감속으로 멈춘다고 본다.
      var tAhead = P.tResp + P.tStop * Math.min(1, vmaxPt / P.vmax) / 2;
      for (j = 0; j < pts.length; j++) {
        addPoint(rs, pts[j][0] + vel[j][0] * tAhead * 0.5, pts[j][1] + vel[j][1] * tAhead * 0.5, pts[j][3]);
        addPoint(rs, pts[j][0] + vel[j][0] * tAhead, pts[j][1] + vel[j][1] * tAhead, pts[j][3]);
      }
    }
    for (i = 0; i < NB; i++) if (rs[i] < op[i]) rs[i] = op[i];
    var mx = new Float64Array(NB).fill(m.rmax);
    var hz = P.limit ? rs : mx;                       // 판정에 쓰는 위험 영역
    var ext = extents(hz);
    var clear = { front: P.front - ext.front, back: P.back - ext.back, left: P.left - ext.left, right: P.right - ext.right };
    var half = openHalf(P);
    var od = openingDistance(hz, P.front, half);
    var T = P.tResp + P.tStop;
    var iso = P.guard === 'curtain' || P.guard === 'door' ? iso13855(P.guard, P.res, T) : null;
    var G = {
      m: m, layout: L, traj: tr, op: op, rs: rs, mx: mx, hz: hz, ext: ext, clear: clear,
      openHalf: half, dOpen: od.d, openAt: od.at, T: T, iso: iso, extOp: extents(op), extRs: extents(rs)
    };
    G.checks = evaluate(P, G);
    G.verdict = G.checks.some(function (c) { return c.status === 'fail'; }) ? 'fail'
      : G.checks.some(function (c) { return c.status === 'warn'; }) ? 'warn' : 'pass';
    return G;
  }

  function openHalf(P) { return Math.max(0.3, Math.min(P.openW / 2, Math.min(P.left, P.right) - 0.1)); }

  // ---------- 표시 형식 ----------
  function mm(v) { return (Math.round(v * 100) * 10).toLocaleString('ko-KR'); }      // m → 10 mm 단위
  function mmRaw(v) { return Math.round(v).toLocaleString('ko-KR'); }
  function mm1(v) { return Math.floor(v * 1000 + 1e-6).toLocaleString('ko-KR'); }                // m → 1 mm 단위 내림
  function up50(v) { return Math.ceil(v * 20 - 1e-9) / 20; }                         // 50 mm 단위 올림

  var SIDE = { front: '전면', back: '후면', left: '좌측', right: '우측' };
  var SOURCE = { guess: '추정값', manual: '제조사 자료', measured: '실측값' };

  // ---------- 점검표 ----------
  function evaluate(P, G) {
    var out = [], m = G.m;

    // 1. 울타리 높이
    out.push({
      id: 'height', title: '울타리 높이', val: mm(P.height) + ' mm', need: '1,800 mm 이상',
      status: P.height < 1.4 ? 'fail' : P.height < 1.8 ? 'warn' : 'pass',
      why: P.height < 1.4
        ? '쉽게 넘거나 위로 손을 뻗을 수 있는 높이입니다. ISO 10218-2는 최소 1,400 mm, 산업안전보건기준에 관한 규칙 제223조는 1.8 m 이상을 요구합니다.'
        : P.height < 1.8
          ? 'ISO 10218-2의 최소 1,400 mm는 넘지만 국내 규칙 제223조는 1.8 m 이상이 원칙입니다. 낮추려면 가동 범위상 위험이 없다는 근거가 있어야 합니다.'
          : '산업안전보건기준에 관한 규칙 제223조의 1.8 m 기준을 만족합니다.',
      fixes: P.height < 1.8 ? [{ label: '1,800 mm로 높이기', patch: { height: 1.8 } }] : []
    });

    // 2. 하단 틈
    out.push({
      id: 'gap', title: '울타리 하단 틈', val: mm(P.gap) + ' mm', need: '180 mm 이하',
      status: P.gap > 0.18 + 1e-9 ? 'fail' : 'pass',
      why: P.gap > 0.18 + 1e-9
        ? '바닥 틈으로 몸이나 팔이 들어갈 수 있습니다. ISO 10218-2는 울타리 하단을 바닥에서 180 mm 이하로 두도록 합니다.'
        : '바닥 틈이 180 mm 이하라 아래로 들어갈 수 없습니다.',
      fixes: P.gap > 0.18 + 1e-9 ? [{ label: '150 mm로 줄이기', patch: { gap: 0.15 } }] : []
    });

    // 3. 울타리와 위험 영역 사이 여유
    var sides = ['front', 'back', 'left', 'right'], worst = 'back';
    sides.forEach(function (k) { if (G.clear[k] < G.clear[worst]) worst = k; });
    var c = G.clear[worst], widen = {}, need = false;
    sides.forEach(function (k) {
      if (G.clear[k] < 0.5 - 1e-9) { widen[k] = up50(G.ext[k] + 0.5); need = true; }
    });
    var fixes3 = [];
    if (!P.limit && c < 0.5) fixes3.push({ label: '안전 등급 축·영역 제한 설정하기', patch: { limit: true } });
    if (need) fixes3.push({ label: P.limit ? '부족한 면을 여유 500 mm까지 넓히기' : '울타리를 최대 도달 영역 밖으로 넓히기', patch: widen });
    out.push({
      id: 'clear', title: '울타리와 로봇 사이 여유',
      val: SIDE[worst] + ' ' + (c < 0 ? '−' : '') + mm(Math.abs(c)) + ' mm', need: '500 mm 이상',
      status: c < -1e-9 ? 'fail' : c < 0.5 - 1e-9 ? 'warn' : 'pass',
      why: c < -1e-9
        ? (P.limit
          ? '프로그램 운전 영역에 정지 거리를 더하면 ' + SIDE[worst] + ' 울타리를 넘습니다. 급정지 때 로봇이 울타리에 부딪힙니다.'
          : '축·영역 제한이 없으면 로봇이 닿을 수 있는 최대 영역(반경 ' + mm(m.rmax) + ' mm) 전체가 위험 영역입니다. 프로그램 오류나 오조작 때 로봇이 울타리를 치거나 울타리 밖 사람에게 닿을 수 있습니다.')
        : c < 0.5 - 1e-9
          ? '교시나 정비로 셀 안에 들어간 사람이 로봇과 울타리 사이에 낄 수 있습니다. ISO 10218-2는 움직이는 로봇과 고정물 사이에 500 mm 이상을 요구합니다.'
          : '모든 면에서 500 mm 이상 떨어져 있습니다. 가장 좁은 곳은 ' + SIDE[worst] + ' ' + mm(c) + ' mm입니다.',
      fixes: fixes3
    });

    // 4. 개구부 방호
    var d = G.dOpen, o = { id: 'opening', title: '출입구 방호', fixes: [] };
    if (P.guard === 'none') {
      o.val = '방호장치 없음'; o.need = '감응형 방호장치 또는 인터록 도어'; o.status = 'fail';
      o.why = '운전 중인 로봇 앞으로 바로 걸어 들어갈 수 있습니다. 규칙 제223조는 울타리를 칠 수 없는 구간에 안전매트나 광전자식 방호장치 같은 감응형 방호장치를 두도록 합니다.';
      o.fixes.push({ label: '라이트커튼 설치 (분해능 30 mm)', patch: { guard: 'curtain', res: 30 } });
    } else if (P.guard === 'lockdoor') {
      o.val = '잠금형 인터록 도어'; o.need = '정지 후 잠금 해제'; o.status = 'pass';
      o.why = '로봇이 완전히 멈춘 뒤에만 문이 열리므로 안전거리 계산이 필요 없습니다. 잠금 해제 지연이 전체 정지 시간 ' + mmRaw(G.T * 1000) + ' ms보다 길게 설정됐는지 확인하세요.';
    } else {
      var iso = G.iso, Sm = iso.S / 1000, ok = d >= Sm - 1e-9;
      o.val = d < 0 ? '위험 영역이 출입구 밖까지 나옴' : '실제 ' + mm1(d) + ' mm';
      o.need = 'S = ' + mmRaw(Math.ceil(iso.S)) + ' mm 이상';
      o.status = ok ? 'pass' : 'fail';
      var formula = 'ISO 13855: S = K × T + C = ' + mmRaw(iso.K) + ' mm/s × ' + G.T.toFixed(2) + ' s + ' + mmRaw(iso.C) + ' mm. T는 감지·제어 응답 ' + mmRaw(P.tResp * 1000) + ' ms와 로봇 정지 ' + mmRaw(P.tStop * 1000) + ' ms의 합입니다.';
      o.why = (P.guard === 'door' ? '잠금 없는 인터록 도어는 문을 연 뒤에도 로봇이 멈출 때까지 움직입니다. ' : '') + formula +
        (ok ? ' 로봇이 멈춘 뒤에야 손이 위험 영역에 닿습니다.' : ' 지금 위치에서는 로봇이 멈추기 전에 손이 위험 영역에 닿습니다.');
      if (!ok) {
        o.fixes.push({ label: '전면 울타리를 ' + mm(up50(P.front + (Sm - d))) + ' mm로 옮기기', patch: { front: up50(P.front + (Sm - d)) } });
        if (P.guard === 'door') o.fixes.push({ label: '잠금형 인터록으로 바꾸기', patch: { guard: 'lockdoor' } });
      }
    }
    out.push(o);

    // 5. 재기동 방지
    if (P.guard !== 'none') {
      out.push({
        id: 'reset', title: '재기동 방지', val: P.resetOutside ? '셀 밖 수동 리셋' : '수동 리셋 없음', need: '셀 밖, 내부가 보이는 위치',
        status: P.resetOutside ? 'pass' : 'warn',
        why: P.resetOutside
          ? '방호장치가 복구돼도 셀 밖에서 사람이 직접 리셋해야만 다시 움직입니다.'
          : (P.guard === 'curtain'
            ? '라이트커튼은 지나가는 순간만 감지합니다. 안에 사람이 남아 있어도 빔이 복구되면 로봇이 다시 움직일 수 있습니다. '
            : '문이 닫히는 것만으로 로봇이 다시 움직이면 안에 남은 사람이 위험합니다. ') + '셀 안이 다 보이는 바깥 위치에 수동 리셋 버튼을 두세요.',
        fixes: P.resetOutside ? [] : [{ label: '셀 밖 수동 리셋 추가', patch: { resetOutside: true } }]
      });
    }

    // 6. 정지 시간의 근거
    out.push({
      id: 'tsource', title: '정지 시간의 근거', val: SOURCE[P.tSource] + ' ' + mmRaw(P.tStop * 1000) + ' ms', need: '제조사 자료 또는 실측',
      status: P.tSource === 'guess' ? 'warn' : 'pass',
      why: P.tSource === 'guess'
        ? '안전거리는 정지 시간에 비례합니다. 지금 값은 추정이라 위 계산을 그대로 믿을 수 없습니다. 로봇 매뉴얼의 정지 시간·거리 자료(ISO 10218-1 부속서 B)나 정지 성능 측정값을 넣으세요.'
        : '하중, 속도, 팔 뻗음이 가장 불리한 조건의 값인지 확인하세요.',
      fixes: []
    });
    return out;
  }

  // 모든 자동 보완을 적용한 셀
  function improved(P0) {
    var P = Object.assign({}, P0, { limit: true, guard: 'curtain', res: 30, height: 1.8, gap: 0.15, resetOutside: true, tSource: 'manual' });
    for (var pass = 0; pass < 3; pass++) {
      var G = analyze(P), changed = false;
      G.checks.forEach(function (c) {
        if ((c.id === 'clear' || c.id === 'opening') && c.status !== 'pass' && c.fixes.length) {
          Object.assign(P, c.fixes[c.fixes.length - 1].patch); changed = true;
        }
      });
      if (!changed) break;
    }
    return P;
  }

  return {
    NB: NB, WALK: WALK, robotModel: robotModel, fk: fk, ik: ik, capsules: capsules, layout: layout,
    trajectory: trajectory, analyze: analyze, iso13855: iso13855, improved: improved, binAngle: binAngle,
    openHalf: openHalf, mm: mm, mm1: mm1, mmRaw: mmRaw, SIDE: SIDE
  };
});
