/* 로봇 셀 안전 사전검토: 화면부 (3D 가상 셀, 점검표, 셀 조건) */
(function () {
  'use strict';
  const Core = window.CellCore, T = window.THREE;
  const $ = (s, el) => (el || document).querySelector(s);
  const reduceMotion = !!(window.matchMedia && matchMedia('(prefers-reduced-motion: reduce)').matches);
  const mm = Core.mm, mm1 = Core.mm1, mmRaw = Core.mmRaw;
  const up50 = v => Math.ceil(v * 20 - 1e-9) / 20;
  const clamp = (v, lo, hi) => Math.max(lo, Math.min(hi, v));

  // 로봇 치수와 정지 성능은 예시값이다. 실제 값은 제조사 자료로 바꿔 넣는다.
  const ROBOTS = { 1.4: { vmax: 2.0, tStop: 0.5 }, 2: { vmax: 2.2, tStop: 0.65 }, 2.7: { vmax: 2.5, tStop: 0.9 } };

  // 검토 없이 "일단 설치한" 셀: 낮은 울타리, 로봇에 바짝 붙인 배치, 열린 출입구
  function badCell(reach) {
    const r = ROBOTS[reach] || ROBOTS[1.4];
    return {
      reach, tool: 0.35, vmax: r.vmax, tStop: r.tStop, tResp: 0.04, tSource: 'guess', limit: false,
      front: up50(1.07 * reach), back: up50(0.57 * reach), left: up50(0.86 * reach), right: up50(0.86 * reach),
      height: 1.2, gap: 0.3, openW: 1.4, guard: 'none', res: 30, resetOutside: false
    };
  }
  const GOOD = {};
  function goodCell(reach) { return Object.assign({}, GOOD[reach] || (GOOD[reach] = Core.improved(badCell(reach)))); }
  function limits(P) {
    const m = Core.robotModel(P.reach, P.tool), L = Core.layout(m);
    return {
      front: [up50(L.tableFront + 0.2), 5.5], back: [up50(0.5 * m.s), 4.5],
      left: [up50(0.75 * m.s), 5], right: [up50(-L.cleaner.y + 0.25), 5]
    };
  }
  function normalize(P) {
    const lim = limits(P);
    Object.keys(lim).forEach(k => { P[k] = clamp(P[k], lim[k][0], lim[k][1]); });
    return P;
  }

  let P = badCell(1.4), G = null;
  const sim = { t: 0, playing: !reduceMotion, factor: 1, view: '3d' };
  let intr = null;       // 침입 시험 상태
  let scene3d = null;    // three.js 객체 묶음

  // ================= 셀 조건 =================
  const CTL = [
    ['로봇', null, [
      { t: 'seg', k: 'reach', label: '크기 (도달 거리)', opts: [[1.4, '1.4 m'], [2, '2.0 m'], [2.7, '2.7 m']] },
      { t: 'range', k: 'tool', label: '토치 길이', min: 200, max: 500, step: 10, unit: 'mm' },
      { t: 'range', k: 'vmax', label: '최대 속도', min: 500, max: 3000, step: 100, unit: 'mm/s' },
      { t: 'range', k: 'tStop', label: '정지 시간', min: 100, max: 1500, step: 10, unit: 'ms' },
      { t: 'seg', k: 'tSource', label: '정지 시간 출처', opts: [['guess', '추정'], ['manual', '제조사 자료'], ['measured', '실측']] },
      { t: 'toggle', k: 'limit', label: '안전 등급 축·영역 제한', hint: '켜면 프로그램 운전 영역에 정지 거리를 더한 곳까지만 위험 영역으로 봅니다. 끄면 로봇이 닿는 전체가 위험 영역입니다.' }
    ]],
    ['울타리', '거리는 로봇 중심에서 잽니다.', [
      { t: 'range', k: 'front', label: '전면 (출입구 쪽)', step: 50, unit: 'mm' },
      { t: 'range', k: 'back', label: '후면', step: 50, unit: 'mm' },
      { t: 'range', k: 'left', label: '좌측', step: 50, unit: 'mm' },
      { t: 'range', k: 'right', label: '우측 (노즐 청소기 쪽)', step: 50, unit: 'mm' },
      { t: 'range', k: 'height', label: '높이', min: 800, max: 2400, step: 50, unit: 'mm' },
      { t: 'range', k: 'gap', label: '하단 틈', min: 0, max: 400, step: 10, unit: 'mm' },
      { t: 'range', k: 'openW', label: '출입구 폭', min: 800, max: 2000, step: 50, unit: 'mm' }
    ]],
    ['출입구 방호', null, [
      { t: 'seg', k: 'guard', label: '방호장치', opts: [['none', '없음'], ['curtain', '라이트커튼'], ['door', '인터록 도어'], ['lockdoor', '잠금 도어']] },
      { t: 'seg', k: 'res', label: '라이트커튼 분해능', opts: [[14, '14 mm'], [30, '30 mm'], ['body', '3빔']], showIf: p => p.guard === 'curtain' },
      { t: 'range', k: 'tResp', label: '감지·제어 응답 시간', min: 10, max: 200, step: 5, unit: 'ms' },
      { t: 'toggle', k: 'resetOutside', label: '셀 밖 수동 리셋', hint: '방호장치가 복구돼도 사람이 밖에서 눌러야 다시 움직입니다.' }
    ]]
  ];
  const ITEMS = {};

  function buildControls() {
    const form = $('#controls');
    CTL.forEach(([title, hint, items]) => {
      const fs = document.createElement('fieldset');
      fs.innerHTML = `<legend>${title}</legend>` + (hint ? `<p class="why">${hint}</p>` : '');
      items.forEach(it => {
        ITEMS[it.k] = it;
        const id = 'c-' + it.k;
        let el;
        if (it.t === 'range') {
          el = document.createElement('label');
          el.className = 'ctl'; el.htmlFor = id;
          el.innerHTML = `<span>${it.label}</span><output id="${id}-out" for="${id}"></output>` +
            `<input type="range" id="${id}" data-k="${it.k}" min="${it.min || 0}" max="${it.max || 100}" step="${it.step}">`;
        } else if (it.t === 'seg') {
          el = document.createElement('div');
          el.className = 'ctl'; el.id = id;
          el.innerHTML = `<span id="${id}-label">${it.label}</span><span></span><div class="seg" role="group" aria-labelledby="${id}-label">` +
            it.opts.map(o => `<button type="button" data-k="${it.k}" data-v="${o[0]}" aria-pressed="false">${o[1]}</button>`).join('') + '</div>';
        } else {
          el = document.createElement('label');
          el.className = 'toggle'; el.htmlFor = id;
          el.innerHTML = `<input type="checkbox" id="${id}" data-k="${it.k}"><span>${it.label}</span><small>${it.hint}</small>`;
        }
        el.dataset.item = it.k;
        fs.appendChild(el);
      });
      form.appendChild(fs);
    });

    form.addEventListener('submit', e => e.preventDefault());
    form.addEventListener('input', e => {
      const k = e.target.dataset.k;
      if (!k || e.target.type !== 'range') return;
      P[k] = +e.target.value / 1000;
      update();
    });
    form.addEventListener('change', e => {
      const k = e.target.dataset.k;
      if (!k || e.target.type !== 'checkbox') return;
      P[k] = e.target.checked;
      update();
    });
    form.addEventListener('click', e => {
      const b = e.target.closest('button[data-k]');
      if (!b) return;
      const k = b.dataset.k, raw = b.dataset.v, v = isNaN(+raw) ? raw : +raw;
      if (k === 'reach') {
        const base = badCell(v);
        Object.assign(P, { reach: v, vmax: base.vmax, tStop: base.tStop, front: base.front, back: base.back, left: base.left, right: base.right });
        update(); frameCamera();
      } else { P[k] = v; update(); }
    });
  }

  function syncControls() {
    const lim = limits(P);
    Object.keys(ITEMS).forEach(k => {
      const it = ITEMS[k], id = 'c-' + k, row = $(`[data-item="${k}"]`);
      if (it.showIf) row.hidden = !it.showIf(P);
      if (it.t === 'range') {
        const input = $('#' + id);
        if (lim[k]) { input.min = Math.round(lim[k][0] * 1000); input.max = Math.round(lim[k][1] * 1000); }
        const val = Math.round(P[k] * 1000);
        if (+input.value !== val) input.value = val;
        $('#' + id + '-out').textContent = val.toLocaleString('ko-KR') + ' ' + it.unit;
      } else if (it.t === 'seg') {
        row.querySelectorAll('button').forEach(b => b.setAttribute('aria-pressed', String(b.dataset.v === String(P[k]))));
      } else {
        $('#' + id).checked = !!P[k];
      }
    });
    const same = (a, b) => Object.keys(a).every(k => a[k] === b[k]);
    const bad = badCell(P.reach);
    $('[data-preset="bad"]').setAttribute('aria-pressed', String(same(bad, P)));
    $('[data-preset="good"]').setAttribute('aria-pressed', String(same(goodCell(P.reach), P)));
  }

  // ================= 점검표 =================
  const GLYPH = {
    // 금지표지(원+사선), 경고표지(삼각형), 안내표지(녹색 사각형)의 모양을 그대로 쓴다.
    fail: '<svg viewBox="0 0 24 24" aria-hidden="true"><circle cx="12" cy="12" r="9" fill="none" stroke="var(--sign-red)" stroke-width="3"/><path d="M5.6 5.6 18.4 18.4" stroke="var(--sign-red)" stroke-width="3"/></svg>',
    warn: '<svg viewBox="0 0 24 24" aria-hidden="true"><path d="M12 3.2 21.8 20H2.2Z" fill="var(--sign-yellow)" stroke="#16211B" stroke-width="1.6" stroke-linejoin="round"/><path d="M12 9.6v5" stroke="#16211B" stroke-width="2" stroke-linecap="round"/><circle cx="12" cy="17.3" r="1.1" fill="#16211B"/></svg>',
    pass: '<svg viewBox="0 0 24 24" aria-hidden="true"><rect x="3" y="3" width="18" height="18" rx="2.5" fill="var(--sign-green)"/><path d="m7.5 12.4 3.1 3.1 6-7" fill="none" stroke="#fff" stroke-width="2.4" stroke-linecap="round" stroke-linejoin="round"/></svg>'
  };
  const WORD = { fail: '부적합', warn: '보완', pass: '적합' };

  function renderSheet() {
    const n = { fail: 0, warn: 0, pass: 0 };
    G.checks.forEach(c => { n[c.status]++; });
    const v = $('#verdict');
    v.dataset.state = G.verdict;
    v.innerHTML = `<div class="stamp">${{ fail: '부적합', warn: '보완', pass: '통과' }[G.verdict]}</div>
      <div><h2>${{ fail: '이대로는 설치할 수 없습니다', warn: '설치 전에 보완할 항목이 있습니다', pass: '사전검토 항목을 모두 통과했습니다' }[G.verdict]}</h2>
      <p class="counts"><span>부적합 <b>${n.fail}</b></span><span>보완 <b>${n.warn}</b></span><span>적합 <b>${n.pass}</b></span></p></div>`;
    $('#checks').innerHTML = G.checks.map((c, i) => `<li class="check" data-status="${c.status}">
      <div class="mark">${GLYPH[c.status]}<span>${WORD[c.status]}</span></div>
      <div><h3>${c.title}</h3>
        <p class="nums"><span>${c.val}</span><span class="need">기준 ${c.need}</span></p>
        <p class="why">${c.why}</p>
        ${c.fixes.length ? '<div class="fixes">' + c.fixes.map((f, j) => `<button type="button" class="btn" data-check="${i}" data-fix="${j}">${f.label}</button>`).join('') + '</div>' : ''}
      </div></li>`).join('');
  }

  // ================= 3D 가상 셀 =================
  const css = name => getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  const MATS = {};
  function mat(name, cssVar, params, basic) {
    if (MATS[name]) return MATS[name].m;
    const m = new (basic ? T.MeshBasicMaterial : T.MeshStandardMaterial)(Object.assign({}, params));
    m.color.set(css(cssVar) || '#888888');
    MATS[name] = { m, v: cssVar };
    return m;
  }

  function initThree() {
    if (!T) return null;
    let renderer;
    try { renderer = new T.WebGLRenderer({ canvas: $('#view'), antialias: true }); } catch (e) { return null; }
    T.Object3D.DefaultUp.set(0, 0, 1);
    renderer.setPixelRatio(Math.min(window.devicePixelRatio || 1, 2));
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = T.PCFSoftShadowMap;
    const scene = new T.Scene();
    scene.background = new T.Color();
    const camera = new T.PerspectiveCamera(38, 1, 0.1, 80);
    camera.up.set(0, 0, 1);
    const hemi = new T.HemisphereLight(0xffffff, 0x7c8a80, 0.55);
    hemi.position.set(0, 0, 1);
    const sun = new T.DirectionalLight(0xffffff, 0.5);
    sun.position.set(3.5, -4.5, 9);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    Object.assign(sun.shadow.camera, { left: -8, right: 8, top: 8, bottom: -8, near: 1, far: 30 });
    sun.shadow.bias = -0.0005;
    scene.add(hemi, sun, sun.target);
    const arc = new T.PointLight(0xbfe3ff, 0, 2.4, 2);
    scene.add(arc);
    const cell = new T.Group(), robot = new T.Group(), person = new T.Group();
    scene.add(cell, robot, person);
    let controls = null;
    if (T.OrbitControls) {
      controls = new T.OrbitControls(camera, renderer.domElement);
      controls.enableDamping = true; controls.dampingFactor = 0.12;
      controls.maxPolarAngle = Math.PI * 0.49; controls.minDistance = 1.5; controls.maxDistance = 30;
    }

    // 철망 무늬
    const cv = document.createElement('canvas'); cv.width = cv.height = 32;
    const cx = cv.getContext('2d');
    cx.strokeStyle = '#fff'; cx.lineWidth = 2;
    cx.beginPath(); cx.moveTo(0, 1); cx.lineTo(32, 1); cx.moveTo(1, 0); cx.lineTo(1, 32); cx.stroke();
    const wire = new T.CanvasTexture(cv);
    wire.wrapS = wire.wrapT = T.RepeatWrapping;
    wire.anisotropy = 4;

    return { renderer, scene, camera, controls, hemi, sun, arc, cell, robot, person, wire, links: null, labels: [], beads: [], door: null, spark: null };
  }

  function applyTheme() {
    if (!scene3d) return;
    Object.keys(MATS).forEach(k => { MATS[k].m.color.set(css(MATS[k].v) || '#888888'); });
    scene3d.scene.background.set(css('--scene-bg') || '#dce3db');
    const dark = new T.Color(css('--paper') || '#ffffff').getHSL({ h: 0, s: 0, l: 0 }).l < 0.3;
    scene3d.hemi.intensity = dark ? 0.5 : 0.55;
    scene3d.sun.intensity = dark ? 0.45 : 0.5;
  }

  // ---- 기본 도형 (Z가 위) ----
  function box(w, d, h, m, x, y, z, shadow) {
    const o = new T.Mesh(new T.BoxGeometry(w, d, h), m);
    o.position.set(x, y, z);
    if (shadow !== false) { o.castShadow = true; o.receiveShadow = true; }
    return o;
  }
  function cyl(axis, rEnd, rStart, len, m, x, y, z) {
    const g = new T.CylinderGeometry(rEnd, rStart, len, 28);
    if (axis === 'z') g.rotateX(Math.PI / 2);
    if (axis === 'x') g.rotateZ(-Math.PI / 2);
    const o = new T.Mesh(g, m);
    o.position.set(x || 0, y || 0, z || 0);
    o.castShadow = true; o.receiveShadow = true;
    return o;
  }
  function clearGroup(g) {
    for (let i = g.children.length - 1; i >= 0; i--) {
      const c = g.children[i];
      c.traverse(o => { if (o.geometry) o.geometry.dispose(); });
      g.remove(c);
    }
  }
  function setFrame(obj, f) {
    const r = f.r, p = f.p;
    obj.matrix.set(r[0], r[1], r[2], p[0], r[3], r[4], r[5], p[1], r[6], r[7], r[8], p[2], 0, 0, 0, 1);
    obj.matrixWorldNeedsUpdate = true;
  }

  // ---- 바닥의 영역 표시 ----
  function smooth(h) {
    const n = h.length, o = new Float64Array(n);
    for (let i = 0; i < n; i++) o[i] = (h[(i + n - 1) % n] + 2 * h[i] + h[(i + 1) % n]) / 4;
    return o;
  }
  function fanMesh(h, m, z) {
    const n = h.length, pos = [0, 0, z], idx = [];
    for (let k = 0; k < n; k++) { const t = Core.binAngle(k); pos.push(h[k] * Math.cos(t), h[k] * Math.sin(t), z); }
    for (let k = 0; k < n; k++) idx.push(0, 1 + k, 1 + (k + 1) % n);
    const g = new T.BufferGeometry();
    g.setAttribute('position', new T.Float32BufferAttribute(pos, 3)); g.setIndex(idx);
    return new T.Mesh(g, m);
  }
  function ribbonMesh(h, w, m, z) {
    const n = h.length, pos = [], idx = [];
    for (let k = 0; k < n; k++) {
      const t = Core.binAngle(k), c = Math.cos(t), s = Math.sin(t);
      pos.push((h[k] - w / 2) * c, (h[k] - w / 2) * s, z, (h[k] + w / 2) * c, (h[k] + w / 2) * s, z);
    }
    for (let k = 0; k < n; k++) { const a = 2 * k, b = 2 * ((k + 1) % n); idx.push(a, a + 1, b + 1, a, b + 1, b); }
    const g = new T.BufferGeometry();
    g.setAttribute('position', new T.Float32BufferAttribute(pos, 3)); g.setIndex(idx);
    return new T.Mesh(g, m);
  }
  function floorLine(x1, y1, x2, y2, w, m, z) {
    const len = Math.hypot(x2 - x1, y2 - y1);
    const o = box(len, w, 0.002, m, (x1 + x2) / 2, (y1 + y2) / 2, z, false);
    o.rotation.z = Math.atan2(y2 - y1, x2 - x1);
    return o;
  }
  function addLabel(text, x, y, z, cls) {
    const el = document.createElement('div');
    el.className = 'tag ' + (cls || '');
    el.textContent = text;
    $('#labels').appendChild(el);
    scene3d.labels.push({ el, pos: new T.Vector3(x, y, z) });
  }

  // ---- 울타리 한 구간 ----
  function fenceRun(g, x1, y1, x2, y2) {
    const len = Math.hypot(x2 - x1, y2 - y1);
    if (len < 0.05) return;
    const run = new T.Group();
    run.position.set((x1 + x2) / 2, (y1 + y2) / 2, 0);
    run.rotation.z = Math.atan2(y2 - y1, x2 - x1);
    const post = mat('post', '--tape', { roughness: 0.7 }), rail = mat('rail', '--robot-dark', { roughness: 0.8 });
    const n = Math.max(1, Math.ceil(len / 1.25));
    for (let i = 0; i <= n; i++) run.add(box(0.05, 0.05, P.height, post, -len / 2 + len * i / n, 0, P.height / 2));
    const ph = Math.max(0.05, P.height - P.gap);
    const pg = new T.PlaneGeometry(len, ph);
    const uv = pg.attributes.uv;
    for (let i = 0; i < uv.count; i++) uv.setXY(i, uv.getX(i) * len / 0.08, uv.getY(i) * ph / 0.08);
    pg.rotateX(Math.PI / 2);
    const panel = new T.Mesh(pg, mat('wire', '--mesh', { map: scene3d.wire, transparent: true, opacity: 0.6, side: T.DoubleSide, depthWrite: false }, true));
    panel.position.z = P.gap + ph / 2;
    run.add(panel);
    run.add(box(len, 0.03, 0.03, rail, 0, 0, P.height - 0.015), box(len, 0.03, 0.03, rail, 0, 0, P.gap + 0.015));
    g.add(run);
  }

  function buildCell() {
    const S = scene3d, g = S.cell, m = G.m, L = G.layout, s = m.s, half = G.openHalf;
    clearGroup(g);
    S.labels.forEach(l => l.el.remove());
    S.labels = []; S.beads = []; S.door = null;

    const steel = mat('steel', '--steel', { roughness: 0.6, metalness: 0.25 });
    const dark = mat('joint', '--robot-dark', { roughness: 0.7 });
    const tape = mat('tape', '--tape', {}, true);

    // 바닥: 녹색 에폭시 바닥, 1 m 눈금, 황색 구획선
    const floor = new T.Mesh(new T.PlaneGeometry(60, 60), mat('floor', '--floor', { roughness: 0.95 }));
    floor.receiveShadow = true;
    g.add(floor);
    const grid = new T.GridHelper(24, 24, css('--floor-grid'), css('--floor-grid'));
    grid.rotation.x = Math.PI / 2; grid.position.z = 0.002;
    g.add(grid);
    const o = 0.3, x0 = -P.back - o, x1 = P.front + o, y0 = -P.right - o, y1 = P.left + o;
    [[x0, y0, x1, y0], [x0, y1, x1, y1], [x0, y0, x0, y1], [x1, y0, x1, -half - 0.1], [x1, half + 0.1, x1, y1]]
      .forEach(a => g.add(floorLine(a[0], a[1], a[2], a[3], 0.08, tape, 0.003)));
    g.add(floorLine(P.front + 2.3, -9, P.front + 2.3, 9, 0.08, tape, 0.003));

    // 울타리
    fenceRun(g, -P.back, -P.right, -P.back, P.left);
    fenceRun(g, -P.back, P.left, P.front, P.left);
    fenceRun(g, -P.back, -P.right, P.front, -P.right);
    fenceRun(g, P.front, -P.right, P.front, -half);
    fenceRun(g, P.front, half, P.front, P.left);

    // 출입구 방호
    const red = mat('beam', '--sign-red', {}, true);
    if (P.guard === 'curtain') {
      const colM = mat('post', '--tape', { roughness: 0.7 });
      g.add(box(0.07, 0.07, 1.75, colM, P.front, -half + 0.035, 1.025), box(0.07, 0.07, 1.75, colM, P.front, half - 0.035, 1.025));
      const zs = P.res === 'body' ? [0.3, 0.7, 1.1] : Array.from({ length: 14 }, (_, i) => 0.25 + i * 0.12);
      zs.forEach(z => g.add(box(0.008, 2 * half - 0.14, 0.008, red, P.front, 0, z, false)));
      if (P.res !== 'body') {
        const pl = new T.Mesh(new T.PlaneGeometry(2 * half - 0.14, 1.56).rotateX(Math.PI / 2).rotateZ(Math.PI / 2),
          mat('beamFill', '--sign-red', { transparent: true, opacity: 0.09, side: T.DoubleSide, depthWrite: false }, true));
        pl.position.set(P.front, 0, 1.03);
        g.add(pl);
      }
    } else if (P.guard === 'door' || P.guard === 'lockdoor') {
      const door = new T.Group(), w = 2 * half, blue = mat('door', '--sign-blue', { roughness: 0.6 });
      door.position.set(P.front, -half, 0);
      door.rotation.z = Math.PI / 2;
      const ph = P.height - P.gap, pg = new T.PlaneGeometry(w - 0.08, ph - 0.08);
      const uv = pg.attributes.uv;
      for (let i = 0; i < uv.count; i++) uv.setXY(i, uv.getX(i) * w / 0.08, uv.getY(i) * ph / 0.08);
      pg.rotateX(Math.PI / 2);
      const panel = new T.Mesh(pg, MATS.wire.m);
      panel.position.set(w / 2, 0, P.gap + ph / 2);
      door.add(panel,
        box(w, 0.04, 0.05, blue, w / 2, 0, P.height - 0.025), box(w, 0.04, 0.05, blue, w / 2, 0, P.gap + 0.025),
        box(0.05, 0.04, ph, blue, 0.025, 0, P.gap + ph / 2), box(0.05, 0.04, ph, blue, w - 0.025, 0, P.gap + ph / 2));
      if (P.guard === 'lockdoor') door.add(box(0.09, 0.09, 0.16, mat('lock', '--sign-red', { roughness: 0.5 }), w - 0.06, 0, 1.05));
      g.add(door);
      S.door = door;
    } else {
      g.add(floorLine(P.front, -half, P.front, half, 0.1, red, 0.004));
      addLabel('방호장치 없음', P.front, 0, 0.9, 'fail');
    }
    if (P.resetOutside && P.guard !== 'none') {
      g.add(box(0.04, 0.04, 1.1, steel, P.front + 0.14, half + 0.32, 0.55),
        box(0.13, 0.09, 0.16, mat('door', '--sign-blue', { roughness: 0.6 }), P.front + 0.14, half + 0.32, 1.16));
    }

    // 작업대와 용접물
    const t = L.table;
    g.add(box(t.dx, t.dy, 0.04, steel, t.cx, 0, t.h - 0.02));
    [[-1, -1], [-1, 1], [1, -1], [1, 1]].forEach(c =>
      g.add(box(0.05, 0.05, t.h - 0.04, dark, t.cx + c[0] * (t.dx / 2 - 0.05), c[1] * (t.dy / 2 - 0.05), (t.h - 0.04) / 2)));
    const part = mat('part', '--robot', { roughness: 0.45, metalness: 0.5 });
    g.add(box(0.36 * s, 0.7 * s, 0.012, part, L.seamX, 0, t.h + 0.006), box(2 * L.seamOff, 0.66 * s, 0.012, part, L.seamX, 0, t.h + 0.018));
    const beadM = mat('bead', '--bead', {}, true);
    [-1, 1].forEach(sgn => {
      const b = box(0.01, 2 * L.seamHalf, 0.008, beadM, L.seamX + sgn * L.seamOff, 0, t.h + 0.016, false);
      b.visible = false; g.add(b); S.beads.push(b);
    });

    // 노즐 청소기, 제어반
    const c = L.cleaner;
    g.add(cyl('z', 0.05, 0.07, c.h - 0.08, steel, c.x, c.y, (c.h - 0.08) / 2), box(0.13, 0.13, 0.08, dark, c.x, c.y, c.h - 0.04));
    g.add(box(0.55, 0.7, 1.15, steel, -P.back - 0.7, P.left - 0.6, 0.575));

    // 영역: 운전 영역(면), 정지거리 포함 영역(선), 최대 도달 영역(원)
    const opM = mat('zoneOp', '--zone-op', { transparent: true, opacity: 0.34, depthWrite: false }, true);
    const hzM = mat('zoneHz', '--zone-hz', {}, true);
    const hzFill = mat('zoneHzFill', '--zone-hz', { transparent: true, opacity: 0.13, depthWrite: false }, true);
    const maxM = mat('zoneMax', '--zone-max', {}, true), opLine = mat('zoneOpLine', '--zone-op', {}, true);
    const ring = (r, w, m2, z) => { const o2 = new T.Mesh(new T.RingGeometry(r - w / 2, r + w / 2, 160), m2); o2.position.z = z; return o2; };
    if (P.limit) {
      g.add(fanMesh(smooth(G.rs), hzFill, 0.005), ribbonMesh(smooth(G.rs), 0.045, hzM, 0.009), ring(m.rmax, 0.016, maxM, 0.008));
    } else {
      const disc = new T.Mesh(new T.CircleGeometry(m.rmax, 160), hzFill); disc.position.z = 0.005;
      g.add(disc, ring(m.rmax, 0.045, hzM, 0.009), ribbonMesh(smooth(G.rs), 0.016, opLine, 0.008));
    }
    g.add(fanMesh(smooth(G.op), opM, 0.007));
    const a = -0.95;
    addLabel('최대 도달 반경 ' + mm(m.rmax) + ' mm', m.rmax * Math.cos(a), m.rmax * Math.sin(a), 0.05, P.limit ? '' : 'fail');

    // 울타리 여유가 가장 작은 면
    const ck = G.checks.find(q => q.id === 'clear');
    const side = Object.keys(G.clear).reduce((b, k) => (G.clear[k] < G.clear[b] ? k : b), 'back');
    const sp = { front: [P.front, (half + P.left) / 2], back: [-P.back, 0], left: [0.2, P.left], right: [0.2, -P.right] }[side];
    addLabel('여유 ' + (G.clear[side] < 0 ? '−' : '') + mm(Math.abs(G.clear[side])) + ' mm', sp[0], sp[1], P.height + 0.12, ck.status);

    // 출입구에서 위험 영역까지의 거리와 필요한 안전거리
    if (G.iso) {
      const okM = mat('dimOk', '--sign-green', {}, true), need = G.iso.S / 1000, ok = G.dOpen >= need - 1e-9;
      if (G.dOpen > 0) {
        const py = clamp(G.openAt[1], -half, half);
        g.add(floorLine(G.openAt[0], G.openAt[1], P.front, py, 0.035, ok ? okM : red, 0.011));
        addLabel('실제 ' + mm1(G.dOpen) + ' / 필요 ' + mmRaw(Math.ceil(G.iso.S)) + ' mm', (G.openAt[0] + P.front) / 2, (G.openAt[1] + py) / 2, 0.05, ok ? 'pass' : 'fail');
      } else addLabel('위험 영역이 출입구 밖까지 나옴', P.front, 0, 0.05, 'fail');
      if (!ok) {
        // 방호장치가 있어야 할 위치
        const gx = P.front + (need - G.dOpen), n = 9, w = 2 * half;
        for (let i = 0; i < n; i += 2) g.add(floorLine(gx, -half + w * i / n, gx, -half + w * (i + 1) / n, 0.06, red, 0.011));
        addLabel('방호장치가 있어야 할 위치', gx, half * 0.2, 0.05, 'warn');
      }
    }
  }

  function buildRobot() {
    const S = scene3d, g = S.robot, m = G.m, s = m.s;
    clearGroup(g);
    const body = mat('robot', '--robot', { roughness: 0.5 }), dark = mat('joint', '--robot-dark', { roughness: 0.7 });
    const steel = mat('steel', '--steel', { roughness: 0.6, metalness: 0.25 }), copper = mat('copper', '--copper', { roughness: 0.4, metalness: 0.6 });
    if (m.zb > 0) g.add(box(0.46 * s, 0.46 * s, m.zb, steel, 0, 0, m.zb / 2));
    g.add(cyl('z', 0.2 * s, 0.23 * s, 0.14 * s, dark, 0, 0, m.zb + 0.07 * s));
    const mk = () => { const o = new T.Group(); o.matrixAutoUpdate = false; g.add(o); return o; };
    const L1 = mk(), L2 = mk(), L3 = mk(), L4 = mk(), L5 = mk(), L6 = mk();
    L1.add(cyl('z', 0.16 * s, 0.19 * s, m.d1 - 0.18 * s, body, 0, 0, 0.14 * s + (m.d1 - 0.18 * s) / 2),
      box(m.a1 + 0.16 * s, 0.24 * s, 0.22 * s, body, m.a1 / 2, 0, m.d1 - 0.04 * s),
      cyl('y', 0.135 * s, 0.135 * s, 0.34 * s, dark, m.a1, 0, m.d1));
    L2.add(cyl('z', 0.075 * s, 0.1 * s, m.a2, body, 0, 0, m.a2 / 2), cyl('y', 0.115 * s, 0.115 * s, 0.3 * s, dark, 0, 0, m.a2));
    L3.add(box(0.22 * s, 0.2 * s, m.a3 + 0.14 * s, body, 0, 0, m.a3 / 2 + 0.01 * s),
      cyl('x', 0.075 * s, 0.075 * s, 0.2 * s, dark, -0.16 * s, 0, m.a3),
      cyl('x', 0.058 * s, 0.085 * s, m.d4 - 0.2 * s, body, (m.d4 - 0.2 * s) / 2 + 0.06 * s, 0, m.a3));
    L4.add(cyl('x', 0.06 * s, 0.06 * s, 0.14 * s, dark, -0.09 * s, 0, 0));
    L5.add(cyl('y', 0.058 * s, 0.058 * s, 0.15 * s, dark, 0, 0, 0), cyl('x', 0.042 * s, 0.05 * s, m.d6, body, m.d6 / 2, 0, 0));
    L6.add(cyl('x', 0.05 * s, 0.05 * s, 0.02, dark, 0.01, 0, 0), box(0.07, 0.05, 0.05, dark, 0.05, 0, 0),
      cyl('x', 0.014, 0.02, m.tool - 0.1, steel, 0.04 + (m.tool - 0.1) / 2, 0, 0),
      cyl('x', 0.007, 0.013, 0.06, copper, m.tool - 0.03, 0, 0));
    S.links = [L1, L2, L3, L4, L5, L6];
    const spark = new T.Mesh(new T.SphereGeometry(0.02, 12, 8), new T.MeshBasicMaterial({ color: 0xffffff }));
    spark.visible = false; g.add(spark); S.spark = spark;
  }

  function buildPerson() {
    const g = scene3d.person;
    if (g.children.length) return;
    const w = mat('worker', '--worker', { roughness: 0.8 }), skin = mat('skin', '--skin', { roughness: 0.8 }), dark = mat('joint', '--robot-dark', { roughness: 0.7 });
    g.add(cyl('z', 0.065, 0.055, 0.82, dark, 0, 0.09, 0.41), cyl('z', 0.065, 0.055, 0.82, dark, 0, -0.09, 0.41));
    const torso = cyl('z', 0.17, 0.15, 0.6, w, 0, 0, 1.12); torso.scale.set(0.7, 1.1, 1);
    g.add(torso, cyl('z', 0.045, 0.04, 0.56, w, 0, 0.235, 1.1), cyl('z', 0.045, 0.04, 0.56, w, 0, -0.235, 1.1));
    const head = new T.Mesh(new T.SphereGeometry(0.105, 20, 14), skin); head.position.z = 1.56; head.castShadow = true;
    const helmet = new T.Mesh(new T.SphereGeometry(0.122, 20, 10, 0, Math.PI * 2, 0, Math.PI / 2).rotateX(Math.PI / 2), mat('helmet', '--tape', { roughness: 0.5 }));
    helmet.position.z = 1.585; helmet.castShadow = true;
    g.add(head, helmet);
  }
  function restPerson() { if (scene3d) scene3d.person.position.set(P.front + 0.85, G.openHalf + 0.4, 0); }

  function frameCamera() {
    if (!scene3d) return;
    const S = scene3d, cx = (P.front - P.back) / 2 + 0.6, cy = (P.left - P.right) / 2;
    const span = Math.max(P.front + P.back, P.left + P.right) * 1.55 + 0.9;
    const k = clamp(1.15 / S.camera.aspect, 1, 2.2);
    const target = new T.Vector3(cx, cy, sim.view === 'top' ? 0 : 0.6);
    if (sim.view === 'top') S.camera.position.set(cx, cy - 0.01, span * 1.3 * k);
    else S.camera.position.set(cx + span * 0.6 * k, cy - span * 0.8 * k, span * 0.62 * k);
    if (S.controls) { S.controls.target.copy(target); S.controls.update(); } else S.camera.lookAt(target);
  }

  function resize() {
    if (!scene3d) return;
    const st = $('#stage'), w = st.clientWidth, h = st.clientHeight;
    if (!w || !h) return;
    scene3d.renderer.setSize(w, h, false);
    scene3d.camera.aspect = w / h;
    scene3d.camera.updateProjectionMatrix();
  }

  // ---- 매 프레임 ----
  function sampleAt(t) {
    const tr = G.traj, n = tr.samples.length, x = (t / tr.dt) % n, i = Math.floor(x), j = (i + 1) % n, a = x - i;
    const A = tr.samples[i], B = tr.samples[j];
    return { q: A.q.map((v, k) => v + (B.q[k] - v) * a), s: A, i };
  }
  let seamIdx = null;
  function seamRanges() {
    seamIdx = [[1e9, -1], [1e9, -1]];
    G.traj.samples.forEach((s, i) => { if (s.tag === 'weld') { seamIdx[s.seam][0] = Math.min(seamIdx[s.seam][0], i); seamIdx[s.seam][1] = Math.max(seamIdx[s.seam][1], i); } });
  }
  function updateRobot() {
    const S = scene3d, cur = sampleAt(sim.t), f = Core.fk(G.m, cur.q), L = G.layout;
    [f.L1, f.L2, f.L3, f.L4, f.L5, f.L6].forEach((fr, k) => setFrame(S.links[k], fr));
    const welding = cur.s.tag === 'weld' && sim.factor > 0.02;
    S.spark.visible = welding;
    S.spark.position.set(f.tcp[0], f.tcp[1], f.tcp[2] - 0.008);
    S.arc.position.set(f.tcp[0], f.tcp[1], f.tcp[2] + 0.03);
    const flick = reduceMotion || !sim.playing ? 1 : 0.7 + Math.random() * 0.6;
    S.arc.intensity = welding ? 1.6 * flick : 0;
    S.spark.scale.setScalar(flick);
    S.beads.forEach((b, k) => {
      const r = seamIdx[k], p = clamp((cur.i - r[0]) / Math.max(1, r[1] - r[0]), 0, 1), len = 2 * L.seamHalf, dir = k === 0 ? 1 : -1;
      b.visible = p > 0.005; b.scale.y = Math.max(p, 0.001);
      b.position.y = dir * (-L.seamHalf + len * p / 2);
    });
    return cur;
  }
  function placeLabels() {
    const S = scene3d, w = S.renderer.domElement.clientWidth, h = S.renderer.domElement.clientHeight, v = new T.Vector3();
    S.labels.forEach(l => {
      v.copy(l.pos).project(S.camera);
      const ok = v.z < 1 && Math.abs(v.x) < 1.05 && Math.abs(v.y) < 1.05;
      l.el.style.visibility = ok ? 'visible' : 'hidden';
      if (ok) l.el.style.transform = `translate(-50%, -50%) translate(${((v.x * 0.5 + 0.5) * w).toFixed(1)}px, ${((-v.y * 0.5 + 0.5) * h).toFixed(1)}px)`;
    });
  }
  let lastRead = 0;
  function updateReadout(now, cur) {
    if (now - lastRead < 120) return;
    lastRead = now;
    $('#r-speed').textContent = mmRaw(cur.s.speed * sim.factor * 1000) + ' mm/s';
    $('#r-state').textContent = sim.factor === 0 ? '정지' : sim.factor < 1 ? '감속' : !sim.playing ? '일시정지' : { weld: '용접', clean: '노즐 청소', move: '이동' }[cur.s.tag];
  }

  // ================= 침입 시험 =================
  function startIntrusion() {
    intr = { phase: 'walk', x: P.front + 1.5, det: null, door: 0, hold: 0 };
    sim.playing = true; sim.factor = 1;
    $('#play').textContent = '일시정지';
    $('#intrude').textContent = '원위치';
    showBanner({ status: '', title: '작업자가 출입구로 걸어 들어갑니다', text: '보행 속도 1,600 mm/s. 로봇은 감지되기 전까지 계속 움직입니다.' });
  }
  function resetIntrusion() {
    intr = null; sim.factor = 1;
    $('#intrude').textContent = '침입 시험';
    $('#banner').hidden = true;
    if (scene3d) { restPerson(); if (scene3d.door) scene3d.door.rotation.z = Math.PI / 2; }
  }
  function stepIntrusion(dt) {
    if (!intr || intr.phase === 'done') return;
    const target = Math.min(G.layout.tableFront + 0.35, P.front - 0.12), walk = Core.WALK * dt;
    const stopFactor = () => (intr.det < P.tResp ? 1 : Math.max(0, 1 - (intr.det - P.tResp) / P.tStop));
    if (P.guard === 'lockdoor') {
      if (intr.phase === 'walk') {
        intr.x = Math.max(P.front + 0.55, intr.x - walk);
        if (intr.x <= P.front + 0.55) { intr.phase = 'wait'; intr.det = 0; }
      } else if (intr.phase === 'wait') {
        intr.det += dt; sim.factor = stopFactor();
        if (intr.det > G.T + 0.3) { intr.door = Math.min(1, intr.door + dt * 2.5); if (intr.door >= 1) intr.phase = 'enter'; }
      } else {
        intr.x = Math.max(target, intr.x - walk);
        if (intr.x <= target) finishIntrusion();
      }
    } else {
      const before = intr.x;
      intr.x = Math.max(target, intr.x - walk);
      if (P.guard === 'door') intr.door = clamp((P.front + 0.9 - intr.x) / 0.7, 0, 1);
      if (P.guard !== 'none') {
        if (intr.det === null && intr.x <= P.front) intr.det = (P.front - intr.x) / Core.WALK - dt;
        if (intr.det !== null) { intr.det += dt; sim.factor = stopFactor(); }
      }
      if (intr.x <= target && before <= target + 1e-9) {
        if (P.guard === 'none') { intr.hold += dt; if (intr.hold > 0.6) finishIntrusion(); }
        else if (sim.factor === 0) finishIntrusion();
      }
    }
    if (scene3d) {
      scene3d.person.position.set(intr.x, 0, 0);
      if (scene3d.door) scene3d.door.rotation.z = Math.PI / 2 - intr.door * 1.7;
    }
  }
  function finishIntrusion() {
    intr.phase = 'done';
    showBanner(intrusionResult());
  }
  function intrusionResult() {
    if (P.guard === 'none') return { status: 'fail', title: '방호장치가 없어 로봇이 멈추지 않았습니다', text: '작업자가 운전 중인 로봇의 위험 영역까지 그대로 들어갔습니다.' };
    const Tms = Math.round(G.T * 1000);
    if (P.guard === 'lockdoor') return { status: 'pass', title: '로봇이 멈춘 뒤에야 문이 열렸습니다', text: `정지 요청 뒤 ${mmRaw(Tms)} ms 동안 잠금이 유지됐습니다.` };
    const iso = G.iso, d = G.dOpen * 1000, tArr = Math.max(0, d - iso.C) / iso.K, ok = d >= iso.S - 1e-6;
    const line = { T: G.T, tResp: P.tResp, tArr };
    if (d <= 0) return { status: 'fail', title: '출입구에 서기만 해도 위험 영역 안입니다', text: '위험 영역이 출입구 밖까지 나와 있어, 방호장치가 감지하기 전에 로봇에 닿을 수 있습니다.', line };
    if (ok) return { status: 'pass', title: '로봇이 멈춘 뒤에 손이 닿습니다', text: `출입구에서 위험 영역까지 ${mm1(G.dOpen)} mm로, 필요한 안전거리 ${mmRaw(Math.ceil(iso.S))} mm보다 ${mmRaw(Math.floor(d) - Math.ceil(iso.S))} mm 깁니다.`, line };
    return { status: 'fail', title: `로봇이 멈추기 ${mmRaw(Tms - tArr * 1000)} ms 전에 손이 닿습니다`, text: `출입구에서 위험 영역까지 ${mm1(G.dOpen)} mm인데, 안전거리는 ${mmRaw(Math.ceil(iso.S))} mm가 필요합니다.`, line };
  }
  function showBanner(r) {
    const b = $('#banner');
    b.dataset.status = r.status;
    let html = `<h2>${r.title}</h2><p>${r.text}</p>`;
    if (r.line) {
      const scale = Math.max(r.line.T, r.line.tArr, 0.05), pc = v => (100 * v / scale).toFixed(1) + '%';
      html += `<div class="timeline">
        <span>로봇</span><div class="track"><div class="bar robot" style="width:${pc(r.line.T)}"><span style="width:${(100 * r.line.tResp / r.line.T).toFixed(1)}%"></span></div></div>
        <span class="cap">감지 후 ${mmRaw(r.line.T * 1000)} ms에 정지 (빗금: 응답 시간)</span>
        <span>작업자</span><div class="track"><div class="bar person ${r.line.tArr < r.line.T ? 'early' : ''}" style="width:${pc(r.line.tArr)}"></div></div>
        <span class="cap">감지 후 ${mmRaw(r.line.tArr * 1000)} ms에 손이 위험 영역 도달</span></div>`;
    }
    b.innerHTML = html;
    b.hidden = false;
  }

  // ================= 갱신 =================
  function update() {
    normalize(P);
    G = Core.analyze(P);
    if (intr) resetIntrusion();
    renderSheet();
    syncControls();
    $('#r-cycle').textContent = G.traj.cycle.toFixed(1) + ' s';
    if (scene3d) { buildCell(); buildRobot(); buildPerson(); restPerson(); seamRanges(); }
  }

  let last = 0;
  function tick(now) {
    const dt = Math.min(0.05, (now - last) / 1000 || 0);
    last = now;
    if (sim.playing) { stepIntrusion(dt); sim.t += dt * sim.factor; }
    const cur = updateRobot();
    if (scene3d.controls) scene3d.controls.update();
    scene3d.renderer.render(scene3d.scene, scene3d.camera);
    placeLabels();
    updateReadout(now, cur);
    requestAnimationFrame(tick);
  }

  function start(saved) {
    if (saved && saved.P && typeof saved.P.reach === 'number') P = Object.assign(badCell(1.4), saved.P);
    buildControls();
    scene3d = initThree();
    if (!scene3d) { $('#nogl').hidden = false; $('#view').style.display = 'none'; $('.hud.bl').style.display = 'none'; }
    update();

    document.addEventListener('click', e => {
      const fix = e.target.closest('button[data-fix]');
      if (fix) { Object.assign(P, G.checks[+fix.dataset.check].fixes[+fix.dataset.fix].patch); update(); return; }
      const pre = e.target.closest('button[data-preset]');
      if (pre) { const bad = badCell(P.reach); P = pre.dataset.preset === 'bad' ? bad : goodCell(P.reach); update(); frameCamera(); return; }
      const view = e.target.closest('button[data-view]');
      if (view) {
        sim.view = view.dataset.view;
        document.querySelectorAll('#views button').forEach(b => b.setAttribute('aria-pressed', String(b === view)));
        frameCamera();
      }
    });
    $('#play').addEventListener('click', () => { sim.playing = !sim.playing; $('#play').textContent = sim.playing ? '일시정지' : '재생'; });
    $('#intrude').addEventListener('click', () => { if (intr) resetIntrusion(); else startIntrusion(); });
    $('#play').textContent = sim.playing ? '일시정지' : '재생';

    if (scene3d) {
      sim.t = reduceMotion ? 4 : 0;
      applyTheme(); resize(); frameCamera();
      if (window.ResizeObserver) new ResizeObserver(() => { resize(); }).observe($('#stage'));
      else window.addEventListener('resize', resize);
      const retheme = () => { applyTheme(); if (G) buildCell(); };
      if (window.matchMedia) matchMedia('(prefers-color-scheme: dark)').addEventListener('change', retheme);
      new MutationObserver(retheme).observe(document.documentElement, { attributes: true, attributeFilter: ['data-theme'] });
      requestAnimationFrame(tick);
    }
    const hot = window.claude && window.claude.hot;
    if (hot && hot.snapshot) hot.snapshot(() => ({ P }));
  }

  const hot = window.claude && window.claude.hot;
  if (hot && hot.ready) hot.ready(start); else start((hot && hot.data) || {});
})();
