// 계산부 검증: node tests/core.test.js
const assert = require('assert');
const C = require('../core.js');

const BAD = {
  reach: 1.4, tool: 0.35, vmax: 2.0, tStop: 0.5, tResp: 0.04, tSource: 'guess', limit: false,
  front: 1.5, back: 0.8, left: 1.25, right: 1.25, height: 1.2, gap: 0.3, openW: 1.4, guard: 'none', res: 30, resetOutside: false
};

// ISO 13855:2010 안전거리
assert.strictEqual(Math.round(C.iso13855('curtain', 30, 0.54).S), 1600 * 0.54 + 128);   // S > 500 → K = 1600
assert.strictEqual(Math.round(C.iso13855('curtain', 14, 0.1).S), 200);                  // K = 2000
assert.strictEqual(Math.round(C.iso13855('curtain', 14, 0.3).S), 500);                  // 하한 500
assert.strictEqual(Math.round(C.iso13855('curtain', 'body', 0.54).S), 1714);            // 다광축: C = 850
assert.strictEqual(Math.round(C.iso13855('door', 30, 0.54).S), 864);                    // 인터록 도어

// 궤적: 모든 로봇 크기에서 목표점 오차 없음, 관절 튐 없음, 사이클이 원위치로 돌아옴
for (const reach of [1.4, 2.0, 2.7]) for (const tool of [0.2, 0.35, 0.5]) for (const vmax of [0.5, 2.0, 3.0]) {
  const G = C.analyze(Object.assign({}, BAD, { reach, tool, vmax }));
  const S = G.traj.samples;
  let jump = 0;
  for (let i = 1; i < S.length; i++) for (let j = 0; j < 6; j++) jump = Math.max(jump, Math.abs(S[i].q[j] - S[i - 1].q[j]));
  const loop = Math.max(...S[0].q.map((v, j) => Math.abs(v - S[S.length - 1].q[j])));
  assert(G.traj.ikError < 1e-4, `IK 오차 (reach ${reach}, tool ${tool})`);
  assert(jump < 0.2, `관절 튐 (reach ${reach}, tool ${tool}, vmax ${vmax})`);
  assert(loop < 1e-9, '사이클이 닫히지 않음');
  assert(G.traj.peak < vmax * 1.05, '최대 속도 초과');
  ['front', 'back', 'left', 'right'].forEach(k => assert(G.extRs[k] >= G.extOp[k] - 1e-9, '정지거리 포함 영역이 운전 영역보다 작음'));
}

// 점검표: 일단 설치한 셀은 부적합, 자동 보완한 셀은 전 항목 통과
const bad = C.analyze(BAD);
assert.strictEqual(bad.verdict, 'fail');
assert.deepStrictEqual(bad.checks.filter(c => c.status === 'fail').map(c => c.id), ['height', 'gap', 'clear', 'opening']);
for (const reach of [1.4, 2.0, 2.7]) {
  const good = C.analyze(C.improved(Object.assign({}, BAD, { reach, front: reach * 1.1, back: reach * 0.6, left: reach * 0.9, right: reach * 0.9 })));
  assert.strictEqual(good.verdict, 'pass', `보완한 셀이 통과하지 못함 (reach ${reach})`);
  assert(good.dOpen * 1000 >= good.iso.S, '출입구 거리가 안전거리보다 짧음');
}
console.log('계산부 검증 통과');
