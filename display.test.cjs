const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const html = fs.readFileSync(`${__dirname}/index.html`, 'utf8');

test('readable axes enclose data and use quantity-specific tick multiples', () => {
  const source = html.slice(html.indexOf('function readableAxis('), html.indexOf('function drawTimePlot('));
  const axis = vm.runInNewContext(`${source}; readableAxis`);
  for (const [quantity, unit] of [['g', .1], ['v', 1], ['d', 10]]) {
    for (const [lo, hi] of [[0, .16], [0, 1.12], [-3.3, 24.7], [0, 763]]) {
      const result = axis(lo, hi, quantity);
      assert.ok(result.minimum <= lo && result.maximum >= hi);
      assert.ok(result.ticks.length >= 2 && result.ticks.length <= 6);
      for (const value of result.ticks) assert.ok(Math.abs(value / unit - Math.round(value / unit)) < 1e-8);
    }
  }
  assert.equal(axis(0, 1.12, 'g').ticks.join(','), '0,0.3,0.6,0.9,1.2');
});

test('inline application script parses and defaults match reset', () => {
  const script = [...html.matchAll(/<script\b[^>]*>([\s\S]*?)<\/script>/g)].at(-1)[1];
  new vm.Script(script);
  const defaults = vm.runInNewContext(`(${html.match(/Object.freeze\((\{ q:[^\n]+\})\)/)[1]})`);
  assert.equal(defaults.alpha, 0);
  assert.equal(defaults.q, 1);
  assert.equal(defaults.speed, 10);
  assert.match(html, /Object.assign\(state, defaults, \{ elapsed: 0 \}\)/);
});

test('zero priority overrides every chart mode without erasing it', () => {
  const code = html.slice(html.indexOf('const chartModes ='), html.indexOf("for (const chart of ['flow', 'speed', 'distance'])"));
  const context = vm.createContext({state: {alpha: 0}});
  vm.runInContext(code, context);
  for (const mode of ['total', 'classes']) {
    for (const chart of ['flow', 'speed', 'distance']) {
      vm.runInContext(`chartModes.${chart} = '${mode}'`, context);
      const keys = vm.runInContext(`visibleSeries('${chart}').map(s => s.key).join(',')`, context);
      assert.equal(keys, {flow: 'gs,gproj', speed: 'Vs,Us', distance: 'Ls,Ss'}[chart]);
    }
  }
  context.state.alpha = .3;
  assert.equal(vm.runInContext("visibleSeries('flow').map(s => s.key).join(',')", context), 'gs,gp');
  vm.runInContext("chartModes.flow = 'total'", context);
  assert.equal(vm.runInContext("visibleSeries('flow').map(s => s.key).join(',')", context), 'g,gproj');
  assert.equal(vm.runInContext("visibleSeries('flow')[1].dashed", context), true);
  assert.equal(vm.runInContext("modeOrder.join(',')", context), 'total,classes');
  assert.match(html, /Mean length versus time/);
  assert.match(html, /Mean speed versus time/);
  assert.doesNotMatch(html, /chart-axis-label/);
  assert.match(html, /id="gproj-label"/);
  const legend = html.slice(html.indexOf('aria-label="Outflow legend"'), html.indexOf('id="speed-block"'));
  assert.ok(legend.indexOf('data-series="g"') < legend.indexOf('data-series="gproj"'));
  assert.ok(legend.indexOf('data-series="gs"') < legend.indexOf('data-series="gproj"'));
  assert.match(html, /button.disabled = standardOnly/);
  assert.match(html, /if \(state.alpha === 0\) return;/);
  assert.match(html, /\.legend > span\[hidden\] \{ display: none; \}/);
});
