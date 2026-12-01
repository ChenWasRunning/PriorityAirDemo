const test = require('node:test');
const assert = require('node:assert/strict');
const fs = require('node:fs');
const vm = require('node:vm');
const html = fs.readFileSync(`${__dirname}/index.html`, 'utf8');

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
  for (const mode of ['total', 'classes', 'all']) {
    for (const chart of ['flow', 'speed', 'distance']) {
      vm.runInContext(`chartModes.${chart} = '${mode}'`, context);
      const keys = vm.runInContext(`visibleSeries('${chart}').map(s => s.key).join(',')`, context);
      assert.equal(keys, {flow: 'gs', speed: 'Vs,Us', distance: 'Ls,Ss'}[chart]);
    }
  }
  context.state.alpha = .3;
  assert.equal(vm.runInContext("visibleSeries('flow').length", context), 3);
  assert.match(html, /button.disabled = standardOnly/);
  assert.match(html, /if \(state.alpha === 0\) return;/);
  assert.match(html, /\.legend > span\[hidden\] \{ display: none; \}/);
});
