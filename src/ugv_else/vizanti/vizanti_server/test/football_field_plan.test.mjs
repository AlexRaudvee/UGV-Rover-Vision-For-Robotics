// Planner overlay in the Football Field / 3D views, without a browser or rosbridge.
// Run: node --test src/ugv_else/vizanti/vizanti_server/test/football_field_plan.test.mjs
import assert from 'node:assert/strict';
import {mkdtempSync, readFileSync, writeFileSync} from 'node:fs';
import {tmpdir} from 'node:os';
import {join} from 'node:path';
import {test} from 'node:test';
import {fileURLToPath, pathToFileURL} from 'node:url';

// football_field.js imports rosbridge.js, which connects to the robot on import: stub it.
const source = readFileSync(fileURLToPath(new URL('../public/js/modules/football_field.js', import.meta.url)), 'utf8')
    .replace("import {rosbridge} from './rosbridge.js';", 'const rosbridge = {};');
const copy = join(mkdtempSync(join(tmpdir(), 'football-field-')), 'football_field.mjs');
writeFileSync(copy, source);
const field = await import(pathToFileURL(copy).href);

const route = [[-1, 0], [0, .5], [1, .5], [2, 0]];
const message = (plan = {}) => ({
    frame_id: 'map', session_id: 's', revision: 1, local_fresh: true, local_pose: [-1, 0, 0], local_age_s: 0,
    local_timeout_s: 1.5, fused_pose: [-1, 0, 0], fused_age_s: 0, fused_timeout_s: 1, route,
    plan: {number: 7, reason: 'new scan blocks the route', reached_goal: true, occupied_goal: false,
           length_m: 3.2, planning_ms: 18.4, age_s: .2, obstacles: [[0, 0], [.1, 0]], ...plan},
});

function recorder() {
    const calls = [];
    return new Proxy({calls}, {
        get(target, name) {
            if (name in target) return target[name];
            return (...args) => calls.push([name, ...args]);
        },
        set(target, name, value) { calls.push(['set', name, value]); return true; },
    });
}

test('plan is parsed only from a fresh, well-formed visualization message', () => {
    const fieldState = {session_id: 's', revision: 1};
    const motion = field.avoidanceMotionVisual(message(), .1, 'map', fieldState);
    assert.equal(motion.plan.number, 7);
    assert.equal(motion.plan.route.length, 4);
    assert.equal(motion.plan.obstacles.length, 2);
    assert.equal(field.avoidanceMotionVisual(message(), 2, 'map', fieldState), null);       // stale
    assert.equal(field.avoidanceMotionVisual({...message(), local_fresh: false}, .1, 'map', fieldState).plan, null);
    assert.equal(field.planVisual({...message(), route: [[0, NaN]]}), null);
    assert.equal(field.planVisual({route}), null);                                        // reactive: no plan
});

test('summary says where the route goes and why it replanned', () => {
    const text = field.planSummary(field.planVisual(message()));
    assert.match(text, /Plan #7 · 3\.20 m to goal · 18 ms · new scan blocks the route/);
    assert.match(field.planSummary(field.planVisual(message({reached_goal: false}))), /partial/);
    assert.equal(field.planSummary(null), '');
});

test('route, obstacles and the fading previous route are drawn', () => {
    const ctx = recorder();
    const plan = field.planVisual(message());
    field.drawPlanOverlay(ctx, plan, p => [100 * p[0], 100 * p[1]], {route: [[-1, 0], [2, 0]], age: .5});
    const calls = ctx.calls;
    assert.equal(calls.filter(c => c[0] === 'fillRect').length, 2);                       // obstacle cells
    assert.ok(calls.some(c => c[0] === 'set' && c[1] === 'globalAlpha' && c[2] > 0 && c[2] < 1));  // ghost
    assert.ok(calls.some(c => c[0] === 'set' && c[1] === 'strokeStyle' && c[2] === '#57f29a'));     // route
    const label = calls.find(c => c[0] === 'fillText');
    assert.match(label[1], /PLAN #7 · replanned: new scan blocks the route/);
    const old = recorder();
    field.drawPlanOverlay(old, plan, p => [p[0], p[1]], {route: [[0, 0], [1, 1]], age: 3});
    assert.equal(old.calls.find(c => c[0] === 'fillText')[1], 'PLAN #7');                  // ghost gone
});

test('partial route is dashed amber; no plan draws nothing', () => {
    const ctx = recorder();
    field.drawPlanOverlay(ctx, field.planVisual(message({reached_goal: false})), p => p, null);
    assert.ok(ctx.calls.some(c => c[0] === 'set' && c[1] === 'strokeStyle' && c[2] === '#ffc857'));
    assert.ok(ctx.calls.some(c => c[0] === 'setLineDash' && c[1].length === 2));
    const none = recorder();
    field.drawPlanOverlay(none, null, p => p, null);
    assert.equal(none.calls.length, 0);
});

test('a new plan number keeps the old route as the previous one', () => {
    const client = {};
    field.FieldClient.prototype.notePlan.call(client, field.planVisual(message()));
    assert.equal(client.previousPlan, undefined);
    field.FieldClient.prototype.notePlan.call(client, field.planVisual(message()));        // same plan again
    assert.equal(client.previousPlan, undefined);
    field.FieldClient.prototype.notePlan.call(client, field.planVisual({...message({number: 8}), route: [[0, 0], [1, 0]]}));
    assert.equal(client.previousPlan.number, 7);
    assert.equal(client.previousPlan.route.length, 4);
});

test('panel shows the plan line, hides it without a plan, and tolerates old templates', () => {
    const nodes = {};
    const element = name => (nodes[name] ??= {textContent: '', style: {}});
    const status = {state: 'APPROACH', color: '#fff', summary: '', reason: '', warning: '', uncertainty: ''};
    field.updateControllerPanel(element, status, {plan: field.planVisual(message())});
    assert.match(nodes.controller_plan.textContent, /Plan #7/);
    assert.equal(nodes.controller_plan.style.display, '');
    field.updateControllerPanel(element, status, {plan: null});
    assert.equal(nodes.controller_plan.style.display, 'none');
    const old = name => name === 'controller_plan' ? null : element(name);
    assert.doesNotThrow(() => field.updateControllerPanel(old, status, {plan: field.planVisual(message())}));
});
