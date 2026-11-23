// 操控租约显示回归：数值、超时高亮、顶栏与提示文案。
const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");
const path = require("node:path");

const source = fs.readFileSync(path.join(__dirname, "..", "web", "app.js"), "utf8")
  .replace(
    '  if (document.readyState === "loading") {',
    `  globalThis.operatorLeaseTest = {state, renderOperator, renderMapping, reasonCn, withDetail};
  if (document.readyState === "loading") {`
  );

function harness() {
  const elements = new Map();
  const classes = new Map();
  const element = (id) => {
    if (!elements.has(id)) {
      classes.set(id, new Set());
      elements.set(id, {
        id, textContent: "", className: "", title: "",
        classList: {
          toggle(name, force) {
            const set = classes.get(id);
            if (force === undefined ? !set.has(name) : force) set.add(name);
            else set.delete(name);
          },
          remove(name) { classes.get(id).delete(name); },
          add(name) { classes.get(id).add(name); },
          contains(name) { return classes.get(id).has(name); },
        },
        addEventListener() {},
      });
    }
    return elements.get(id);
  };
  const context = vm.createContext({
    document: {
      readyState: "loading", getElementById: element, body: element("body"),
      querySelectorAll: () => [], addEventListener() {},
    },
    MapView: class {},
    WebSocket: class { constructor() { this.readyState = 0; } },
    location: {protocol: "http:", host: "localhost"},
    Date: {now: () => 100000},
    performance: {now: () => 100000},
    setTimeout: () => 1, clearTimeout() {},
    setInterval: () => 1, clearInterval() {},
  });
  vm.runInContext(source, context);
  return {
    api: context.operatorLeaseTest,
    el: (id) => element(id),
    hasClass: (id, name) => classes.get(id).has(name),
  };
}

const h = harness();
const { state, renderOperator } = h.api;
state.contractMode = true;
state.readOnly = false;
state.clientId = 1;
state.snapshot = {safety_config: {nav_operator_timeout_s: 1.5}, counters: {clients: 1}};

state.operator = {id: 1, since: null, clients: 1, lease_age_s: 0.4};
renderOperator();
assert.equal(h.el("op-lease").textContent, "0.4 s / 超时 1.5 s");
assert.equal(h.el("control-pill-text").textContent, "我");
assert.equal(h.el("control-pill").className, "pill control-pill mine");
assert.equal(h.hasClass("op-lease", "low"), false);
assert.equal(h.el("op-hint").textContent.includes("操控租约已"), false);

state.operator = {id: 1, since: null, clients: 1, lease_age_s: 12.3};
renderOperator();
assert.equal(h.el("op-lease").textContent, "12.3 s / 超时 1.5 s");
assert.equal(h.el("control-pill-text").textContent, "我 · 租约超时");
assert.equal(h.el("control-pill").className, "pill control-pill mine stale");
assert.equal(h.hasClass("op-lease", "low"), true);
assert.match(h.el("op-hint").textContent, /操控租约已 12\.3 s 未刷新（超时 1\.5 s）/);

state.operator = {id: 2, since: null, clients: 1, lease_age_s: 0.2};
assert.equal(renderOperator(), "other");
assert.equal(h.el("control-pill-text").textContent, "他人");
assert.equal(h.hasClass("op-lease", "low"), false);

state.operator = {id: null, since: null, clients: 1, lease_age_s: null};
assert.equal(renderOperator(), "none");
assert.equal(h.el("op-lease").textContent, "--");
assert.equal(h.el("control-pill-text").textContent, "无");
assert.equal(h.hasClass("op-lease", "low"), false);

console.log("Operator lease display checks passed");

// 原因码翻译 + 细节拼接：现场日志/提示不能只显示裸代码。
assert.equal(h.api.reasonCn("onboard_control_unavailable"),
  "机载控制租约未建立（未使能或心跳中断）");
assert.equal(h.api.reasonCn("operator_link_timeout"), "操控租约超时（控制台心跳中断）");
assert.equal(h.api.reasonCn("unknown_code"), "unknown_code");
assert.equal(
  h.api.withDetail("操控权心跳已超时，无法开始自由探索", "已 8.2 s 未收到控制台心跳，阈值 1.5 s"),
  "操控权心跳已超时，无法开始自由探索（已 8.2 s 未收到控制台心跳，阈值 1.5 s）"
);
assert.equal(h.api.withDetail("任务未获准", ""), "任务未获准");
assert.equal(h.api.withDetail("", "尚无人持有操控权"), "尚无人持有操控权");
console.log("Reason text and detail checks passed");
// 机载自动建图状态：徽标、按钮隐藏与保存门禁。
h.api.state.readOnly = false;
h.api.state.contractMode = true;
h.api.state.clientId = 1;
h.api.state.operator = {id: 1, since: null, clients: 1, lease_age_s: 0.2};
h.api.state.connected = true;
h.api.state.snapshot = {
  mapping: {mode: "system_managed", auto_state: "updating", map_loaded: true},
  map: {loaded: true}, link: {connected: true}, localization: null, map_health: {valid: true},
};
h.api.renderMapping(h.api.state.snapshot);
assert.equal(h.el("mapping-state").textContent, "自动建图中");
assert.equal(h.hasClass("mapping-start", "hidden"), true);
assert.equal(h.hasClass("mapping-stop", "hidden"), true);
assert.equal(h.hasClass("mapping-managed", "hidden"), false);
assert.equal(h.el("map-save").disabled, false);
assert.equal(h.el("map-save").textContent, "保存地图");

h.api.state.snapshot.mapping.auto_state = "stale";
h.api.state.snapshot.map_health = {valid: false};
h.api.renderMapping(h.api.state.snapshot);
assert.equal(h.el("mapping-state").textContent, "地图更新超时");
assert.equal(h.el("map-save").textContent, "保存最后一张地图");
assert.equal(h.el("map-save").disabled, false);

h.api.state.snapshot.mapping = {mode: "system_managed", auto_state: "waiting_for_first_map",
                                map_loaded: false};
h.api.state.snapshot.map = {loaded: false};
h.api.renderMapping(h.api.state.snapshot);
assert.equal(h.el("mapping-state").textContent, "等待首张地图");
assert.equal(h.el("map-save").disabled, true);
console.log("Onboard auto-mapping display checks passed");
