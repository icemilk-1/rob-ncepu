const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");
const path = require("node:path");

const source = fs.readFileSync(path.join(__dirname, "..", "web", "app.js"), "utf8").replace(
  '  if (document.readyState === "loading") {',
  `  globalThis.exploration = {state, taskErrorText, requestExploration, submitOnboardTask};
  if (document.readyState === "loading") {`
);

async function main() {
  let reply = {ok: false, message: "stale_lidar", state: "rejected"};
  const posts = [];
  const element = {textContent: "", className: "", classList: {toggle() {}, remove() {}}};
  const context = vm.createContext({
    document: {readyState: "loading", getElementById: () => element,
               querySelectorAll: () => [], addEventListener() {}},
    MapView: class {},
    Date, Math,
    setTimeout: () => 1, clearTimeout() {},
    fetch: async (url, options) => {
      posts.push({url, body: JSON.parse(options.body)});
      return {status: 200, json: async () => reply};
    },
  });
  vm.runInContext(source, context);
  const h = context.exploration;

  // 原因码必须翻译成可区分传感器问题与规划问题的中文提示。
  assert.equal(h.taskErrorText("stale_lidar", "START"), "雷达数据超时，无法开始自由探索");
  assert.equal(h.taskErrorText("stale_depth", "START"), "深度数据超时，无法开始自由探索");
  assert.equal(h.taskErrorText("localization_invalid", "START"), "定位无效，无法开始自由探索");
  assert.equal(h.taskErrorText("map_invalid", "START"), "地图无效，无法开始自由探索");
  assert.equal(h.taskErrorText("execution_not_armed", "GOTO"), "机器狗尚未使能，无法开始导航");
  assert.equal(h.taskErrorText("operator_link_timeout", "RESUME"),
               "操控权心跳已超时，无法继续任务");
  assert.equal(h.taskErrorText("obstacle_stale_observation", "START"),
               "障碍物观测已过期，无法开始自由探索");
  assert.equal(h.taskErrorText("obstacle_input_changed", "START"),
               "障碍物安全门禁未通过，无法开始自由探索");
  assert.equal(h.taskErrorText("planning_failed", "START"), "planning_failed");

  h.state.connected = true;
  h.state.snapshot = {
    link: {kind: "onboard", connected: true, execution: {armed: true}},
    runtime: {location: "onboard"},
    map: {loaded: true},
    localization: {valid: true},
    map_health: {valid: true},
    capabilities: {arm: true},
    exploration: {state: "idle"},
    onboard_tasks: {active_task_id: null, tasks: []},
  };

  // 自由探索必须提交 START，不能降级成 GOTO；拒绝原因要显示中文提示。
  const rejected = await h.requestExploration("exploration_start");
  assert.equal(rejected.ok, false);
  assert.equal(rejected.message, "雷达数据超时，无法开始自由探索");
  assert.equal(posts.at(-1).url, "/api/tasks");
  assert.equal(posts.at(-1).body.command, "START");
  assert.notEqual(posts.at(-1).body.command, "GOTO");
  assert.equal(element.textContent, "雷达数据超时，无法开始自由探索");

  reply = {ok: true, message: "已开始自主探索", state: "running"};
  const accepted = await h.requestExploration("exploration_start");
  assert.equal(accepted.ok, true);
  assert.equal(posts.at(-1).body.command, "START");
  assert.equal(element.textContent, "已开始自主探索");

  await h.requestExploration("exploration_start", {x: 3.5, y: -1});
  assert.equal(posts.at(-1).body.command, "START");
  assert.deepEqual(posts.at(-1).body.finish_region, {x: 3.5, y: -1});

  // 暂停仍走 PAUSE，并复用当前任务 ID，不影响原有行为。
  h.state.snapshot = {
    ...h.state.snapshot,
    exploration: {state: "active"},
    onboard_tasks: {active_task_id: "mission-1",
                    tasks: [{task_id: "mission-1", kind: "START", state: "running"}]},
  };
  reply = {ok: true, message: "任务已暂停，已请求零速", state: "paused"};
  await h.requestExploration("exploration_stop");
  assert.equal(posts.at(-1).body.command, "PAUSE");
  assert.equal(posts.at(-1).body.task_id, "mission-1");

  // 定位/地图不满足时按钮保持禁用，不发送任何任务请求。
  h.state.snapshot = {
    ...h.state.snapshot,
    exploration: {state: "idle"},
    onboard_tasks: {active_task_id: null, tasks: []},
    localization: {valid: false},
  };
  const before = posts.length;
  assert.equal(await h.requestExploration("exploration_start"), undefined);
  assert.equal(posts.length, before);
  assert.equal(element.textContent, "地图定位不可用或过期，请等待定位");

  console.log("Free exploration START task and safety reason checks passed");
}

main().catch((error) => {console.error(error); process.exitCode = 1;});
