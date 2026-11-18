const assert = require("node:assert/strict");
const fs = require("node:fs");
const vm = require("node:vm");
const path = require("node:path");

const source = fs.readFileSync(path.join(__dirname, "..", "web", "app.js"), "utf8").replace(
  '  if (document.readyState === "loading") {',
  `  globalThis.terminal = {state, isOnboardTerminal, activeOnboardTask, submitOnboardTask};
  if (document.readyState === "loading") {`
);

async function main() {
  const posts = [];
  let fail = true;
  let pending = null;
  const element = {textContent: "", classList: {toggle() {}, remove() {}}};
  const context = vm.createContext({
    document: {readyState: "loading", getElementById: () => element,
               querySelectorAll: () => [], addEventListener() {}},
    MapView: class {},
    Date, Math,
    setTimeout: () => 1, clearTimeout() {},
    fetch: async (url, options) => {
      posts.push({url, body: JSON.parse(options.body)});
      if (fail) throw new Error("response lost after delivery");
      if (pending) await pending;
      return {json: async () => ({ok: true})};
    },
  });
  vm.runInContext(source, context);
  const h = context.terminal;
  h.state.snapshot = {link: {kind: "onboard"}, onboard: {
    active_task_id: "mission-1", tasks: [{task_id: "mission-1", state: "paused"}],
  }};
  assert.equal(h.isOnboardTerminal(), true);
  assert.equal(h.activeOnboardTask().task_id, "mission-1");
  assert.equal((await h.submitOnboardTask("GOTO", {x: 1, y: 2})).transport_error, true);
  fail = false;
  assert.equal((await h.submitOnboardTask("GOTO", {x: 1, y: 2})).ok, true);
  assert.equal(posts[0].url, "/api/tasks");
  assert.deepEqual(posts[0].body, posts[1].body);
  await h.submitOnboardTask("GOTO", {x: 1, y: 2});
  assert.notEqual(posts[2].body.command_id, posts[1].body.command_id);
  assert.notEqual(posts[2].body.task_id, posts[1].body.task_id);
  let release;
  pending = new Promise((resolve) => { release = resolve; });
  const first = h.submitOnboardTask("PAUSE", {}, "mission-1");
  const count = posts.length;
  assert.equal((await h.submitOnboardTask("PAUSE", {}, "mission-1")).ok, false);
  assert.equal(posts.length, count);
  release();
  await first;
  assert.equal(posts.at(-1).body.task_id, "mission-1");
  assert.equal(posts.at(-1).body.command, "PAUSE");
  console.log("Onboard terminal task identity and retry checks passed");
}

main().catch((error) => {console.error(error); process.exitCode = 1;});
