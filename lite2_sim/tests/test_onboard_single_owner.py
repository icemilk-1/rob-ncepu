import asyncio
import os

import httpx
import pytest


pytestmark = pytest.mark.skipif(os.name != "posix", reason="WSL/Linux Runtime integration")


def test_legacy_runtime_node_entry_delegates_to_gateway_main():
    from lite2_sim.onboard import runtime_node
    from lite2_sim.onboard import __main__ as gateway

    assert runtime_node.main is gateway.main
    assert runtime_node.load_onboard_config is gateway.load_onboard_config


def test_gateway_lifespan_owns_one_runtime_and_reports_interrupted_restart(tmp_path):
    from host_ui.app.config import Config
    from lite2_sim.onboard.__main__ import build_app
    from lite2_sim.onboard.missions import MissionLedger
    from lite2_sim.onboard.runtime import OnboardNode

    config_path = tmp_path / "config.json"
    Config().save(config_path)
    ledger_path = tmp_path / "tasks.json"
    socket_path = tmp_path / "ingress.sock"
    ledger = MissionLedger(ledger_path)
    ledger.put_task("persisted-task", "GOTO", {"x": 1.0, "y": 0.0}, "running")
    made = []

    def node_factory(config):
        node = OnboardNode(config, ledger_path, socket_path)
        made.append(node)
        return node

    app = build_app(config_path, ledger_path, socket_path, port=18721,
                    node_factory=node_factory)

    async def exercise():
        async with app.router.lifespan_context(app):
            async with httpx.AsyncClient(transport=httpx.ASGITransport(app=app),
                                         base_url="http://127.0.0.1") as client:
                health = (await client.get("/api/health")).json()
                tasks = (await client.get("/api/tasks")).json()
                await asyncio.sleep(.12)
                assert len(made) == 1
                assert made[0].ledger.path == ledger_path
                assert made[0]._latency
                assert health["runtime"]["location"] == "onboard"
                assert health["runtime"]["motion_output_enabled"] is False
                assert health["runtime"]["readiness"]["observer_only"] is True
                task = next(row for row in tasks["tasks"]
                            if row["task_id"] == "persisted-task")
                assert task["state"] == "interrupted"
                status = (await client.get("/api/status")).json()
                assert status["onboard_tasks"]["active_task_id"] is None

    asyncio.run(exercise())
    assert len(made) == 1
    assert not socket_path.exists()
