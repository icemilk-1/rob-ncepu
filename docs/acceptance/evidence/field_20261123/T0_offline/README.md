# T0_offline — 离线基线与证据一致性（辅助2号，2026-11-23）

总管分派 T0 的产出目录。**全程离线、只读源码**：未连接机器人（无 SSH）、未执行任何运动、未修改 `host_ui/app/` 与 `lite2_sim/` 下任何 `.py/.js/.json`。本会话唯一获准写入的源文件是 `docs/README.md` 的"当前状态摘要"一段。同目录 `../SUMMARY.md` 等是辅助1号 T1 的产出，本会话未触碰。

| 文件 | 内容 | 分级 |
| --- | --- | --- |
| `T0_regression_report.md` | 离线回归结果与 canonical 基线对比、环境事实、skip 具名清单、第二次复跑、两处需定级的基线代次问题 | OFFLINE-ONLY |
| `test_offline_raw.txt` | `python scripts/test_offline.py` 原始输出（ruff + 两套 pytest + performance + 前端 .cjs + coverage），逐字节未编辑 | OFFLINE-ONLY |
| `skip_reasons.txt` | `pytest -q -rs` 分套件二次采集，9 个 skip 具名 + 计数复现 | OFFLINE-ONLY |
| `RACE_hash_check.md` | C9 四文件 sha256 全值 + mtime + 字节数，与协作板基准比对（4/4 一致） | UNVERIFIED（只回答"内容是否同一版"） |
| `README_change_report.md` | 状态摘要修正全过程：初稿 6 条过度声明的逐字证据、新发现 run17、未改与移交项 | 见文件内分档 |
| `README_status_summary.diff` | 只含本会话改动的隔离 diff（`git diff --no-index` 对重建的 before 段；仿真行与视觉行作为上下文，未改） | — |

一句话结论：离线基线**命中且可复现**（838/1 + 401/8 + 覆盖 76% + exit 0，两次独立跑一致），RACE 源码**与 C9 同一版且未冻结未部署**，`docs/README.md` 实机状态口径**已按验收证据重写**，并暴露出 run17 起立/使能失败未被任何文档收录。
