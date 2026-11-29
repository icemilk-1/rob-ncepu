# T0 / C9 RACE 冻结预核对（只读哈希快照）

- 取证会话：辅助2号（`airace-clean-fb`，session id `dc2043`）
- 取证时刻：2026-11-23（本地 Windows，f:\airace_clean）
- 方式：`Get-FileHash -Algorithm SHA256`，与 `docs/design/coordination_board.md` §3 C9 行的基准前缀比对
- 权限边界：**未修改任何文件**，未跑测试，未连接机器人，未 SSH。本目录之外只有 `docs/README.md` 是本会话唯一获准写入的源文件（见 `README_status_summary.diff`）。

## 1. 结果：4/4 一致

| 文件 | 基准（协作板 C9） | 本地实测 sha256（完整） | 字节数 | mtime | 判定 |
| --- | --- | --- | --- | --- | --- |
| `lite2_sim/controllers/sensor_capture/navigation_core/race_mission.py` | `0251452d…` | `0251452d238205617d548d5ef646f5840b8d1f4aaf1dc8015ec9c74155126a2f` | 18022 | 2026-11-23 11:51:14 | **一致** |
| `lite2_sim/onboard/runtime.py` | `a342710a…` | `a342710af7db9a1f0c0cf11c441a42abad7300ec2c0ec244641a8a235202e490` | 99531 | 2026-11-23 11:52:19 | **一致** |
| `lite2_sim/tests/test_race_runtime_wiring.py` | `9c9e65fa…` | `9c9e65fa4c35836405c7ac910f70cecd98cfcef2bc5fbce25f8a6408e926d60c` | 7797 | 2026-11-23 11:52:26 | **一致** |
| `lite2_sim/tests/test_race_mission.py` | `6a104746…` | `6a104746362fe1a5e39b5c6993e8928ef9c3c36ee29155a9bc1acdc77fea2925` | 5950 | 2026-11-23 11:51:15 | **一致** |

- 无不一致项，因此**没有**需要标"并发编辑待查"的文件。
- 快照 mtime 全部落在 2026-11-23 11:51–11:52，早于本会话（13:xx 起跑 T0）与本会话任何读取动作；本会话未对这四个文件做过写操作。按协作板 §5，mtime 为当天但哈希等于基准，记为"当天 owner 写入后内容未再变动"，不判为并发编辑。
- 注：`navigation_core/race_mission.py` 的完整仓库路径是 `lite2_sim/controllers/sensor_capture/navigation_core/race_mission.py`（协作板 C9 行写的是简写 `navigation_core/race_mission.py`）。

## 2. 冻结状态声明（不越权）

哈希与 C9 基准一致 **不等于已冻结、已部署**。协作板 C9 行原文仍是"**未冻结、未部署**"，RACE 保持 custom 跟踪、Nav2 出口另议。本核对只回答一个问题：本地源码是否与 C9 记述的那一版内容相同。答案：是。

因此对 T2–T4 与 RACE 部署的唯一增量结论是：**可以给 owner 发 `FREEZE` 行做基准了**（内容稳定、可复现），但冻结权在 owner（30 纯模块 / 2b runtime 接线），不在本会话。

## 3. 相关旁证（同日离线基线）

同环境同日离线回归（见 `test_offline_raw.txt` 与 `T0_regression_report.md`）与 C9 canonical 一致：host_ui 838 passed / 1 skipped，lite2_sim 401 passed / 8 skipped，TOTAL 覆盖 76%，退出码 0。哈希一致 + 基线一致，两者互相印证 C9 记述的那一版仍是当前工作树状态。
