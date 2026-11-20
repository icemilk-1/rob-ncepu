# 根目录旧副本归档（2026-11-20）

这些文件原先直接放在仓库根目录，与 `lite2_sim/hardware/` 下的正式副本重复。
部署前整理时整体移入本目录，**未删除内容**，git 仍跟踪它们，可随时恢复或删除。

## 为什么归档

- 没有任何脚本、launch 或文档引用根目录副本；正式副本一律在 `lite2_sim/hardware/`。
- 其中三个文件已过时：`lite2_live.py`、`bridge_runtime.py`、`airace-vendor-bridge.service`。
  根目录版本缺少 `AIRACE_DEBUG_PROFILE=first_motion` 限速块和停车三态诊断
  （`zero_sent` / `vendor_zero_confirmed` / `feedback_insufficient`），
  误用会把限速与停车证据退回旧行为。
- `MANIFEST.sha256` 是 2026-11-20 10:46 的全仓库哈希快照（未纳入 git），
  在当天后续改动后已过期；它会让 `scripts/lite2_day_candidate_acceptance.py`
  的清单校验失败。若要恢复全仓库完整性清单，请重新生成，不要直接移回。

## 部署时用什么

| 用途 | 正式路径 |
| --- | --- |
| 厂商桥接与执行门禁 | `lite2_sim/hardware/lite2_live.py`、`bridge_runtime.py` |
| systemd 单元模板 | `lite2_sim/hardware/airace-*.service`（占位符渲染见 `scripts/install_onboard_units.sh`） |
| 启动脚本 | `lite2_sim/hardware/run_*.sh` |
| 其余 ROS 节点 | `lite2_sim/hardware/` |

## 清理

确认不再需要后，可在工作区根目录执行：

```powershell
git rm -r legacy/root_duplicates_20261120
```