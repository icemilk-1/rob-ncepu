# v3 部署与交接状态（2026-11-22）

- 用户直接授权部署 v3 + 重启桥；现场就绪（急停在手/监护人在场）。
- v3 九个冻结文件本地→机载 sha256 全部一致；compile rc=0。
- 重启：`airace-nav-stack`/`airace-web-console` `2018-01-29 00:49:03`；`airace-vendor-bridge` `00:49:06`，`NRestarts=0`。
- 桥重启后固件保护 `basic=8`；`POST /api/estop/reset {"hold_s":1.2,"recover_protection":true}` → `basic=1`（约 2 s）；`armed=false`、`safety.output=0`、`motion_source=custom`。
- `localization.valid=True`、`reason=matched_at_cloud_stamp`、`graph_health=active`、`graph_activity_age_s=0.036`；`map_correction_currently_fresh=false`、`map_correction_age_s=58.8 s`（按用户 A 口径仅告警，不判 invalid）。
- 瞬态：恢复轮询第 12 拍出现一次 `link_down`（armed=None、valid=False），下一拍恢复；记录为瞬态。
- 机载 limits 仍 `2.0/0.5/2.0/2.5`（C2 config 未部署）；桥已加载 v3 常量，但 host 生效值受 config 限制。
- 零速自检：此前 v1+时间域修复的 live 自检已 PASS（NavFn 31 poses、relay `frames=1 nonzero=1 max_linear=0.0162`、host `max_seq=6`、drops 26→5）；v3 部署后未重跑 live 容器。
- **交接状态**：未站立、未 arm、未切 `motion_source`、未发 GOTO；机器人 `basic=1`、零速、`custom`。按协调会话转述“用户本人执行实机测试”，助手在此停止代执行，只做部署/健康/证据支持。

证据：`freeze_v3_status.json`、`freeze_v3_receipt.json`、`reset_after_bridge.json`。