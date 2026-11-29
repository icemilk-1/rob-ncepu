# Xavier 导航运行时环境核查

2026-11-19，项目维护者确认目前没有真机可用。H1–H3 留待 Xavier 到场后核查。

此前向 `ysc@192.168.1.103` 发起两次只读 SSH 连接。TCP 22 可建立连接，远端在 SSH 密钥交换阶段关闭连接。现场命令均未执行，连接结果未确认远端设备的身份。

| 项目 | 当前现场状态 | 仓库证据 |
| --- | --- | --- |
| H1 系统 Python | 待核实 `/usr/bin/python3` 的实际版本。 | 机载审计（原 `reports/M0_ONBOARD_REPORT.md`，2026-11-27 移出仓库，取回：`git show 30b6a50^:docs/subsystems/onboard/reports/M0_ONBOARD_REPORT.md`，第 52 行）记录了 Python 3.6 的源码不兼容点。 |
| H2 导航 venv | 待核实指定 venv 是否存在、解释器版本，以及 FastAPI、Uvicorn、Pydantic 能否导入。 | [历史采集](../../../navigation_benchmark/results/p6_onboard/service_inventory.txt#L74)显示当时 venv 入口启动过 Uvicorn。 |
| H3 进程所有权 | 待核实 systemd 单元状态、运行进程的 cgroup 及 8720 的监听 PID。 | 仓库 systemd 路径（同上 M0 报告，第 20 行）运行 `runtime_node`。历史采集的 8720 服务使用 `python -m lite2_sim.onboard`，该进程列表未记录 cgroup。 |

## 现场只读复查

```bash
/usr/bin/python3 -V
venv_python=/home/ysc/airace_p6_onboard/venv/bin/python
"$venv_python" -V
PYTHONDONTWRITEBYTECODE=1 "$venv_python" -c 'import fastapi, uvicorn, pydantic; print(fastapi.__version__, uvicorn.__version__, pydantic.__version__)'
systemctl show airace-onboard-navigation.service airace-onboard-ingress.service \
  -p LoadState -p ActiveState -p MainPID -p ExecStart -p FragmentPath --no-pager
ps -eo pid,ppid,cgroup,args | grep -E '[l]ite2_sim.onboard|[o]nboard_ros_ingress'
ss -lntp 'sport = :8720'
```

建议将 Python 3.10 venv 作为导航运行时的解释器基准，由维护者确认。将 8720 监听 PID 的 cgroup 与 systemd 单元对照，以确定 API 和导航循环分别由谁启动。
