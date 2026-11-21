# Xavier 系统时间与 ROS1 时间同步诊断报告

诊断日期为 2026-11-18。设备通过现有 SSH 连接只读检查。后续经授权完成一次性系统校时与 rtc1 写入。已按单独授权重启 Xavier，并验证系统从 RTC 恢复正确时间。自动 NTP 同步和断电保时仍待验收。

## 结论

**已验证**：设备是 NVIDIA Jetson Xavier NX Developer Kit，Ubuntu 18.04.4，内核 `4.9.140-tegra`，ROS Melodic，时区 `Asia/Shanghai`。检查时系统时钟为 `2018-01-29 00:24:04 +08:00`，Unix 时间为 `1517156644`。

**已验证**：chrony 已启用且正在运行，但没有获得时间源。`chronyc tracking` 报告 `Stratum 0`、`Reference ID 00000000` 和 `Leap status: Not synchronised`，`chronyc sources` 显示零个活动源及四个未知地址。`systemd-timesyncd` 已安装但停用，`ntp.service` 不存在。没有同时运行两个校时客户端。

**已验证**：设备路由表只有 `192.168.1.0/24` 直连路由，没有默认网关。`ip route get 1.1.1.1` 返回 `Network is unreachable`，对 `ntp.ubuntu.com` 的解析查询超时。另从 Xavier 直接向同网段网关 `192.168.1.1` 和开发电脑 `192.168.1.200` 发送 NTP 请求，两者均无 UDP/123 响应。这证明当前测试的外网路径与这两个局域网候选都不能提供 NTP，不代表局域网其他地址均不可用。

**补充时间源核验**：开发电脑通过 HTTPS 请求 Google `generate_204`，响应时间头为 `Wed, 18 Nov 2026 13:28:01 GMT`；紧邻读取的 Windows UTC 系统时间为 `2026-11-18T13:28:01.656Z`，与可信 HTTPS 时间头处于同一秒。Windows Time 服务状态本身仍报告未同步，因此这只验证当次开发电脑系统时钟与 HTTPS 端点相符，可作为授权后单次校时的时间参考；Windows 电脑没有对 Xavier 提供 NTP 服务。

**已验证**：`/dev/rtc` 指向 `/dev/rtc1`。`rtc0` 名称为 `max77620-rtc`，`rtc1` 名称为 `c2a0000.rtc`，内核将 rtc1 标记为 `hctosys=1`。特权读取结果为 rtc0 `2000-01-01 09:53:19 +0800`、rtc1 `2000-01-01 09:53:20 +0800`；`timedatectl` 也报告 RTC time 为 2000 年。SSH 用户 `ysc` 属于 `sudo` 组，sudo 身份验证成功，已完成上述只读 hwclock 检查。RTC 所提供时间错误已确认，RTC 无法保存时间的硬件原因仍待确认。

**已验证**：ROS Master 在本机运行，ROS 版本为 Melodic，`/use_sim_time=false`，因此 ROS 使用系统墙上时钟。实际存在 RealSense 话题 `/camera/color/image_raw` 和 `/camera/depth/image_rect_raw`，以及激光雷达话题 `/rslidar_points`。只读订阅采样的 `/tf`、两路相机图像和点云 header 时间均在 `2018-01-28 16:27:48–49 UTC`，与系统时间相符。样本间隔约 1 秒，没有发现这些样本之间的明显时钟偏差；由于主机时钟错误，绝对时间戳仍错误。此采样不替代修复后的 TF 缓存和跨主机偏差复测。

## 初始证据

| 项目 | 结果 |
| --- | --- |
| 设备与系统 | Xavier NX Developer Kit，Ubuntu 18.04.4，aarch64，Linux 4.9.140-tegra |
| 时区 | Asia/Shanghai，UTC+08:00 |
| 系统时间 | 2018-01-29 00:24:04 +08:00 |
| systemd 同步状态 | `System clock synchronized: no` |
| chrony | 已启用、运行，未同步，0 个活动源 |
| timesyncd / ntpd | timesyncd 停用，ntp.service 不存在 |
| 默认路由 / DNS / 局域网 NTP | 无默认路由；NTP 主机名查询超时；对网关和开发电脑的 UDP/123 查询无响应 |
| 开发电脑时间参考 | Windows Time 未同步；一次 HTTPS Date 头与本机时间在同一秒，可用于当次单次校时参考 |
| RTC | rtc1 是 hctosys 源，sudo hwclock 实测 rtc0、rtc1 均为 2000-01-01 |
| ROS 仿真时钟 | `/use_sim_time=false`，`/clock` 不需要作为时间源 |
| 传感器与 TF | 活跃话题实测时间戳为 2018 年，与系统时钟一致 |

## 根因判断

已确认的问题是系统时钟没有 NTP 校准，且 chrony 无可用时间源。网络证据显示缺少默认路由。chrony 配置中存在 Ubuntu 与 pool.ntp.org 池，但配置的存在并不表示网络可达或已完成同步。RTC 显示 2000 年而系统显示 2018 年，因此现有证据不能证明系统的 2018 年读数由 RTC 直接提供。2018 年系统时钟的具体来源仍未查明。

rtc0 和 rtc1 都报告 2000 年，且 rtc1 被内核选作 hctosys。现有证据不能区分备用电源失效、RTC 未被正确写入、平台 RTC 行为或设备断电时长等硬件/配置原因。应先恢复可信系统时间，再由有权限的维护者确认应写入哪一个 RTC，并检查备用电池或超级电容供电。

## 厂商手册核查

本地绝影 Lite2 感知开发手册（V2.1.11）描述感知主机为 Xavier NX，但没有给出 RTC 备用电源、RTC 校时或电池更换说明；本地 Lite2 产品、运动和软件接口手册也未找到这类规定。因此，机器人资料包本身不能确认 Lite2 实机载板上是否安装 RTC 备用器件。

NVIDIA《[Jetson Xavier NX 模块设计指南](https://forums.developer.nvidia.com/uploads/short-url/gEZBN5UQCmNdu5f2CqnJ8EOEYt9.pdf)》的 PMIC_BBAT 引脚说明指出，RTC 可选用载板连接的锂电池或超级电容作为掉电备用电源。设备树兼容列表包含 `nvidia,p3509-0000+p3668-0000`，实际使用的设备树文件名为 `tegra194-p3668-all-p3509-0000-6002.dts`，因此软件配置指向 P3509-0000 参考载板设计。NVIDIA [P3509_A01 载板指南](https://cdck-file-uploads-global.s3.dualstack.us-west-2.amazonaws.com/nvidia/original/3X/d/b/dbe51e34c33d607f1c98fc2c2c51a3048f830572.pdf)第 3.7 节称 J3 RTC 电池座为可选件，列出 Kensington 3000TR 电池座，并在设计示意中标注 CR1225。该指南称 PMIC 充电在软件中默认启用。NVIDIA 开发者论坛中对 P3509 电路的答复进一步说明，参考板在硬件上用 D4 阻止充电流向非充电电池；若要启用充电，需移除 D4 并安装 R222 零欧电阻。也就是说，按未改动的 P3509 参考电路，CR1225 是预期的非充电电池配置；但本机实际载板修订、D4/R222 是否改焊、J3 是否装配及电池是否存在，仍未通过实物确认。不要自行改焊或加装，先核对板卡和电路状态。

## 修复操作记录

以下为诊断后拟定的在线修复方案。实际获授权并执行的是离线单次校时和 rtc1 写入，操作和结果见下文。

建议在确认开发电脑时间与可信来源一致，并为 Xavier 提供可达 NTP 路径后，由有权限的维护者执行以下单一校时服务方案。保留现有 chrony，不启用 timesyncd。

1. 在网络已有可达 NTP 源的前提下，刷新并验证 chrony。现有 chrony 已启用且运行，配置不需要改动或备份：

   ```bash
   sudo systemctl restart chrony
   chronyc -a burst 4/4
   chronyc -n sources -v
   chronyc tracking
   ```

   只有出现选中的有效时间源后才执行阶跃校时，并继续验证：

   ```bash
   sudo chronyc makestep
   timedatectl status
   date -Is
   ```

   只有 `Leap status: Normal`、出现选中的有效源且 systemd 报告已同步后才算 NTP 同步成功。验收误差不超过 2 秒需与可信参考时钟实际比较。

2. 完成可靠校时后，先记录 RTC 读数并确认设备映射，再由维护者确认硬件 RTC 目标并写入。例如只有确认 `/dev/rtc1` 是应持久化的 RTC 后才执行：

   ```bash
   sudo hwclock --show --rtc /dev/rtc1
   sudo hwclock --systohc --utc --rtc /dev/rtc1
   sudo hwclock --show --rtc /dev/rtc1
   ```

本方案不编辑 chrony 或 ROS 配置，因此没有配置文件变更需要回滚。chrony 重启前后服务本来就是 active/enabled。若校时后需要恢复时间服务状态，保持 chrony active，并从有效源重新同步。不要把系统时钟回滚到错误的 2018 年。RTC 写入前记录读数；若写入结果不正确，必须在可信系统时间下重新写入正确值。不要为验证而重启设备，除非另行明确授权。

### 离线单次校时流程

1. 在开发电脑上预先建立现有 SSH 会话。通过 HTTPS 重新读取 Google generate_204 的 Date 头，启用证书验证并使用带随机查询参数的新请求。记录请求前后的 UTC 时间和往返耗时。响应缺少有效 Date、存在缓存迹象或往返耗时超过 1 秒时重新取样。
2. 用新鲜样本校验开发电脑墙钟。确认一致后，在发送 SSH 命令前立即读取电脑当前 Unix 时间（保留小数秒），替换下方占位符。在 Xavier 执行第一条命令后，通过同一 SSH 会话读取 date +%s.%N。用开发电脑发送前和收到响应后的时间夹住远端读数。将 HTTPS 时间的整秒精度和请求延迟计入误差范围。仅在估计范围完全落入 ±2 秒时记录验收通过。
3. 若同时获得 RTC 写入授权，且已确认 rtc1 仍是本次启动选用的 RTC，执行余下三条命令并核对读回值。

   ~~~bash
   sudo date -u -s '@<本次实时读取的 Unix 时间>'
   sudo hwclock --show --utc --rtc /dev/rtc1
   sudo hwclock --systohc --utc --noadjfile --rtc /dev/rtc1
   sudo hwclock --show --utc --rtc /dev/rtc1
   ~~~

单次校时后继续记录 chrony 同步状态。时钟变更出错时，重新取可信时间并纠正系统及已写入的 RTC。若系统时钟写入成功而 RTC 写入失败，保留系统正确时间并记录失败，待检查 RTC 路径后重试。

## ROS1 时间戳验证

主动验证中仅订阅已有话题，没有发布 ROS 消息。`/tf`、彩色图、深度图、激光雷达点云的抽样 `header.stamp` 均落在 2018 年并接近系统当前时间。这支持“ROS 消费系统时间”判断，但当前日期正确性未通过。激光雷达使用现场发现的 `/rslidar_points` 话题。D435i 型号标识未由本次设备查询单独确认，报告按已运行的 RealSense 相机话题记录。

2026-11-18 通过 ROS Master 的 `getSystemState` 和 `lookupNode` 核对发布者。彩色与深度图由 `/camera/realsense2_camera_manager` 发布，点云由 `/cloud_node` 发布，两者的节点地址均为本机 `ysc-desktop`（解析为 `127.0.1.1`）。动态 TF 发布者为相机管理器、`/velodyne_nodelet_manager` 和 `/map2odom_publisher`，后两者登记在本机 `127.0.0.1`。检查时没有登记的 `/clock` 发布者。所检查的 TF、图像和点云发布者均在 Xavier 上，独立 ROS 主机间的时间偏差仍为 **NOT TESTED**。传感器硬件时钟到主机时钟的映射也尚未独立验证。修复系统时间后需重复订阅采样，验收最新消息的绝对时间戳。

## 授权后的操作及复测

1. Xavier 校时前为 2018-01-29 01:04:22 +08:00。开发机通过 TLS 校验的 Google generate_204 取得实时 UTC，并向已认证的 SSH 会话传入新鲜时间。执行 sudo date -u -s '@1795009249.207998'，系统切换至 2026-11-18 21:40:49 +08:00。记录的数值仅供追溯。
2. 第一次误差复测把 SSH 命令启动延迟计入测量，区间为 −0.210 至 +2.993 秒，暂缓写 RTC。随后用预先打开的 SSH 通道连续采样，结合三次 HTTPS Date 响应的整秒精度和往返时间计算交集，估计 Xavier 对参考 UTC 的偏差为 −0.050 至 +0.700 秒，符合 ±2 秒标准。
3. 确认 hctosys=1 且 /dev/rtc 解析为 /dev/rtc1 后，读取 rtc1 旧值（2000-01-01 10:06:53.914859 +08:00），执行 sudo hwclock --systohc --utc --noadjfile --rtc /dev/rtc1。rtc1 读回 2026-11-18 21:41:20.062463 +08:00。rtc0 随后也读到 2026-11-18 21:41:20.567530 +08:00，本次显式写入命令只指定了 rtc1，两者关联仍待核实。
4. 校时前后 boot_id 均为 9f3ff0be-8e02-4eee-a1db-82a04b440c40。chrony 仍有 0 个源，Leap status 为 Not synchronised。21:42:15 再运行时钟检查时，系统和 RTC 仍相符。脚本因在线 NTP 未同步返回 FAIL，退出码 2。
5. 回滚方式同离线流程。若校时偶发错误，重新从可信 UTC 纠正系统时间和已经写入的 RTC。此次使用 --noadjfile，未编辑授时、RTC 或 ROS 配置文件。

### 校时后 ROS1 采样

USB 设备描述为 Intel(R) RealSense(TM) Depth Camera 435i。ROS 使用系统时钟（/use_sim_time=false），没有 /clock 发布者。以下比较接收时的 Xavier 系统时间与消息 stamp，采样约 7 秒。

| 话题或动态 TF | 样本数 | 接收时间减 stamp |
| --- | ---: | ---: |
| /camera/color/image_raw | 208 | 1.8–49.2 ms |
| /camera/depth/image_rect_raw | 209 | 9.8–48.6 ms |
| /rslidar_points | 70 | 9.6–42.3 ms |
| map → odom | 70 | 1.1–8.5 ms |
| odom → base_link | 70 | 65.0–201.4 ms |
| odom → keyframe | 70 | 64.8–201.1 ms |

重启前的 697 个样本均使用校准后的日期，时间戳与接收时间的差值未超过 2 秒。该差值包含采集、计算和传输延迟。重启后的复测见下文。既有节点的长期 TF 缓存行为为 NOT TESTED。

## 持久化和剩余验收

| 验收项 | 状态 | 说明 |
| --- | --- | --- |
| 系统时间正确且误差 ≤2 秒 | PASS | 校时后估算偏差为 −0.050 至 +0.700 秒 |
| 时区 | 已验证 | Asia/Shanghai |
| NTP 真实同步 | FAIL | chrony 运行但未同步，网络无默认路由 |
| RTC 当前硬件时钟状态 | 已验证 | 两者初始日期为 2000-01-01，写入 rtc1 后两者均读回 2026 年 |
| RTC 断电保持能力 | NOT TESTED | 软件重启已验证。待现场完全断开 Xavier 主供电后复测 |
| ROS 时间来源 | 已验证 | `/use_sim_time=false`，使用系统时间 |
| TF 时间戳 | PASS（动态 TF 样本） | 校时后和重启后分别验证 210 个变换 |
| 相机与激光雷达时间戳 | PASS（本次样本） | 重启后验证 D435i 彩色与深度图共 418 帧，雷达点云 69 帧 |
| 跨 ROS 主机偏差 | NOT TESTED | 需要其他节点的只读时钟和同步状态 |
| 重启后从 RTC 恢复系统时间 | PASS | boot ID 已变化，内核从 rtc1 读到正确日期，复测偏差为 −0.734 至 −0.018 秒 |
| 重启后自动 NTP 同步 | FAIL（当前网络） | chrony 已自动运行，但仍为 0 个源且未同步。在线场景为 NOT TESTED |

检查脚本位于 [`scripts/check_xavier_time.sh`](../../scripts/check_xavier_time.sh)。它只读检查系统时间、时区、chrony/timesyncd 状态、所选 RTC、ROS master 与 `/use_sim_time`，不会自动校时。本次通过 SSH 将脚本内容送入 Xavier 的 Bash 执行，没有在 Xavier 上安装或保存脚本。结果为 `NTP_SYNC_STATUS=UNSYNCHRONIZED`、RTC 与系统时钟相差 `570466680s`、`ROS_TIME_STATUS=SYSTEM_TIME`、`RESULT=FAIL`，退出码为 2。将脚本复制到 Xavier 后，可执行 `bash scripts/check_xavier_time.sh`。退出码 0 表示 PASS，1 表示 WARN，2 表示 FAIL。

ROS 启动架构没有修改，因此检查脚本尚未接入 ROS 启动前置流程。可在操作员启动 ROS 前手动运行；若要自动门控启动，需要另行授权修改启动流程。

启动 ROS 前可用 `bash scripts/check_xavier_time.sh --before-ros`。此模式跳过 ROS 查询，仍检查系统时间、NTP 和 RTC。chrony 运行时，脚本要求 `Leap status: Normal` 且已选中网络时间源才报告同步。2026-11-18 通过 SSH 直接运行脚本的两种模式，Xavier 均返回 `RESULT=FAIL`、退出码 2，chrony 未同步，系统时间仍为 2018 年。常规模式确认 `/use_sim_time=false`。本次脚本以普通账户执行，RTC 信息来自 sysfs，特权读数见上文。

### 重启验收记录与复测流程

重启前记录于 2026-11-18 21:43:59 +08:00，boot ID 为 9f3ff0be-8e02-4eee-a1db-82a04b440c40，系统和两个 RTC 的 UTC 日期、时间均一致。chrony 仍未同步，时间源数为 0。修复前的启动日志显示内核曾从 c2a0000.rtc 读取 2000-01-01 01:00:14 UTC，比首次观察到的系统日期更早。

经授权执行 sudo /bin/systemctl reboot，退出码为 0。SSH 初次重试窗口内出现拒绝连接或超时。重新连接成功后，boot ID 为 e21b9813-fd22-4926-afe7-c58def3dac33，确认完成新一轮启动。内核日志记录 tegra_rtc c2a0000.rtc 将系统时钟设为 2026-11-18 13:46:08 UTC。首份 SSH 快照显示系统时间 13:46:46 UTC，rtc0 为 13:46:46，rtc1 为 13:46:45。以带随机查询参数的 HTTPS Date 和已打开的 SSH 通道重新采样后，估计系统 UTC 偏差为 −0.734 至 −0.018 秒，符合 ±2 秒验收标准。

重启后 chrony 为 active，仍无源、未同步，路由仍无默认出口。ROS Master 已运行。重启后没有设置 /use_sim_time，ROS 默认使用系统时间，未发现 /clock。ROS 节点清单显示厂商桥、Dispatch 和跟踪节点已启动，TF、D435i 图像和雷达点云话题未注册发布者，7 秒采样无消息，重启后的传感器与 TF 时间戳验收为 NOT TESTED。主电源断开后的保时能力须另行验证。


- 授权重启前，保存 /proc/sys/kernel/random/boot_id、系统 UTC、两个 RTC 读数、chronyc tracking 和 chronyc -n sources。
- 经授权重启后，SSH 恢复时立即记录同一组数据，确认 boot_id 已变化，再运行检查脚本。若有 NTP，等待 chrony 选中实际网络源，确认 Leap status 为 Normal，再按 2 秒误差标准验收。离线启动时比较 RTC 和系统时间与新鲜参考，并单独记录 NTP 不可用。
- ROS 已运行时，复测 /use_sim_time 和运行中的 TF、相机与雷达话题，从各发布节点采集新消息，与接收时的系统时间比较。连续检查新消息是否仍使用旧时间戳，并单独记录 TF 查询错误及跨主机偏差。若要验证备用电源，需另做主电源断开后的冷启动试验。


后续只读复查到 4 个未解析的 chrony 源，IPv4 只有直连和链路本地路由，IPv6 只有链路本地路由。chrony 启动日志确认进程正常拉起。当前受限的是可达授时源。若现场提供同网段、已同步的 NTP 服务，先从 Xavier 对该地址验证 UDP/123 的有效响应，再展示 chrony 配置变更和回滚步骤供授权。持续授时要求该局域网服务在 Xavier 启动后可用。

现场复跑检查脚本确认系统时间为 2026-11-18 21:48:41 CST，rtc1 UTC 比系统显示早约 1 秒，ROS 默认使用系统时钟。脚本仍以 FAIL 拒绝将未同步的 chrony 计为通过。TF、相机及雷达话题在此次复查仍未出现。

21:50 后再次复查，相关节点已运行，`/use_sim_time` 已显式设置为 `false`。分别被动采样约 7 秒，重启后的动态 TF、D435i 和雷达时间戳验收通过。本次操作仅订阅既有话题。

| 话题或动态 TF | 样本 | 接收时间减 stamp |
| --- | ---: | ---: |
| `/rslidar_points` | 69 | 8.4–29.3 ms |
| map → odom | 70 | 1.0–19.8 ms |
| odom → base_link | 70 | 59.5–142.3 ms |
| odom → keyframe | 70 | 59.3–140.6 ms |
| `/camera/color/image_raw` | 209 | 9.6–55.5 ms |
| `/camera/depth/image_rect_raw` | 209 | 10.1–41.2 ms |

697 个样本均未出现超过 2 秒的差值，各序列的时间戳均无重复。21:52:30 复查时，chrony 仍无可用源，IPv4 仍无默认路由。

## 局域网连续授时方案（待授权）

开发电脑的三个公网 NTP 查询均收到了可关联请求、未标记失步且层级有效的响应，分别来自 `time.google.com`、`time.cloudflare.com` 和 `ntp.ubuntu.com`。Windows 自带 W32Time 此刻仍报未同步，其上游为 `time.windows.com,0x9`，NTP 服务端提供程序 `Enabled=0`。系统虽然占用 UDP/123，但此前从 Xavier 发送的 NTP 请求未得到响应。开发电脑机器人 WLAN 地址 `192.168.1.200` 为手工配置，当前 Codex 进程没有 Windows 管理员令牌。

如果现场没有独立 NTP 服务器，可在获准的管理员会话中使用下列变更。先备份 W32Time 配置和核对防火墙现状，再运行 `w32tm /config /manualpeerlist:"time.cloudflare.com,0x8" /syncfromflags:manual /update` 与 `w32tm /resync /rediscover`。仅当 Windows 报告已同步到上游时，才启用 Windows NTP Server 提供程序，重新加载 W32Time，并根据防火墙现状仅允许 Xavier 的 `192.168.1.103` 访问机器人 WLAN 地址的 UDP/123。随后从 Xavier 验证有效响应，确认上游和客户端都能实际同步。Windows 的注册表、服务及防火墙变更需要单独授权。[Microsoft W32Time 工具与设置](https://learn.microsoft.com/windows-server/networking/windows-time-service/windows-time-service-tools-and-settings)

Xavier 侧仅在验证局域网源之后备份 `/etc/chrony/chrony.conf`，加入 `server 192.168.1.200 iburst`，执行 `sudo systemctl restart chrony`。验收须看到 `chronyc -n sources` 选择该源、`chronyc tracking` 为 Normal，并重新核验 UTC 偏差不超过 2 秒。回滚时恢复 chrony 配置备份并重启 chrony，删除本次新增的 Windows 防火墙规则，恢复 W32Time 备份并重新加载服务。此方案依赖开发电脑在机器人启动后持续在线。若已有独立、已同步且可达的局域网 NTP 服务，可用其地址作为 chrony 的候选源。

## 尚需授权或硬件检查

- 若要 chrony 在线同步，需给 Xavier 提供可达的 NTP 路径或局域网 NTP 服务。若仅需单次校时，已有一次 HTTPS Date 头与开发电脑时间同秒的核验，可在明确授权后重新读取新鲜 HTTPS 时间头并用于校时。Windows 开发电脑当前没有运行可响应 Xavier 的 NTP 服务。
- 已完成授权的一次性校时和 rtc1 写入。chrony 恢复仍需可达的 NTP 源。
- 现场检查 RTC 备用电池/超级电容及其供电。只有写入并等待后读取仍回到 2000 年，才能进一步确认保持故障。
- Lite2 本地手册没有 RTC 载板电路资料；维修前确认实机板卡与 P3509 参考设计及 D4/R222 焊接状态一致，再决定电池处理方式。
- 已验证热重启后恢复正确系统时间，并在发布节点恢复后通过 TF、相机与雷达的时间戳抽样复测。
