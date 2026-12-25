# MT7612U 关联卡死：CPU CCM 临时绕过验证

## 已得到的结论

原生 mt76x2u 能识别网卡，但原环境在 5 GHz 关联后多次失联/看门狗复位。
移除相机、移除 Hub、网卡直插仍可复现，所以不是双相机或扩展坞独有问题。
对照中仅将 CCM 默认实现从 Tegra SE 改为 CPU AES-CE 后，同一网卡、接口和 AP
已成功关联、取得 DHCP 地址并完成实际无线 SSH 和双向传输。
**证据强烈指向 Tegra SE CCM 与无线数据处理路径的兼容问题，但本机尚未取得完整卡死栈，
不把候选机制写成已完成源码级根因证明。**

## 修改与验证

- 没有改 AES/CCM 计算、认证标签、密钥或 Wi-Fi 安全等级。
- 使用 Linux v5.10 CPU CCM 原代码，仅 priority 300 → 2000；原硬件实现 1000 保留。
- 自测强制确认默认分配选中 CPU，并实跑 RFC3610 Packet Vector 1 加密、解密、错误标签拒绝。
- CPU 模块只从板端 `/tmp/go2_ccm_cpu_priority_20261023/aes-ce-ccm.ko` 加载到内存；
  无 modules_install、设备树、initramfs、开机服务改动。外部未签名模块会标记 kernel taint。
- 准备/连接保护工具共 9 项 pytest 通过。编译、自测通过不等同于全部任务验收。

## 实测数据（2026-10-23）

| 项目 | 结果 |
| --- | --- |
| 内核 | 5.10.104-tegra |
| 同一启动编号 | 74c39e9f-fb09-414e-8060-48e2d891d60d |
| 接法 | 网卡直插右 USB-A，USB 480M；无 Hub/相机，机械臂断电 |
| AP | Xiaomi_2E15，5180 MHz，BSSID A4:A9:30:B7:4F:49 |
| DHCP IP | 192.168.123.117（临时 DHCP 结果，不保证重启不变） |
| 无线 MAC | 90:de:80:4e:33:b7 |
| 关联后观察 | uptime 2518.97 → 2830.18，超过 5 分钟；boot_id 未变，SSH 可用 |
| 首轮 ping | 30/30 返回，0% 丢包；平均 18.922 ms，最大 62.880 ms |
| 持续 ping | 180/180 返回，0% 丢包；89.678 s，平均 14.031 ms，最大 92.892 ms |
| 板端 → 电脑 | 33,554,432 字节经无线 SSH，2.811 s，含 SSH 建连开销 |
| 电脑 → 板端 | 33,554,432 字节经无线 SSH，3.395 s，含 SSH 建连开销 |
| 实际通道 | 从 .117 回 .110 明确走 wlan0/table32122，wlan0 字节增长验证；并非有线代传 |
| 内部控制路由 | 到 .161 仍走 eth0，源 .18 |
| CCM 使用 | CPU priority2000/refcnt3；Tegra priority1000/refcnt1 |

吞吐为有限样本的 SSH 应用层传输，不能称为纯 TCP/iperf 峰值或长期带宽保证。
无线接口已有少量 dropped 计数，不是“所有层级零丢包”；30 次 ICMP 仅对应本轮样本。

## 当前状态与回退

### 后续扩展坞单网卡对照已通过

正常断开直插测试后，用户将 Hub 接左 Type-C，网卡位于 `1-3.2`，
Hub 内置 RTL8153 位于 `1-3.4`；无相机，USB 上行仍 480M。
CPU CCM 保留，boot_id 全程为上述同一值。使用新 profile
`go2-wifi-hub-cpuccm-20261023`（UUID a96d8166-5bb3-4a22-aabc-7fb30c6fe9e8），
重新取得 .117、5180 MHz。关联 uptime 5347.83 → 5778.91，超过 7 分钟未复位。

- 60/60 ICMP 返回，0% 丢包，平均 14.765 ms，最大 78.880 ms。
- 板端到电脑 32 MiB：3.715 s；电脑到板端 32 MiB：2.990 s（SSH，包含建连）。
- 实际回程明确 wlan0/table32122，接口字节增长支持真实无线传输；到内部 .161 仍为 eth0。
- 无线接口 errors=0，但累计 dropped=14，不宣称所有协议层零丢包。
- 日志 `/tmp/go2_wifi_hub_cpuccm_20261023.log`，ready state目录
  `/tmp/go2_wifi_attended_xyv6m0f7`，该连接临时路由仍受 15分钟生命周期限制。

直插测试的收尾还发现两项诊断工具问题，均与无线关联卡死区分：
普通用户 terminate root-owned sudo reader 抛 PermissionError，导致原临时路由未清；
随后 root 使用 Path.write_text 更新另一用户的 /tmp 文件受 protected_regular 阻止。
已改为先清理精确路由再处理读取器、元数据以原所有者更新；现场只读复核旧规则/路由
已清、Wi-Fi 已断开、CPU CCM 保留。相关离线测试现共 10 passed。
不能把工具收尾错误写成网络或机器人控制故障。

结论：CPU CCM 绕过在扩展坞单网卡接法下也通过静止短测。
下一步先只插前置相机、检查枚举，再做单相机取流；尚未开始相机并发验收。

随后前置相机接入：枚举序列号 243222071711，固件05.17.00.10，USB2.1；
无腕相机，CPU CCM 有效、boot_id 不变。独立无 ROS 相机诊断工具扩展
`--expected-cameras 1`（默认仍要求2台），实际60秒采集900对，14.9989 FPS，
最大到达间隔69.5088ms、最大深度源间隔67.6088ms、重复0/倒退0，程序退出0并停止流。
同期无线 ping120/120返回，平均11.226ms、最大61.996ms。
这是 USB采集＋无线连通对照，不是图像无线传输或5分钟并发验收。
本次旧连接到期后确认 ready=false、临时rule已清，无此前的PermissionError中断收尾。
正在准备 `go2-wifi-hub-camera-20261023` 的30分钟新窗口用于下一阶段真实图像无线传输。

这是临时静止对照，**不能现在拔原网线或直接运行三轮**。
CPU CCM 在本次启动有效；正常重启恢复原安装模块选择，不代表重启自动修复。
连接 profile `go2-wifi-cpuccm-20261023` 禁止自动连接、PSK 不保存、无线不抢默认路由。
临时路由只针对无线源 .117 到开发机 .110，连接脚本结束或超时（15分钟）后尝试删除。
无线连接本身未由脚本结束自动断开。下一阶段前重新核对 ready/路由，不直接假定 .117 仍可用。

准备状态 `/tmp/go2_ccm_cpu_xcloyiy2.json`（root所有），关联 ready
`/tmp/go2_wifi_attended_latest.json`。先结束测试并断开这个测试 profile，才可使用
`attended_prepare.py restore --confirm CPU_CCM_TEMPORARY --state <上述确切路径>`；
使用中模块不强制卸载，不跨 boot_id 操作。不清理/覆盖其他网络配置。

详细工具说明：[CPU CCM 对照说明](../hardware/wifi/ccm_cpu_priority/README_CN.md)。

## 还没验证

### 2026-11-05 恢复测试：必须保留的失败记录

上次中断前的真实图像无线长测并未通过：
`integration/output/wifi_ccm_20261023/front_wireless_300s.json` 显示收到706帧、
453848257字节、248.13秒时header等待超时，重复/源时间倒退为0，pass=false。
同时管理SSH失联，有线与无线地址随后均不可达。未取得该次复位后的boot_id或调用栈，
不能声称已证实又是看门狗，也不能把CPU CCM候选方案描述为完整修复。

今天用户已重启，无机械臂，左Type-C接Hub、网卡及一台D435i，原RJ45有线保留。
只读基线boot_id `9e99da25-fea6-4742-8819-b2ac2e299b22`，SYS_RESET_N，
5.10.104-tegra，eth0=.18、开发机=.110，无线未关联，Docker无运行容器。
USB仍480M，驱动mt76x2u/uvcvideo已绑定。CCM恢复为Tegra priority1000，
CPU临时模块未加载。重新在 `/tmp/go2_ccm_cpu_priority_20261105` 编译，vermagic匹配，
10项离线测试通过。准备终端只加载临时CPU CCM并做已知答案自测，不关联无线或启动控制；
日志 `/tmp/go2_ccm_cpu_prepare_20261105.log`。此记录写入时尚未确认本次加载/自测完成。

后续用户报告CPU_CCM_TEMPORARY_READY，已实际读取日志确认GO2_CCM_SELFTEST PASS，
再次通过/proc/crypto核实CPU优先级2000、Tegra1000、boot_id未变。无线未连接，无临时rule。
扫描确认原Xiaomi_2E15的36信道BSSID A4:A9:30:B7:4F:49仍存在，开发机仍为.110。
已准备本次新profile go2-wifi-hub-cpuccm-20261105 的有人值守关联窗口，
日志 `/tmp/go2_wifi_hub_cpuccm_20261105.log`；凭据仅交互输入，不取流或启动控制。
本条尚不代表本次无线关联已成功。

1. 更长时间稳定性、无线主动重连及恢复（不先持久化）。
2. 相机逐台加入、双相机实际编码和无线传输并发。
3. 拔已核实上行网线后的内部链路、DDS、页面以及断流保护。
4. CPU CCM 方案的持久化部署、开机顺序与回退（需另行实施）。
5. 有人看护的低速机器人任务；本次从未启动 Go2 或 D1 控制。

## 原始证据

- 开发机 `/tmp/go2_ccm_cpu_prepare_20261023.log`：加载和标准向量自测。
- 开发机 `/tmp/go2_wifi_cpuccm_connect_20261023.log`：关联过程与实时内核输出。
- 先前原环境直插关联：`/tmp/go2_wifi_direct_connect_20261023.log`。
- [相似 NVIDIA 论坛报告](https://forums.developer.nvidia.com/t/mt76x2u-error-in-jetson-orin-nx/306399)
  是候选机制依据，不代替本机调用栈；不套用其他内核版本补丁。
