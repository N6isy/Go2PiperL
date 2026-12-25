# 2026-10-22 扩展坞、双 D435i、MT7612U 静止检查

## 范围与现场接法

用户确认 Go2 重启，两台相机和 AC1300 网卡接扩展坞；随后确认网卡芯片为先前购买的 MT7612U，扩展坞上行接 Go2 **左侧 Type-C**，**没有独立供电**。扩展坞型号、上行线规格与端口布线未取得。

首次板端 .18 无法邻居解析，SSH 报 No route to host；电脑连接 Xiaomi_2E15、路由器 .1 ping 2/2 正常。用户重新插回扩展板到路由器的原上行网线后恢复 SSH。不能把此次连接失败归因为 USB 网卡或相机故障。

本次未启动 D1、MoveIt、Go2 行走/姿态或三轮任务，未修改网络地址/连接配置/驱动/固件/设备树。仅扫描 Wi-Fi，没有关联 AP；相机短测仅在 /tmp 编译临时无 ROS 的程序，取流完毕已停止。

## 实际 USB 枚举

```text
tegra-xusb
├─ USB3 root: 10000M，空
└─ USB2 root: 480M
   └─ 1-3 Genesys 05e3:0610 四口 Hub，480M
      ├─ port 1 D435i 8086:0b3a，480M
      ├─ port 2 D435i 8086:0b3a，480M
      ├─ port 3 MT7612U 0e8d:7612，mt76x2u，480M
      └─ port 4 RTL8153 0bda:8153，r8152，480M
```

MT7612U 的 lsusb 数据库名称显示 USB2.1 Hub，但其 interface 绑定 mt76x2u、出现 wlan0 且能够扫描 AP，不能因此把该网卡误判为一个额外 Hub。

两台相机 SDK USB descriptor 均为 2.1。当前 Type-C→扩展坞上行仍是 USB2，多设备共享；不能因 Type-C 外形或根总线 10000M 就声称已恢复 USB3。结合历史右侧 USB-A 上已知 USB3 SSD 也只枚举 480M 的证据，仍需载板/端口/上行线/Hub 的交叉验证，**不能直接断言载板损坏或只怪相机线**。

## 网卡

- 内核 5.10.104-tegra，原生 mt76x2u 已自动绑定。
- firmware 声明的 mt7662.bin、mt7662_rom_patch.bin 存在；rfkill 无软/硬屏蔽。
- wlan0 已出现，当前未关联 AP、没有无线 IP。
- 扫描到 Xiaomi_2E15：2412 MHz 与 5180 MHz，信号均显示 100；这是现场扫描数值，不是吞吐或独立无线验收。
- 有线仍为 eth0=192.168.123.18，到内部 .161 的路由仍走 eth0。
- 普通账号读取 dmesg 被内核权限拒绝；未绕过权限、未读取完整内核错误历史。

AC1300 为产品等级名称，不能替代芯片、实际无线协商或吞吐。本次芯片/驱动正常，但尚未验证无线关联、重连、双相机网络传输、DDS 发现或断线停车。

## 双相机并发短测

临时程序来源：`integration/orin/diagnose_rgbd_hub.cpp`。使用已有 /opt/ros/noetic 中 librealsense2 2.50，不安装/升级 SDK。该程序没有 ROS、CAN 或机械臂/机身控制。

设置：两台同时 RGB8 640×480、Z16 640×480、15 FPS；启动后 2 秒预热，再统计 30 秒。SDK 从原生格式到 RGB8 的转换不代表 USB 上直接使用未压缩 RGB8。计数为含彩色和深度的 frameset，时间/重复检查针对深度源。没有额外测试 IMU、align、视觉推理、页面、网传或全部任务并发。

| 相机序列号 | 固件 | RGB-D 对 | 实际帧率 | 最大到达间隔 | 最大深度源时差 | 深度重复/倒退 |
| --- | --- | --- | --- | --- | --- | --- |
| 233622079350（旧腕部配置） | 05.17.03.10 | 449 | 14.9655 FPS | 70.9351 ms | 67.3601 ms | 0 / 0 |
| 243222071711 | 05.17.00.10 | 450 | 14.9988 FPS | 67.7486 ms | 67.5583 ms | 0 / 0 |

采集窗口 30.0024 s，程序退出码 0，输出 `CAMERA_ONLY_STREAMS_STOPPED overall_pass=true`。短测通过不等于证明电源瞬态/余量合格、USB3 恢复或三轮任务长期稳定。当前全部由主机供电，实际电压/电流未测，不能仅因“无独立供电”认定供电不足。

板端相机诊断文件仅在 /tmp：`go2_diagnose_rgbd_hub_20261022.cpp` 和同名无扩展名二进制；没有替换正式 streamer 或启动控制容器。首次编译链接路径少一层 aarch64-linux-gnu，未启动任何流；修正为现有构建脚本的路径后测试通过。这是临时诊断构建问题，不是相机硬件故障。

## 下一步

### 2026-10-23 右侧 USB-A 直插对照

无外设基线 SSH 正常，boot_id `97b72559-2a5f-42d5-9e2c-64e04b94dea1`，复位码 SYS_RESET_N，可用内存 14275 MiB、swap 0。网卡随后直插 USB `1-2`，mt76x2u 正常绑定，仍为 480M；无 Hub、无相机，机械臂断电。插入后 SSH 与启动编号正常，未关联。实时日志中的约 98 秒 USB 断开/-71/xHCI 警告早于本次约 346 秒重新插入，不能混为本次插入故障。

直插关联 5 GHz 的开发机日志 `/tmp/go2_wifi_direct_connect_20261023.log`：约 505 秒 `authenticated`、AssocResp status=0、`associated`、`link becomes ready` 后无新的内核输出，未出现 WIFI TEST READY。随后有线 .18 SSH 超时、ping 3/3 丢失，最后 No route to host；截至此记录尚未恢复读取新 boot_id，不能声称本轮看门狗复位已确认。单网卡直插也复现关联后失联，排除“必须有扩展坞/双相机并发才能触发”，但仍未取得本机卡死栈，不能直接判为网卡硬件坏。

后续恢复读取到新 boot_id `74c39e9f-fb09-414e-8060-48e2d891d60d`、复位原因 BCCPLEXWDT，确认直插关联也造成看门狗复位。`/proc/crypto` 的 ccm(aes) 仅见 ccm-aes-tegra，优先级 1000；现成 aes-ce-ccm.ko 未加载，CPU 优先级原本为 300。CONFIG_CRYPTO_USER 未启用，不能用 netlink 临时改优先级；CONFIG_CRYPTO_MANAGER_DISABLE_TESTS=y，不能把 selftest passed 字段当作已运行测试。

已准备并板端编译 `hardware/wifi/ccm_cpu_priority/`：Linux v5.10 官方 CPU CCM，仅优先级改为 2000，外加独立 RFC3610 加密/解密/篡改拒绝测试模块与带 idle/hash/boot guard 的有人值守准备工具。编译退出 0、vermagic 匹配（时钟异常产生 clock-skew 警告），3 项 Python 单测通过；没有 modules_install 或持久化配置。已打开 sudo 准备终端等用户输入密码，日志 `/tmp/go2_ccm_cpu_prepare_20261023.log`；此条写入时尚未确认模块加载或向量自测成功，更未确认 Wi-Fi 修复。详细范围与回退见该目录 README_CN.md。

随后现场 sudo 准备已完成：`GO2_CCM_SELFTEST PASS`、`CPU_CCM_TEMPORARY_READY` 均出现。再次只读核对默认唯一最高优先级为 CPU `ccm-aes-ce=2000`，原 `ccm-aes-tegra=1000` 保留且 refcnt=1；boot_id 未变。状态文件为 `/tmp/go2_ccm_cpu_xcloyiy2.json`。模块哈希 CPU `4a822bb98197d86f487b9a6999af993537d683990256bc9c3f0cd222d36cbeac`，测试模块 `6d469eda66a54b52db13daf99467e5ab63c0dc8f282a2b32113e9f5e0c522bfa`。外部未签名模块触发内核 taint 提示是预期限制，未持久安装。已准备新 profile `go2-wifi-cpuccm-20261023` 的交互关联验证，并启用 `--require-cpu-ccm` guard；截至本条只确认加密已知答案自测，不提前宣称无线连接修复。后续连接日志 `/tmp/go2_wifi_cpuccm_connect_20261023.log`。

后续关联已成功：DHCP .117、5180 MHz，实际无线 SSH 与双向各 32 MiB 传输完成，30 次和持续 180 次 ping 均全回；关联后超过 5 分钟 boot_id 不变，CPU CCM refcnt 增为3，Tegra仍1，内部 .161 路由保留 eth0。临时绕过已通过单网卡静止验证，尚未固化、未测双相机或拔线/DDS/运动。详细结果：[CPU CCM 临时绕过验证](WIFI_CCM_WORKAROUND_20261023_CN.md)。

检索到高度相似的 NVIDIA 论坛原始报告：<https://forums.developer.nvidia.com/t/mt76x2u-error-in-jetson-orin-nx/306399>，同 USB ID、Orin NX、5.10.120，关联完成后调用链经过 mac80211 CCMP → tegra_se_aes_ccm_decrypt 并崩溃，非 RT 内核也复现。这是下一步检查本机 `/proc/crypto` 和相应 Tegra SE 注册实现的候选方向，不是已证实本机同因；不盲目套用 6.1 专属 mt76 修补、不卸载加密模块、不禁用看门狗或降级无线安全。

### 后续无线关联阶段：非预期复位调查

用户授权保留有线关联 5 GHz；通过本机交互终端输入凭据，不在聊天或命令参数传密码。测试配置禁止无线默认路由和自动连接，未发送任何控制或复位命令。用户报告输入密码后没有后续，随后板端短暂不可达、运行时长重新从较小数值开始；用户明确没有手动重启。

恢复后读取 `/sys/devices/platform/c360000.pmc/reset_reason`，返回 **BCCPLEXWDT**。这指向 CPU 看门狗复位，但不能单凭复位码定位触发系统卡住的驱动或硬件。恢复后的 boot_id 为 `8d208f76-6b37-431a-8ba1-07712362b4aa`，两次采集期间保持一致。板端时钟跳到 1970，不能将其绝对日期当作真实事件日期。

首次 sudo 日志采集已完成，保存在开发机 `/tmp/go2_reset_evidence_20261022_retry.log`：没有持久化 journal，`journalctl -b -1` 无法取得上一启动周期，pstore 无文件；当前启动日志显示 mt76x2u 固件成功加载，未取得它导致复位的调用栈。NetworkManager 报新测试配置 `connection.type` 缺失，因此该文件并非消失，而是未被加载；尚未读取其内容，不将配置损坏直接判为复位原因。另有 Hub 的 RTL8153 网口补丁加载失败，与 MT7612U 无线固件应区别。当前依然全部走 480M USB2。

结论：无线关联、无线双相机并发尚未通过，不把此次写成供电不足、网卡损坏、密码错误或项目相机故障已确诊。发现磁盘 `/var/log/kern.log` 仍存在，正在补采复位前记录；在取得线索之前不自动重复关联、不升级驱动、不关闭看门狗。

补采完成：开发机 `/tmp/go2_reset_evidence_20261022_disk.log`，约 407 KiB，包含磁盘 kern.log 最后 3500 行。上一个启动周期记录 `SYS_RESET_N`，本次启动明确记录 `PMC reset source: BCCPLEXWDT`；但复位前没有保存 panic/lockup/调用栈，不能据此定位 mt76x2u。日志中的相机 UVC 重新探测发生在先前相机诊断附近，缺少进一步证据，不视为致因。当前没有取得 OOM 或 USB 过流触发该复位的证据。建议下一步保留原有线和 Hub，只移除两台相机的 USB 连接，先单独验证无线关联，之后再逐台加回相机；每一步实时将日志保存到开发机，并对照 boot_id/uptime，避免再次只剩重启后的日志。

隔离测试结果：用户拔除两台相机后，USB 拓扑仅剩 Hub、MT7612U 和 Hub 内置 RTL8153。通过新临时配置 `go2-wifi-isolated-20261022` 单独关联同一 5 GHz AP，用户输入密码后 SSH Broken pipe。随后实测 boot_id 从 `8d208f76-6b37-431a-8ba1-07712362b4aa` 变为 `1ffe29f0-b735-43a8-bed6-35a7cac5e06c`，运行时长归零，硬件复位码仍为 BCCPLEXWDT。因此双相机并发不是触发此次异常的必要条件，但尚不能区分无线驱动、USB 链路或电源因素。测试前内核实时读取器的 `--time-format raw` 不兼容板端 dmesg，错误退出，故本轮没有成功取得实时调用栈；这是诊断工具缺陷，已改为默认时间格式，并添加读取器失败即禁止后续关联的检查（仅本地编译验证，尚未再次实测）。暂不再次关联，先补采磁盘网络事件。

第二次复位后补采已完成，文件 `/tmp/go2_wifi_isolated_reset_20261022.log`，约 402 KiB。磁盘内核历史确认两次 BCCPLEXWDT，但未取得卡死栈；pstore 仍空。syslog 包含二进制字节，原 grep 仅报告 binary match，因此这一节不能声称已完整检查复位前网络事件；采集器已改 grep -aE（尚未再次采集）。复核板端同一 boot_id 连续运行 13 分钟、无线未连接、到 .161 仍走 eth0。建议下一步移除 Hub 变量，将 MT7612U 单独直插板端右侧 USB-A，保留原有线及相机断开；需用户完成物理改接后才继续测试，不再在原接法下无日志重复关联。

1. 取得 Hub 型号、上行接头/线照片，确认厂家数据规格、供电要求与 Type-C 主机口能力；本次不要求带电拆换线。
2. Wi-Fi 需操作者交互提供凭据，保留有线，单独关联 5 GHz、取得区别于有线的 IP，再验证内部控制路由。参考 `integration/hardware/wifi/README_CN.md`，不批量替换 eth0/.18。
3. 关联成功后，静止做无线链路+双相机+实际 DDS 的长时并发对照，观察源帧时差、资源和断流。不能把本地 USB 30 秒通过写成无线吞吐通过。
4. USB3 与供电诊断保持独立：Hub 接在 USB2 路径时增加独立供电不必然提升协商速度；是否需要独立供电应由规格和负载/电源对照判定。
