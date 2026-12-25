# Go2 无线工作 → 新机械臂项目的 Codex 交接

交接日期：2026-11-11。目标机械臂：AgileX PiPER-L + 原厂夹爪 + D435i。
这份文件交接通信层，不修改另一对话已经开发的机械臂控制、姿态或标定。

> 2026-11-13迁移核对更新：开发机DHCP已变为`.111`，板端无线仍`.117`。
> 本次启动仍复现网卡晚于45秒枚举、CCM报`No such device (-19)`；用户通过有线上行复用现有服务后恢复关联。
> 两端`/opt/go2-wireless/routing.json`与仓库配置均已对齐`.111`，无线回程/路由/中继基础检查通过，未重装Wi-Fi。
> 同轮15秒被动DDS收到302条Sport、52帧点云，最大点云空档5.58秒，连续性未通过；有线上行仍连接，不能视为纯无线或三轮验收。
> 板端目前尚无PiPER项目，宿主Python3.8/Foxy缺其依赖，can0为DOWN，时钟回到1970年未同步。
> 新入口、命令及未部署边界见`manipulation/piper_l/docs/GO2_OPERATOR_MANUAL_CN.md`。下文`.110`及旧boot_id为历史记录，不作为当前配置。

### 2026-11-13 地址变化后的只读补充

本次开发机 wlp4s0 实际地址已变为 `192.168.123.111/24`，仓库 routing.json 仍写 `.110`。
只读连接板端旧无线 `.117` 和有线 `.18` 均返回 No route to host；本机对应邻居条目为 FAILED，
主机名 ubuntu.local 发现也超时。因此目前不能确认板端无线 IPv4，不能据此断言 Go2 未开机。
可能需要经路由器 DHCP 客户端列表按网卡 MAC `90:de:80:4e:33:b7` 查找，或恢复有线上行后查询。
Wi-Fi 关联配置已保存，但地址变化后的自动发现、路由和规则自适应尚未完成；旧 IP 不能当作永久地址。
查明实际地址后须核对两端定向路由、规则、发现中继及配置副本，不能仅替换 SSH 地址。
本次未修改已保存 Wi-Fi 配置、未重装服务、未发送任何机器人或机械臂运动命令。

## 1. 先判断是否真的需要迁移文件

当前工作目录：`/home/liuzeqi/EAI/main/Go2_Codebase`。
如果另一对话也使用这个工作目录，文件已经共享，不需要重新复制、覆盖仓库或重写无线代码。
另一 Codex 只需读本文件、核对文件内容和机器上实际服务，再接入其任务启动程序。
如果使用不同 worktree、分支或电脑，使用附带的无线源码快照，先解压到临时目录逐项比较再合并。
不要直接覆盖新机械臂项目；不要提交整个脏工作区。当前无线文件中有未跟踪文件，不能仅假定 git 分支里已有。

源码快照不等于已经提交的 Git 补丁，也不包含板端安装状态、Wi-Fi 密码或内核模块二进制。

## 2. 实际网络结构及配置

| 对象 | 已核实配置 | 接入时注意 |
| --- | --- | --- |
| 开发机 | `192.168.123.110`，`wlp4s0` | 地址变化会使定向规则失效，需同步配置 |
| 扩展板有线管理 | `lzq@192.168.123.18`，`eth0` | 保留为初装/恢复通道；eth0 同时连接狗内部，不能禁用 |
| 扩展板无线管理 | `lzq@192.168.123.117`，`wlan0` | 当前为 DHCP，建议路由器做地址保留；不是新的固定硬件地址 |
| USB 网卡 | MT7612U，`mt76x2u`，MAC `90:de:80:4e:33:b7` | 商品 AC1300 字样不能替代芯片/驱动检查 |
| 房间 Wi-Fi | `Xiaomi_2E15`，BSSID `A4:A9:30:B7:4F:49`，5180 MHz | 凭据只由板端 NetworkManager 保存，绝不放进代码/聊天 |
| Go2 内部控制板 | `192.168.123.161` | 仍通过 eth0 访问；不能把它替换成无线 IP |
| ROS | 开发机 Humble，CycloneDDS，Domain 0 | 新机械臂若使用其他 DDS 实现，不要强行套用 Cyclone XML |

配置源：`integration/hardware/wifi/routing.json`。
正式部署副本：两台机器各自的 `/opt/go2-wireless/routing.json`，编辑仓库配置不会自动同步已安装副本。

电脑到 .161 的单主机路由经 .117；板端到电脑走 wlan0，并以精确代理 ARP 和端点 UDP/ICMP 规则提供回程。
DDS 另外使用 SPDP 发现中继，应用数据仍走路由。没有 NAT、子网级转发例外、默认网关替换或 eth0 禁用。
单改 SSH 地址不够；SSH 通不等于 Go2 的 DDS 状态、雷达、定位及运动控制已经验收。

## 3. 已实现的代码入口

| 文件 | 用途 |
| --- | --- |
| `integration/run_wireless_setup.sh` | 一次性安装，两端分别执行；板端使用有线恢复路径 |
| `integration/run_wireless_ready.sh` | `start / check / stop`，准备及诊断通信，不启动任务 |
| `integration/run_wireless_preflight.sh` + `wireless_preflight.py` | 只读检查无线地址、5GHz、回程、CPU CCM |
| `integration/run_wireless_sensor_check.sh` | 被动订阅状态、点云和雷达自身状态，报告新鲜度与最大空档 |
| `integration/config/cyclonedds_wireless.xml` | 正式无线 Cyclone 配置，发现中继地址 .117:17400 |
| `integration/hardware/wifi/boot_ccm.py` | 加密准备、模块哈希及已知向量校验、有界等待网卡枚举 |
| 同目录 `routing_lease.py` | 精确路由、代理 ARP、转发规则及回退；systemd 常驻模式 |
| 同目录 `spdp_discovery_relay.py` | 学习电脑参与者端口，只转发 SPDP 发现，不接收应用 DATA |
| 同目录 `install_runtime.py / update_runtime.py / uninstall_runtime.py` | 正式通信服务的安装、备份更新及精确撤销 |
| 同目录 `ccm_cpu_priority/` | 匹配板端内核的 CPU CCM 模块构建源码及自测源码 |

同目录其余 `*probe* / *test* / connect_5g_attended.py` 等为诊断或历史限时实验，
不能作为日常启动依赖，不应从历史 `/tmp` 路径恢复一套平行服务。
相机并发诊断脚本依赖原仓库 `integration/network_rgbd_source.py`，它不属于独立无线运行时，
不要为了迁移一个诊断脚本而覆盖另一分支的视觉实现。

## 4. 两端已经部署的内容

板端 `/opt/go2-wireless` 和 `/etc/systemd/system` 中已经有：

1. `go2-wireless-ccm.service`：等待 USB 网卡就绪、校验 CPU 加密模块。
2. `go2-wireless-link.service`：激活 NetworkManager profile `go2-trash-5g`。
3. `go2-wireless-board-routing.service`：单主机路由、精确代理 ARP 和转发。
4. `go2-wireless-discovery.service`：发现中继。
5. `go2-wireless.target`：已启用开机通信，不启动 D1/PiPER/导航/运动。

开发机已部署 `go2-wireless-laptop-routing.service`，由 `run_wireless_ready.sh start` 启动。
板端 profile 自身 `autoconnect=no` 是有意设置，由通信 target 确保先校验加密、再关联 Wi-Fi。
不要单独改成自动关联，绕过启动顺序。

CPU CCM 的特殊处理针对当前 `5.10.104-tegra`，不覆盖系统安装模块，不替换内核/设备树。
二进制在板端 `/opt/go2-wireless/aes-ce-ccm.ko` 和 `go2_ccm_selftest.ko`；源码在上述构建目录。
同一台板端不必迁移或重装二进制；换板/换内核必须重新构建、审查哈希并测试，不能照搬旧模块。
模块自测包括 RFC3610 加密、解密、篡改拒绝；不能只看 `/proc/crypto` 的 selftest 文本判断完成。

## 5. 验证事实与未完成项：不能把这些混为一谈

**已经观察到：**

- 拔掉上行网线后，.117 SSH、经板端访问 .161 和 DDS 发现可以工作。
- 一轮20秒测试收到400条 Go2 状态和136帧点云，但这不代表长时间连续性合格。
- 前相机与 DDS 并发测试40秒收到117帧、约2.91 FPS，解码错误/重复帧/时间倒退均0。
  原报告总判定仍 false，因为已有目标为至少3.5 FPS；不改写这个结果。
- 正式配置已安装。用户重启后发现启动早于 USB 枚举，日志明确为 `No such device (-19)`。
  修复已经部署：等待 NetworkManager、最长45秒等待网卡，服务超时90秒；当前手动启动后服务均 active。
- `boot_id=d312c008-741e-450d-b55d-6085bcf4da61` 是这次重启记录，不应用作未来会话的常量。

**尚未完成或存在限制：**

- 枚举等待修复部署后，尚未再次整机重启证明全自动恢复；不能称作开机验收完成。
- 原始点云曾出现3–6秒空档。强制只走内部eth0的受限 Humble 订阅对照也复现；
  这只能说明不必跨无线也会出现，不能单独断言雷达硬件损坏或断定所有无线因素已排除。
- 4MB接收缓冲对照60秒的接收缓冲丢包增量为0，但仍有5.76秒空档；试验无效，
  临时 rmem_max 已恢复212992，不纳入永久调参。
- 宿主旧 Foxy 诊断器曾发生 OOM。已停用，后续只使用无设备/无特权、512MB上限的隔离 Humble 诊断容器。
  这些诊断容器均已退出，不是正在运行的机械臂后端。
- 没有完成新的无线三轮行走验收，没有完成新机械臂与无线并发的实机验收。

用户已确认：以前有线任务成功跑通过。**接下来优先做相同项目/场景的有线与无线对照，
不要求把所有同样出现在有线的旧问题都先消除。保留既有断流停车保护，不伪造新鲜数据。**

特别注意：`run_wireless_ready.sh start` 当前包含严格诊断（点云最大空档须小于1秒），
它可能因上述空档以非零退出，不能当成已经验收的一键任务入口。
接入时应分清基础网络准备、诊断报告、原任务已有的安全门槛；不能忽略退出码硬启任务，
也不能无分析地把新增诊断标准当成旧有线流程原本的启动条件。

## 6. 给新机械臂项目的具体接入任务

1. 先只读核对同一工作区的改动、两端安装内容及设备实际状态，不重复安装或覆盖配置。
2. 把通信准备接到项目“开机准备”阶段，之后才检查相机、定位、控制权和 PiPER；
   上电联网本身绝不启动行走/机械臂。
3. 让 SSH、相机源、部署和任务子进程使用显式的无线板端地址，并核实主机密钥身份。
   `.18` 是旧 SSH 身份，临时无线连接使用 `HostKeyAlias=192.168.123.18` 核对同一设备；
   不使用 `StrictHostKeyChecking=no` 或删除 known_hosts 绕过校验。
4. 在每个真正运行 CycloneDDS 的子进程中，先 source 原 ROS/setup，再设置无线 URI。
   原 `unitree_ros2/setup.sh` 会覆盖 `CYCLONEDDS_URI`，仅在最外层 export 不足。
   ROS_DOMAIN_ID=0、接口 wlp4s0；PiPER 后端若采用 FastDDS/CAN，应分别适配，不机械套用配置。
5. 审查现有 `run_three_object_mission.sh` 的 `.18` 常量，以及
   `run_integrated_real_task.sh` 中 `GO2_BOARD_HOST / GO2_NAV_SETUP` 的旧内部传值。
   `three_object_mission.py` 的 `--board-host` 当前主要用于清理；不能假定它已传给全部子进程。
   后续接入按仓库规则用显式 CLI/集中配置传递，不要求操作者设置一串环境变量。
6. 机械臂接新 PiPER 后端，保留它自己的 CAN、夹爪、标定、几何及状态机。
   不复用 D1 的机械参数、固定腕演示、关节角或 D1 恢复命令。
7. 日常一条项目启动命令应覆盖通信准备→相机→定位→机械臂检查→任务；
   同时有只准备不运动、状态查看、停止和恢复命令，手册注明首次安装与日常操作的区别。
8. 验收顺序：离线检查→静止联网/双相机/新臂通信→断线安全→低速单段→三轮。
   真实运动、机械臂初始化及归位须获取当次现场条件确认；本交接文件不是新的运动许可。

## 7. 相关文档和可重复检查

详细过程：`docs/WIRELESS_OPERATOR_WORKFLOW_CN.md`。
工作区测试：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase
python3 -m pytest -q \
  integration/tests/test_wireless_boot_wait.py \
  integration/tests/test_wireless_runtime_units.py \
  integration/tests/test_wireless_preflight.py \
  integration/tests/test_routing_lease.py \
  integration/tests/test_spdp_discovery_relay.py \
  integration/tests/test_spdp_test_relay.py
```

18项已通过。这些是离线验证，不替代上述真机验收。
