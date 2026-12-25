# 2026-10-15：无线网卡、相机 USB 与更远前伸验证

最终状态：更远姿态已通过实时往返碰撞规划和单次空载演示，用户确认无接触、距离合适，已切换为三轮放置默认；详见第 7 节。新的默认尚未重跑完整三轮。USB/无线仅做检查，没有加载无线驱动、修改网络/设备树或复位 USB，主机链路降为 USB2 的具体部件原因仍待确认。下文第 5、6 节保留设计和准备位排查过程。

## 1. MT7612U 是否适用

| 检查项 | 当前扩展板实测 |
| --- | --- |
| 系统 | Ubuntu 20.04.5 LTS，aarch64 |
| NVIDIA 系统 | L4T R35.3.1，设备树型号 NVIDIA Orin NX Developer Kit |
| 内核 | 5.10.104-tegra |
| 驱动配置 | `CONFIG_MT76x2U=m`，mac80211/cfg80211/mt76 等依赖已配置 |
| 模块文件 | `/lib/modules/5.10.104-tegra/kernel/drivers/net/wireless/mediatek/mt76/mt76x2/mt76x2u.ko` |
| 模块匹配 | intree=Y，vermagic 与当前 5.10.104-tegra / aarch64 匹配 |
| USB ID | 模块 alias 包含 `0e8d:7612` |
| 固件 | 模块声明的 `/lib/firmware/mt7662.bin` 和 `mt7662_rom_patch.bin` 均存在；另有 `mediatek/mt7662u*` 文件 |
| 依赖解析 | `modprobe -n -v mt76x2u` 成功；这是 dry-run，没有实际加载 |
| 网络管理 | NetworkManager 正在运行，nmcli 和 iw 可用；当前没有 Wi-Fi 接口 |

结论：系统侧具备 MT7612U 的原生支持条件，不必为了购买它升级 Ubuntu/内核或先安装第三方 DKMS 驱动。尚未插入实物，所以没有验证枚举、固件加载、关联、吞吐、断线恢复或 ROS/DDS 无线通信。

选购：确认 **MediaTek MT7612U、USB 3.0、2.4/5 GHz 双频、外置双天线**；要求商家给出芯片与 `lsusb` ID，优先与现有 alias 匹配的 `0e8d:7612`，可退换。不要仅凭“免驱”“AC1200”判断；同系列换芯片/硬件版本可能完全不同。ALFA AWUS036ACM 是厂家明确标注 MT7612U 的参考型号，注意不是名称相近的 AC/ACH/ACS。

依据：[Linux 5.10 驱动配置](https://raw.githubusercontent.com/torvalds/linux/v5.10/drivers/net/wireless/mediatek/mt76/mt76x2/Kconfig)、[ALFA MT7612U 支持说明](https://docs.alfa.com.tw/Support/Linux/MT7612U/)、[AWUS036ACM 厂家规格](https://www.alfa.com.tw/products/awus036acm_1)。实际已安装模块和固件的检查比仅按 Ubuntu 版本推断更重要。

## 2. 为什么 3.x 相机线仍不够

本次实际拓扑：

```text
tegra-xusb
├─ USB 2 根集线器：480M
│  ├─ 1-2：D435i，480M
│  └─ 1-3：D435i，480M
└─ USB 3 根集线器：10000M
   └─ 没有子设备
```

两台相机当前 USB 描述符均为 `bcdUSB 2.10`。USB 2/3 根集线器显示为两条总线，不代表两块独立硬件控制器；这里都属于同一 tegra-xusb 控制器，也不能据此直接算出所有设备的实际共享吞吐。

**确定的是整条链路目前降到了 USB 2；不能据此认定线是假货，或板子硬件损坏。**相机、线材、转接/延长段、主机接口布线、设备树配置以及信号/供电质量共同决定协商结果。2026-09-09 更换腕部相机线后的记录也已显示同样的双 480M 状态，因此之前的低速结论来自实际枚举，不是只凭线材型号猜测。

设备树检查：USB2 PHY 0/1/2 已启用，USB3 PHY 0/1 已启用、2/3 禁用；USB3 的 companion 设置为 1 和 0。说明控制器具备 SuperSpeed 能力，但并非所有逻辑端口都启用了 USB3。**不能在缺少载板型号、原理图和物理接口对应关系时，直接指定某个机身接口损坏或直接修改 DTS。**主控根集线器显示 10000M 也不保证任意外露口都有 SuperSpeed 数据线。

普通账号无法读取 dmesg，`sudo -n dmesg` 要求密码，因此本次未获得底层协商/复位日志。没有绕过权限，也没有自动改系统设置。

两路设备 `power/control=auto`、延迟 2000 ms；这是运行时省电策略，不是实测断电或断流证据，亦不能解释为它必然导致 480M。本次不更改它。此前彩色 JPEG 网络压缩与 USB 协商是不同层：JPEG 可减轻网络负载，不会把 USB2 变为 USB3，也不能单凭 480M 证明某一次任务中止就是相机带宽故障。

### 最小交叉验证（静止、任务停止时逐项做）

1. 拍下扩展板接口、线材、延长/转接段和载板铭牌，确认厂家标定的 USB3 主机口。
2. 将已确认支持 USB3 的 U 盘/移动 SSD 接该物理口，只看 `lsusb -t` 是否 5000M/10000M，不做磁盘写入或格式化。
3. 同一物理口、同一相机，使用短的合格 USB3 数据线直连，暂时绕过中间转接/延长段，检查是否 5000M。
4. 同一相机和同一根线接开发机已验证 USB3 的口对照，再逐项恢复转接段。
5. 存储设备与两台相机都只能在该口达到 480M 时，优先检查载板端口布线、配置和连接质量；存储设备可 5000M、相机仍 480M 时，优先检查相机/相机线/转接链及互操作性。均需组合证据，不能单次测试就断言故障部件。

相机恢复 5000M 后，再分别验证单相机与双相机 RGB/深度/IMU 稳定性；不要直接把当前低帧率参数全部改高。参考：[RealSense USB 互操作测试](https://www.realsenseai.com/news-insights/news/usb-interoperability-testing-for-intel-realsense-cameras/)。

## 3. 扩展坞怎么选

推荐 **独立供电的 4 口 USB 3 数据 Hub**，而非无外接电源的一拖四、USB2 Hub、纯充电分线器或复杂雷电/视频扩展坞。规格建议：

- 上行与数据下行均至少 5 Gb/s，主机侧接头匹配实际接口；USB-C 外形不自动等于 USB3。
- 4 个数据口，每口明确支持至少 USB3 标准 0.9 A 的数据设备供电，同时工作能力不能只写单口峰值。
- 两相机加网卡，建议整套供电至少约 20 W 等级并留余量，例如真正支持该额定值的 5 V/4 A 方案；以 Hub 厂家规定的输入电压/电源为准，不能把 12 V 电源插进只接受 5 V 的 Hub。
- 明确上行防反灌、过流保护、可固定外壳、可靠接头，短且有屏蔽的上行线；上狗后固定线缆，避开关节、雷达与散热。
- 需要随狗移动时，必须有匹配 Hub 输入规格的可靠移动供电或经确认的稳压供电；不能直接接未经核实的 Go2 电池/扩展电源。

参考工业型号：StarTech **ST4300USBM**，厂家资料列出 4 口 USB3、外接电源、固定安装与 Linux 支持。它是规格参考，并非已在本机验证；其电源/尺寸/重量也需考虑。资料明确为 **5 Gb/s 共享上行**，四个口不等于四条独立 5 Gb/s 通道。[厂家数据表](https://media.startech.com/cms/pdfs/st4300usbm_datasheet.pdf)

**Hub 上行必须先实测为 5000M 或更高。**若上行只有 480M，增加 Hub 只能扩口/改善供电，不能突破 USB2。若有两个实测 USB3 主机口，优先把前相机直连一口，另一口接供电 Hub 放腕相机和网卡；若只有一口，三设备共用供电 Hub 后必须做并发压力测试，必要时再考虑不占 USB 的无线网桥。

网卡优先用 5 GHz，天线与 USB3 高速线、Hub 和金属外壳适当拉开距离。USB3 设备可能干扰近旁 2.4 GHz 接收，是风险与布置建议，不是本机已发生干扰的结论。[USB-IF 白皮书](https://www.usb.org/document-library/usb-30-radio-frequency-interference-impact-24-ghz-wireless-devices)

## 4. 买回网卡以后，不是直接拔线开任务

当前板端 IP 为 `192.168.123.18`，到内部板 `192.168.123.161` 的实测路由也走 `eth0`。因此要先确认这根上行网线与 Go2 内部控制网络的真实拓扑；不能未经验证直接删除 eth0 配置。

应在保留有线 SSH 的情况下：识别无线设备/驱动/连接速率 → 连房间 5 GHz AP → 单独固定/预留无线 IP → 更新实际用到的 SSH/相机地址和 ROS/DDS 接口配置 → 验证电脑到扩展板、扩展板到内部板、地图/激光/Sport/相机/机械臂通信及断线停车。AP 的客户端隔离与组播处理也要验证。单独 ping 通或能 SSH 不代表 DDS 已通过，不把 867 Mb/s 理论 PHY 当作实际视频吞吐。

不要同时给有线和无线接口配置相同静态 IP，也不要在正在执行任务时切换。当前项目的无线链路尚未配置、未验收，仍使用原有线方式。

## 5. 更远前伸的设计（后续验证见第 7 节）

| 项目 | 昨天三轮成功姿态／回退值 | 今日验证的新默认 |
| --- | --- | --- |
| Joint0 | 0° | 0° |
| Joint1 肩 | +25° | +50° |
| Joint2 肘 | -15° | -60° |
| Joint3 | 0° | 0° |
| Joint4 俯仰 | +10° | +30° |
| Joint5 腕轴 | 保持当次实测固定角 | 完全相同，不改为零 |
| Joint6 夹爪 | 不发开合命令 | 不发开合命令 |

按仓库 URDF、Joint5=2.4° 的模型正运动学计算，**相对 D1 的 `base_link`**，TCP 约从 `(0.51105, -0.00130, 0.28822) m` 到 `(0.58891, -0.00130, 0.28598) m`。向前增加约 **7.79 cm**，高度降低约 **2.24 mm**，方向变化仅为模型数值误差量级；这不是相机深度，也不是机身前沿到夹爪的绝对伸长。不能把几何可达/关节限位正常等同于碰撞安全、承载能力或真机验证。

新增独立选项 `--front-reach-profile farther`，只允许 front 动作，不能与检查/折叠准备混用。单独演示脚本不传该选项时仍用旧的 `verified`；三轮放置入口现已显式选择 `farther`。侧向拾取姿态、折叠姿态、停车深度与导航参数不变。D1 已按操作手册安全启动后，以下命令**只规划，不执行前伸**：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
./run_fixed_wrist_demo.sh --gesture front --front-reach-profile farther
```

首次设计时 D1 与容器停止，仅做模型计算；之后按第 6–7 节在现场确认下启动、准备、规划并演示。程序原有执行确认、固定腕约束、碰撞检查和折叠验证均保留。

本次相关离线回归 **354 项通过，无跳过**，包含新候选 FK/名义关节限位/固定腕/默认行为不变以及原三轮交接、停靠、后退和页面状态测试；Python 编译与差异空白检查通过。这不等同于候选的实时碰撞规划或实机验收。

## 6. 实时排查过程：调整前的准备位阻止演示

用户确认现场条件并允许 D1 启动、必要的固定腕准备和规划通过后的单次演示。已启动 D1（托管 PID 4052），腕部相机随栈启动；未启动 Go2 行走或三轮任务。

真实反馈约为 Joint0=-0.5°、Joint1=-88.8°、Joint2=89.2°、Joint3=0.5°、Joint4=6.1–6.2°、Joint5=1.9–2.0°，夹爪 0.03。两次只读 `/check_state_validity` 均报当前姿态无效，接触对为 Link2–Link5，模型接触深度分别约 0.13 mm、1.44 mm。接触深度是模型查询结果，不是物理接触传感器读数；两次差异不能证明硬件接触或排除模型/反馈误差。

同一实时场景中，演示折叠目标和新前伸候选端点均返回 valid=true、contacts=[]。但端点有效不等于往返路径有效。`run_fixed_wrist_demo.sh --check-only` 与 `run_fixed_wrist_prepare.sh`（无 execute）均因实际起点碰撞拒绝，未发原生关节段目标。未通过钳制反馈、忽略碰撞对或调宽碰撞门槛绕过它。

D1 任务管理器另报 INITIALIZATION_TIMEOUT，因为当时反馈未满足旧 canonical STOWED 判据；这与固定腕演示折叠的专用检查不同，不能执行其输出中的旧 recover-stowed 提示。D1 保持运行以维持控制，不自动停栈断保持力；随后用户报告已调整、无接触，按第 7 节重新检查和执行准备。

在上述调整前阶段，**仅目标端点检查通过，不是实时路径规划通过**；没有从碰撞起点强行发动作。后续完整往返规划、演示与默认切换结果见第 7 节。

### 同期 USB 主机侧复查（接受用户线材已确认支持 USB3）

- 内核命令行未见显式 USB2 限速参数，USB core quirks 为空，控制器与两相机的 quirks 为 0。
- tegra-xusb 已绑定，控制器运行时为 active；两相机在 D1 启动前就都枚举为 480M，因此不是前伸程序才把链路降为 USB2。
- USB2 上相机所在端口和 USB3 端口的 over_current_count 均为 0；这只能说明没有登记过流，不能证明实际电压/瞬态电源质量合格。
- USB3 根总线空载时 runtime_status=suspended 属于可观察的空载省电状态，不能倒置因果称它造成没有 SuperSpeed 设备。
- USB3 PHY 与 companion 配置复查与第 2 节一致，没有擅自启用未接线/未确认的通道。两个相机没有经软件枚举的外置 Hub；机壳内部若有被动转接板/延长接线，软件拓扑未必能显示。
- 系统日志和 debugfs 仍受普通账号权限限制；无法在现有权限下进一步判断 PHY 训练失败、连接器/板载走线或配置不匹配。没有通过 Docker 等手段绕过主机日志权限。

后续需要载板/接口照片、一次已知 USB3 设备的物理口对照，或用户在板端执行 `sudo dmesg -T` 并提供 USB/xHCI 相关日志。前两项请在机械臂演示结束、任务停止后进行，勿在规划或演示中重插腕部相机。现有证据不能宣称“载板已坏”或“USB 已修复”。

## 7. 调整后：实时规划、真机演示通过并接入三轮默认

用户调整后，实际关节约为 `(1.3,-88.7,82.9,-0.9,23.7,4.0)°`，真实起点碰撞查询 valid=true、无接触对；俯仰不满足演示折叠范围。先调用专用固定腕准备只规划，通过后按已批准的权限执行，返回 `FIXED WRIST PREPARATION COMPLETE: EMPTY FOLDED VERIFIED`。没有绕过初始碰撞，也没有使用旧 canonical STOWED 恢复。

随后 `--gesture front --front-reach-profile farther` 实时规划通过：outbound=4、return=1，各段经 MoveIt 规划与 ≤1°原生插值碰撞采样。检查覆盖当前模型中的机械臂、地面、Go2 平台等已建模几何，不代表所有现场篮沿/线缆都已自动建模。

第一次只读站稳检查发现 mode=7；用户遥控站起后为 mode=6、error_code=0，仍不是放置入口要求的平衡站立。获用户明确授权后，仅发送一次 API 1002 BalanceStand，没有发送起立/趴下/速度命令。复核 mode=1、error_code=0，连续 2 秒静止通过。

按本次现场授权执行：

```bash
./run_fixed_wrist_demo.sh --gesture front --front-reach-profile farther \
  --execute --confirm FIXED_WRIST_EMPTY_DEMO
```

执行时重新规划，目标 Joint0–4 为 `(0,50,-60,0,30)°`，Joint5 保持当次实测约 3.9°；4 段前伸、末端停留约 3 秒、1 段返回，输出 `FIXED WRIST DEMO COMPLETE: gesture=front EMPTY FOLDED VERIFIED; no gripper action`。额外的只读折叠检查也通过。用户回复“无接触、距离合适，设为三轮默认”。这是空载动作验证，不是真实抓取或载物释放验证。

部署在开发机 `run_integrated_real_task.sh` 顶部：

```bash
FIXED_WRIST_FRONT_REACH_PROFILE="farther"
```

三轮任务的固定腕放置入口显式传该参数，日志打印所选 profile。包装器将开发机当前脚本通过 stdin 送入板端运行，未修改 D1 控制器或镜像，无须重新编译板端。原三轮启动命令不变；仍先导航、停靠成功并验证平衡站立，再前伸。左右拾取演示不使用新 profile，夹爪不动作，停车深度仍为 0.28–0.30 m。

如需回退，仅将上述设置改回 `"verified"`；不能把回退用于绕过姿态/碰撞失败。单独演示脚本默认也仍是旧姿态，必须显式指定 farther 才用新姿态。

部署后的相关离线回归 **355 项通过，无跳过**，Python 编译、Shell 语法和差异空白检查通过。此次未自动启动三轮行走，新默认在完整任务中的验证尚待后续验收。D1 继续保持运行，机械臂已验证折叠。

## 8. 用户提供内核日志后的结论

用户通过 sudo 提供了筛选后的启动 dmesg。日志显示 XUSB 固件加载（Version 80.03）、xHCI 初始化、注册两条根总线，并明确报告 `Host supports USB 3.1 Enhanced SuperSpeed`；两台 D435i 随后分别在 `1-2`、`1-3` 枚举为 `new high-speed USB device`。因此能够确认驱动已识别主机 SuperSpeed 能力，两台相机从启动枚举阶段即为 USB2，而不是应用运行后才降低链路速率。

该筛选片段没有 SuperSpeed 相机枚举、-71/-110 或过流报错。没有这些错误不代表电压、接点和高速信号均合格，某些仅连通 USB2 的路径也可正常枚举而不报错。`1-2` 在启动后有一次 high-speed reset；没有连续复位或其他证据，不能据这一条认定掉电、硬件故障或 reset 是 USB2 的根因。

重新读取仍是 P3768/P3767 参考板设备树命名。NVIDIA 文档明确载板 USB3 的 PHY、端口与 USB2 companion 要匹配硬件，但不能单凭参考板名称就断定当前使用了错误设备树，更不能在没有物理接线资料时直接启用所有禁用 PHY。主机“支持 USB3”与具体外露口“已连接并能训练 SuperSpeed 链路”是不同结论。

下一步最有区分力的检查是实际端口照片/载板型号，以及同一物理口上已确认 USB3 的存储设备是否能枚举到 5000M。线材按用户已确认支持 USB3 对待，不重复把换线作为前提。当前 D1 仍在运行，腕部相机由其使用，不要求用户直接带运行栈拔相机；物理换口测试前先安排对应服务安全停止。板端 1970 日期是时钟未校准的另一项现象，不能据它判定 USB 速度或 XUSB 固件不兼容；本次未改系统时钟。

依据：[NVIDIA R35.3.1 Orin NX/Nano 载板适配文档](https://docs.nvidia.com/jetson/archives/r35.3.1/DeveloperGuide/text/HR/JetsonModuleAdaptationAndBringUp/JetsonOrinNxNanoSeries.html)。本次仍未定位到具体故障部件、未做 USB 配置修复，也未发送机器人/机械臂运动命令。

## 9. 右侧 USB-A 已知 USB3 SSD 对照：载板适配配置成为重点

用户明确：照片左侧是 Type-C，不能把两个接口都按 USB-A 对待；SSD 接在右侧 Type-A。为测试，已按用户要求在折叠检查通过、无运动任务后停止精确 D1 容器，板端 D1 与前相机均为 STOPPED。关闭时 MoveIt 出现析构阶段段错误，但相机进程干净退出，容器及托管进程均已结束，没有把退出清理报错当成仍可运行的栈。

开发机只读识别到 SanDisk Portable SSD，约 931.5 GiB，经 sysfs 确认位于 USB `6-2`，speed=10000；没有读盘内文件或做磁盘写入。用户安全移接到右侧 USB-A 后，板端识别为 `0781:55bb`，USB `1-2`，speed=480，Mass Storage/uas，分区未挂载。另一台 D435i 留在 `1-3`、480M。用户再次确认同一硬盘、同一根线和转接头组合，没有新增转接。因此 USB2 现象不仅发生在 RealSense，不能归因为其视觉程序限帧或 SDK 配置。

只读继续核查：

- `/boot/extlinux/extlinux.conf` 的 FDT 指向 `/boot/dtb/kernel_tegra234-p3767-0000-p3768-0000-a0.dtb`。
- 该 DTB 与 `/boot/kernel_tegra234-p3767-0000-p3768-0000-a0.dtb` 内容相同，SHA256 为 `c5b0394455999caea8be5457a2f3a6c3b773ff3e7eb18cb57fb8550ccf085473`。
- 两份文件都只有 `usb2-0 usb2-1 usb2-2 usb3-0 usb3-1` 的 xHCI PHY 列表，`usb3-2` 的 pad lane 与 port 均 disabled，运行中配置一致。不是仅磁盘上有另一份正确 DTB、这次选错启动文件的直接证据。
- NVIDIA core/kernel/XUSB 固件包均属于同一 R35.3.1 发行系列；不能仅凭 XUSB 内部固件编译日期较早就认定版本混装。
- `/etc/rc.local` 包含 PP.06 供电使能，实际 GPIO direction=out、value=1。右口能供电枚举与此一致，但没有电压/纹波实测，不能排除所有供电质量问题。

找到一个第一手 Go2 Orin NX 载板移植实验：[作者的 Type-A 仅 USB2 排查记录](https://github.com/KevinLADLee/unitree-go2-jetpack6.x-patches/blob/main/docs/TROUBLESHOOTING.md#usb-type-a-is-only-usb2)。该实验通过补充载板 USB3 lane/companion/xHCI 配置让已知 SSD 达到 10000M，与本机缺少 usb3-2 的现象相似。**但其测试对象为 JetPack 6.2.2，本机为 JetPack 5.1.1/R35.3.1；只能当作配置方向的线索，不能直接运行它的刷机、devmem 或补丁脚本。**这不是对本机右口物理 lane 映射的最终证明，也不能据此排除连接器或板内高速线路问题。

当前较强判断是：优先核对 Unitree 载板专用 USB3 适配，而非继续要求更换已确认合格的数据线、安装相机驱动或降低视觉帧率。下一步应以本机 R35.3.1 的载板资料和备份为基础准备可回退的修复方案；写启动配置、修改 GPIO/DTB、重启或刷机都未执行。USB3 恢复必须以同一 SSD 在该口显示 5000M/10000M 闭环验证，之后再验证相机。SSD 无需挂载、格式化或读写测试。

## 10. 启动分区导出后的只读比较：没有另一份可直接恢复的 USB 配置

用户在板端通过 sudo 导出后，文件位于 `/tmp/go2-usb-dtb.Fk9wTQ/`：`kernel-dtb.bin` 为 458752 字节的 kernel-dtb 分区副本，`live.dtb` 为 343512 字节的运行设备树。分区中的有效 FDT 从偏移 0 开始，头部 totalsize 为 344703 字节；仅对这段有效数据计算 SHA256，结果与 `/boot/dtb/kernel_tegra234-p3767-0000-p3768-0000-a0.dtb` 完全相同，为 `c5b0394455999caea8be5457a2f3a6c3b773ff3e7eb18cb57fb8550ccf085473`。分区填充不应误算为设备树差异。分区副本不等同于已证实的出厂原版，只能代表本机当前分区内容。

对分区、`/boot`、运行中三份树逐节点、逐属性只读比较：

| USB 子树 | 每份属性数 | 分区与 /boot 差异 | 运行中与 /boot 差异 |
| --- | ---: | ---: | ---: |
| `/xusb_padctl@3520000` | 59 | 0 | 0 |
| `/xhci@3610000` | 18 | 0 | 0 |
| `/xudc@3550000` | 17 | 0 | 0 |

三份均为 usb3-0 companion=1、usb3-1 companion=0，usb3-2 的 lane/port disabled；xHCI PHY 为 `usb2-0 usb2-1 usb2-2 usb3-0 usb3-1`，xUDC 为 `usb2-0 usb3-1`。因此没有证据表明这次是选错 `/boot` 文件或启动时将正确 USB 配置覆盖；删除 extlinux 的 FDT 行、回退到本次导出的分区 DTB 不构成有依据的 USB 修复。运行树的总文件与静态文件不完全相同，但不能把其他启动阶段修改误判成 USB 配置变化。

另找到 [Go2/R1 载板实测映射](https://github.com/legion1581/unitree-jetpack/blob/go2-r1/docs/usb-mapping.md)，作者注明在 Orin Nano 8GB、JetPack 5.1.6 等版本实测，报告 Type-A 为 usb2-1/usb3-1，DP Type-C 为 USB2 数据，另一 Recovery Type-C 可在适配后做 USB3 主机。该映射与第 9 节另一作者关于 Type-A 的通道结论不同，也不是本机 Orin NX / R35.3.1 的厂家接线证明；不能把任意一份第三方映射直接当作本机确定配置。下一步若做候选 DTB 验证，需要先核实适用的载板映射、保留原启动入口、准备实际可用的本地恢复方式，并另行确认修改启动项及重启；现阶段未做这些变更，也未认定物理载板损坏。
