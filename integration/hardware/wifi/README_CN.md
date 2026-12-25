# MT7612U 插入前准备与迁移步骤（2026-10-18）

用户已确认购入 MT7612U，但尚未插到 Go2；本次只准备工具/操作说明，**没有连接无线、改路由、加载模块、停用有线或运行真机**。

## 插入前已知与可做的事

2026-10-15 的板端检查：Ubuntu 20.04.5/aarch64、5.10.104-tegra，mt76x2u 模块和声明的固件存在、依赖 dry-run 成功。它是历史证据，不保证今天系统未变化，更不代替实际网卡的 USB ID/关联测试。见 [原始检查](../../docs/HARDWARE_WIFI_USB_ARM_20261015_CN.md)。无需提前装第三方 DKMS、升级内核或盲目修改设备树。

现已准备 `readonly_probe.py`，用 Python3 标准库即可运行。只收集系统/USB/路由/网卡/驱动/固件/NetworkManager，无 sudo，不读取密码、不装驱动、不修改配置。代码中 modprobe **只有 -n dry-run**。常见 ID `0e8d:7612` 单独标记，但其他品牌 ID 需查实际模块 alias，不能一律判坏。

现在还可以在电脑上插入网卡，仅读取 `lsusb` 和 `lsusb -t` 核对芯片及速度；电脑能用不代表 Tegra 板端已验收。保留上行网线，不在运行任务时插拔相机或换网络。USB Hub 的上行若还是 480M，新增设备不会把它变为 USB3；两相机+网卡要做并发测试。

## 保留网线时执行板端只读检查

以下是**以后准备好了由操作者执行**的命令，本次未执行：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/integration
scp hardware/wifi/readonly_probe.py lzq@192.168.123.18:/tmp/go2_wifi_readonly_probe.py
ssh -t lzq@192.168.123.18 'python3 /tmp/go2_wifi_readonly_probe.py --output /tmp/go2_wifi_before.json'
```

网卡未插/没有无线接口时返回 2 是预期。插入后换一个输出名 `...after.json` 再执行，避免覆盖原始证据。脚本不启动机械臂/机器人控制栈。若 SSH 失败，先恢复原有线连接，不反复执行任务命令。

## 插入后：逐级做，不自动断线切换

1. Go2 停稳、任务停止；保留原有线 SSH。拍照记录网卡实际型号、接口/Hub、USB ID、驱动、固件、`iw dev` 接口名称。查 `rfkill`，不要先用脚本全局解除所有无线开关。
2. 接房间路由器，优先测试覆盖良好的 5 GHz。禁止 AP 客户端隔离；路由器组播策略需要实际 DDS 测试。用真实接口名和 SSID 替换下面占位符；密码交互输入，不写进脚本/日志：

   ```bash
   sudo nmcli --ask device wifi connect '<SSID>' ifname '<无线接口名>' name 'go2-uplink-wifi'
   sudo nmcli connection modify 'go2-uplink-wifi' connection.autoconnect yes 802-11-wireless.powersave 2
   ```

   这两条是会创建/激活配置的变更命令，**本次没有执行**。关闭的是该连接的 Wi-Fi 省电，不是 Go2 电池模式。NetworkManager 旧版本请以板端 `nmcli ... --help` 为准。若需回退，只停用这个新无线连接，保持原有线配置：

   ```bash
   sudo nmcli connection down 'go2-uplink-wifi'
   ```

   不执行 `nmcli networking off`、不全局重启 NetworkManager、不 down eth0。
3. 首次用 DHCP，为无线 MAC 在路由器里预留一个**空闲且区别于有线 .18**的地址。不要猜一个 .19 就写死，也不要把同一静态 IP 同时配给 eth0 和 Wi-Fi。记录 `ip -brief address`、`ip route`、`ip route get 192.168.123.161`。有线与无线同子网时可能出现非对称回程，所以“有线在时能 SSH 到无线地址”仍不是无线独立通过的证据。
4. 核对 Go2 内部控制链路。板端 eth0 可能同时承担到内部板 .161/其他 Unitree 端点的路由；**不能把“拔扩展板到房间路由器的上行线”等同于可以禁用 eth0**。若拔该线会切断内部控制网络，必须先查清实际拓扑，不能用默认路由修改来硬凑。
5. 软件地址清单：板端 SSH/部署地址、前 RGB-D 启动/SSH 隧道、腕相机页面通道、板端和电脑各自 CycloneDDS 绑定、ROS 域和组播。`127.0.0.1:5606` 等是本机服务，不是板端 IP，不要全局替换。电脑的 wlp4s0 和板端的新 wlan/wlx 是两台机器的接口，不能混改；板端通往内部 Unitree 的 DDS 接口也不必然应换成 Wi-Fi。
6. 路径定位参考（不批量改写）：`run_integrated_real_task.sh`、`run_three_object_mission.sh`、`run_trash_collection_live.sh`、`run_task_dashboard.sh`、`run_fixed_wrist_demo.sh`、`run_commissioning_return_only.sh` 与各脚本调用的板端服务。正式改配置前备份确切文件，确定同一来源地址，禁止 sed 全仓库替换 .18/eth0。
7. 两相机/页面并发、地图/激光/Sport 状态/机械臂反馈持续接收，至少静止测 5 分钟，记录源时间戳与最长停顿/重连。ping/SSH 正常不等于 DDS/视频正常；PHY 协商速率不等于有效视频吞吐。若用 iperf3，先单独测，不在运动时用满带宽，工具缺失时不自动安装。
8. 只有操作者在场且可立即重新插线/急停时，停止所有运动任务后拔**已核实的上行线**，重复检查内部板路由、SSH、DDS、两相机和断流行为。不发送运动命令来证明连接成功。无线不稳定就恢复线缆/原启动方式。
9. 无线独立静止与断流保护检查都通过后，另行安排有人看护的低速单段→单轮→三轮任务。不得仅靠只读检查自动宣布无线迁移成功。

## 官方依据

- [Linux 5.10 MT76x2U 配置](https://raw.githubusercontent.com/torvalds/linux/v5.10/drivers/net/wireless/mediatek/mt76/mt76x2/Kconfig)
- [NetworkManager nmcli 命令](https://networkmanager.pages.freedesktop.org/NetworkManager/NetworkManager/nmcli.html)
- [NetworkManager Wi-Fi 省电定义，2 表示禁用](https://networkmanager.dev/docs/api/latest/settings-802-11-wireless.html)

这些是准备与验证顺序，不是今天已部署的状态。未插实物前无法确认其真实驱动绑定、供电、射频、吞吐和断线恢复。
