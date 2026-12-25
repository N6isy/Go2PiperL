# Go2 / PiPER-L 无线配置与恢复手册

版本：2026-11-23　适用平台：Go2 EDU + PiPER-L

日常开机、回零、抓取与停止见[现场操作手册](GO2_OPERATOR_MANUAL_CN.md)。

## 1. 系统信息

| 项目 | 配置 |
| --- | --- |
| 开发机项目目录 | `/home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l` |
| 开发机无线地址 | `192.168.123.111` |
| 板端无线地址 | `192.168.123.117` |
| 板端有线管理地址 | `192.168.123.18` |
| 板端账户 | `lzq` |
| 板端发布目录 | `/home/lzq/Project/piper_l_releases/20261117_01/repo` |
| 运行容器 | `piper-l-runtime-20261117` |
| 机械臂通信 | 板端 `can0`，1 Mbps |
| 腕相机 | 彩色 1280×720、深度 848×480、6 fps |
| 网络及运行配置 | `config/go2_runtime.json`、`../../integration/hardware/wifi/routing.json` |

所有命令在开发机项目目录执行：

```bash
cd /home/liuzeqi/EAI/main/Go2_Codebase/manipulation/piper_l
```

## 2. 路由器初次配置

1. 开发机连上实验 Wi-Fi。在浏览器打开当前路由器管理地址 `http://192.168.123.1/`，用路由器管理账户登录。新路由器的初始管理地址以设备标签为准。
2. 在 **局域网（LAN）** 设置确认网段为 `192.168.123.0/24`、网关为 `192.168.123.1`，并启用 DHCP。开发机和 Go2 使用同一个能互访的局域网，避免使用启用了设备隔离的访客网络。
3. 找到 **DHCP 静态分配**、**地址保留** 或 **IP/MAC 绑定**，添加下表两条预约。已有预约时核对 MAC 与 IP 对应关系。若地址被其他设备占用，先在设备列表确认占用者。
4. 保存后让开发机重新连接 Wi-Fi，板端在下次关联时获取预约地址。按[操作手册第 2.2 节](GO2_OPERATOR_MANUAL_CN.md#22-无线准备)核对实际地址。

| 设备 | 当前网络 MAC | 预约 IPv4 |
| --- | --- | --- |
| 开发机 `wlp4s0` | `ac:f2:3c:59:99:27` | `192.168.123.111` |
| 板端 `wlan0` | `90:de:80:4e:33:b7` | `192.168.123.117` |

## 3. 更换路由器、无线接入点或开发机

- 在新路由器配置相同的网段和 DHCP 预约。更换开发机或无线网卡后，在路由器设备列表核对新 MAC，再更新对应预约。
- 板端 NetworkManager 配置名为 `go2-trash-5g`，当前绑定 5 GHz 网络 `Xiaomi_2E15`，接入点 BSSID 为 `A4:A9:30:B7:4F:49`。换接入点后，即使 Wi-Fi 名称和密码相同，BSSID 也可能变化。通过第 4 节的有线管理入口登录板端，核对并更新这个**已有配置**的 SSID、BSSID 和 Wi-Fi 凭据。密码在板端交互界面输入。
- 如果实验网络必须改网段或地址，由维护人员同步核对开发机、板端项目中的 `integration/hardware/wifi/routing.json` 和两端已安装的 `/opt/go2-wireless/routing.json`。板端有线管理地址在 `config/go2_runtime.json` 中单独核对。变更后按第 4 节核对无线 SSH，再按[操作手册](GO2_OPERATOR_MANUAL_CN.md)启动项目并验收通信。

通过有线管理入口查看当前无线配置和可见接入点：

```bash
ssh -o StrictHostKeyChecking=yes -o HostKeyAlias=192.168.123.18 lzq@192.168.123.18 'nmcli -f connection.id,802-11-wireless.ssid,802-11-wireless.band,802-11-wireless.bssid,ipv4.method connection show go2-trash-5g; nmcli -f SSID,BSSID,CHAN device wifi list ifname wlan0'
```

## 4. 无线故障排查与有线恢复

| 现象 | 处理 |
| --- | --- |
| 开发机拿到 `.110` 或其他地址 | 按第 2 节核对开发机 DHCP 预约，重新连接 Wi-Fi，确认实际地址为 `.111` |
| 板端 `.117` SSH 不可达 | 在路由器设备列表按无线 MAC 查找板端。若无记录或无法登录，按下方有线恢复流程检查 |
| 换路由器后板端不出现在设备列表 | 核对板端保存的 SSID、5 GHz 频段、BSSID 和 Wi-Fi 密码。无线网卡已出现但没有关联时，从有线入口检查 `go2-wireless-link.service` |
| 两台设备都在路由器列表里，仍无法互访 | 确认两台设备在同一局域网，检查访客网络、AP 隔离及 DHCP 地址冲突 |
| 地址或路由配置不一致 | 优先恢复约定的 DHCP 预约；若主动改地址，须同步项目配置和两端已安装的路由配置 |
| Go2状态数量为0 | 核对无线 MAC、转发服务，再执行第 5 节诊断 |

无线MAC检查：

```bash
ip neigh show 192.168.123.117 dev wlp4s0
```

板端无线MAC：`90:de:80:4e:33:b7`。若显示有线MAC`3c:6d:66:0d:77:a8`，为同网段网卡ARP应答问题。2026-11-17路由服务已加入网卡ARP隔离；`run_go2_network_fix.sh`为该旧版本的一次性更新命令，已更新设备无需重复执行。

### 有线恢复

接回板端有线上行，通过 `192.168.123.18` 查询无线启动状态。

```bash
ssh -t -o StrictHostKeyChecking=yes -o HostKeyAlias=192.168.123.18 lzq@192.168.123.18 'ip -brief -4 address show wlan0; systemctl is-enabled go2-wireless.target; sudo journalctl -b -u go2-wireless-ccm.service -u go2-wireless-link.service --no-pager -n 30'
bash run_go2_host_prepare.sh --transport wired
```

若日志显示 `No such device (-19)`，检查板端无线网卡是否枚举为 `wlan0`，同时核对板端已部署的 CCM 启动等待版本。若网卡已出现但无 IPv4，查看 `go2-wireless-link.service` 日志及路由器的板端预约记录。恢复后通过以下命令确认 `.117` 可达，再拔掉网线。

```bash
ssh -o BatchMode=yes -o StrictHostKeyChecking=yes -o HostKeyAlias=192.168.123.18 lzq@192.168.123.117 'ip -brief -4 address show wlan0'
```

## 5. 无线验收与诊断

在下一次正常开机时验收。保持临时有线管理上行断开，保留板端通向 Go2 的内部网络接线。依次完成[操作手册](GO2_OPERATOR_MANUAL_CN.md)的第 2.2、2.3、3.1 节。通过条件为无线 SSH 可达、两端路由配置一致、Go2 状态新鲜、腕相机连续更新且机械臂只读 CAN 反馈新鲜。

### 有线／无线对照

```bash
bash run_go2.sh diagnose --transport wired --seconds 20
bash run_go2.sh diagnose --transport wireless --seconds 20
```

有线对照要求开发机有线接口已连接，且到Go2的实际路由经过该接口。两种方式使用相同诊断器。

### 验收记录

| 项目 | 状态 |
| --- | --- |
| 无线 ARP 与板端 SSH | 2026-11-23 已核对开发机 `.111` 经 Wi-Fi 直达板端 `.117`，两端路由配置一致 |
| 板端 CCM 启动等待 | 已部署，网卡等待上限 120 秒，服务超时 150 秒 |
| 当前开机周期的无线项目准备 | 2026-11-23 已验证 SSH 时钟偏差、Go2 状态、腕相机及只读 CAN |
| 拔掉临时管理网线后的冷启动 | 待验证新一次启动能自动无线关联 |
