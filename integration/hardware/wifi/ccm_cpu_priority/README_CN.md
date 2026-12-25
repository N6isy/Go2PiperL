# CPU CCM 临时优先级对照（仅 5.10.104-tegra）

2026-10-23 已通过现场 CPU CCM 标准向量测试、5 GHz 关联、无线 SSH 和短时实际传输。
它仍是临时对照修复，尚未完成双相机并发、重连/重启或正式任务验收，不代表无线改造全部完成。

板端有线无外设基线正常，MT7612U 直插在无线关联后仍触发看门狗复位。
`/proc/crypto` 显示 `ccm-aes-tegra` 优先级 1000；CPU CCM 模块存在但未加载。
同平台相似案例的栈经过 mac80211 CCMP → tegra_se_aes_ccm_decrypt：
https://forums.developer.nvidia.com/t/mt76x2u-error-in-jetson-orin-nx/306399
本机尚未取得同样的故障栈，因此仅为待验证假设。

## 修改范围

`upstream/` 三文件来自 Linux v5.10 官方源码：
https://github.com/torvalds/linux/tree/v5.10/arch/arm64/crypto
保留原版权和 GPL 标识，仅改 glue 的 CCM 算法优先级 300 → 2000。
AES、CCM、认证标签及密钥计算没有修改，不降低无线安全等级。

原始下载 SHA256（glue 为修改前）：

- core.S: 97f50bc6f2d14298caef4f656b6586719508802e69dd11a1d7a43d1ba64e789e
- glue.c: 7fb734ffbf9f9ebc5aca04562ee4e6be817e3b31f2a2667ac4f0b927cfeb31c3
- setkey.h: b7c9bc2adb7785209de3dcf5064ee236cda370e3a6b513c00afd2ca72ee39505

候选模块只加载到本次内存，不覆盖 `/lib/modules`，不改设备树、initramfs、启动项，
不卸载 Tegra SE、不更换内核、不修改有线、不关联 Wi-Fi。
外部构建模块没有 NVIDIA 签名，会被内核标记为外部/未签名模块；用于有人看护的静止诊断。
正常重启恢复原安装模块行为；成功关联后若要永久化，必须另行评审并验证。

## 构建和测试

在与源码匹配的板端临时目录：

```bash
make -C /lib/modules/5.10.104-tegra/build M="$PWD" modules -j2
sha256sum aes-ce-ccm.ko go2_ccm_selftest.ko
```

禁止 `modules_install`。板端时钟异常会产生 make clock-skew 警告，不能据此跳过编译输出、
vermagic/hash 核对或运行测试。编译退出 0 不代表模块已加载或无线通过。

内建 `CONFIG_CRYPTO_MANAGER_DISABLE_TESTS=y`，所以 `/proc/crypto` 的 selftest passed
不等于实跑过加密测试。独立 selftest 模块验证默认 `ccm(aes)` 必须选 CPU，
并执行 RFC3610 Packet Vector 1 加密、解密及篡改标签拒绝；不使用真实密钥。
https://www.rfc-editor.org/rfc/rfc3610#section-8

`attended_prepare.py inspect` 只读。`apply --confirm CPU_CCM_TEMPORARY` 还必须提供审阅的
`--cpu-sha256` 和 `--test-sha256`，在 sudo 终端运行；要求 wlan0 未连接、无全局地址、
无相机/任务进程及运行容器，原 CPU 模块不存在，内核及基线符合。
加载与测试失败会尝试只卸载本脚本加载的模块，绝不 force。

通过后记录 root 所有的 `/tmp/go2_ccm_cpu_*.json` 确切路径。
结束无线测试并断开测试连接后，可用 `restore --confirm CPU_CCM_TEMPORARY --state <确切路径>`
恢复；拒绝跨 boot_id 操作或强制卸载使用中的模块。若无法安全卸载，保持任务停止并正常重启。

候选修复通过标准：默认 CPU CCM、已知答案测试通过，再做关联/静止稳定性/无线实际回程及
吞吐对照，最后才加入相机；任何一步都不自动启动 D1 或 Go2 控制。
