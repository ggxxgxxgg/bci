# BCI 采集固件

本项目使用 nRF52833 通过 SPI 读取 RHS2116 的 16 路 AC 数据，并通过蓝牙低功耗发送给上位机。设备以 0 dBm 广播为 `CQUT BCI LowPower`，提供 FADE、电池和设备信息服务。电池服务暂时返回 Zephyr 默认值 100%，应用默认关闭日志。

## 采集与硬件

- FAD1 接收 JSON 命令，FAD2 返回命令结果，FAD3 发送 240 字节的 V4 采集包。每包含 `0x04`、24 位首样本时间戳、6 个 16 位微秒偏移和 7 组 16 路无符号 16 位 AC 值。多字节字段使用大端序。
- 默认采样率为每通道 500 Hz。命令 8 支持 100–2000 Hz、转换标志、模拟带宽和 DSP 截止档位。周期定时器唤醒采样线程，缓冲队列交给蓝牙工作任务发送。
- SPI3 的 MOSI、MISO、SCK 和低有效 CS 分别为 P0.13、P0.20、P0.17、P0.15。固件将 P0.24 上的刺激使能保持为低，拉高 P0.08 上的 LT3471 使能，等待 100 ms 后拉高 P0.31 上的 RHS2116 VDD 使能，再等 10 ms 初始化芯片。初始化失败时会保留供电，便于通过蓝牙和实板测量定位问题。

连接上位机后，确认 ATT MTU 至少为 243，订阅 FAD2 和 FAD3，发送命令 8 设置采样率，命令 3 开始采集，命令 5 停止。详见[数据协议格式说明](src/lib/rhs2116/doc/数据协议格式说明.md)。

联调时使用支持 FAD3 V4 的上位机。仓库中的 `tools/fade_test_host.py` 仍解析旧版 FAD3。

## 普通构建

在已配置 Zephyr 工具链的 west 工作区运行以下命令。已安装 MCUboot 的设备使用下一节的 OTA 构建进行 SWD 烧录。

```sh
app=/Users/guo/Guo/pro/nrf/bci
west build --no-sysbuild -b nrf52833dk/nrf52833 -d "$app/build_normal" "$app"
west flash -d "$app/build_normal"
```

## 蓝牙 OTA

Sysbuild 同时构建 MCUboot 和签名应用。MCUmgr SMP 通过加密的蓝牙链路接收镜像，MCUboot 使用双槽交换支持试运行和回滚。两个镜像均使用内部 32.768 kHz RC 时钟，并禁用 UART0，让 P0.08 用于 LT3471 使能。

### 构建与签名

项目沿用 `key/signing.pem` 中的 ECDSA P-256 私钥。Git 忽略 `key/`，已部署设备的后续固件继续使用同一把密钥。只为新设备首次生成密钥时，可在项目目录运行以下命令。

```sh
(umask 077 && mkdir -p key && test ! -e key/signing.pem && imgtool keygen -t ecdsa-p256 -k key/signing.pem)
```

在 west 工作区运行。修改 `version` 可生成新版本，镜像头把 `1.0` 表示为 `1.0.0+0`。

```sh
app=/Users/guo/Guo/pro/nrf/bci
key="$app/key/signing.pem"
version=1.0

west build --sysbuild -b nrf52833dk/nrf52833 \
  -d "$app/build" "$app" -- \
  "-DSB_CONF_FILE=$app/ota/sysbuild.conf" \
  "-Dbci_EXTRA_CONF_FILE=$app/ota/app.conf" \
  "-DSB_CONFIG_BOOT_SIGNATURE_KEY_FILE=\"$key\"" \
  "-Dbci_CONFIG_MCUBOOT_IMGTOOL_SIGN_VERSION=\"$version\""

west build --sysbuild -b nrf52dk/nrf52832 \
  -d "$app/build_52832" "$app" -- \
  "-DSB_CONF_FILE=$app/ota/sysbuild.conf" \
  "-Dbci_EXTRA_CONF_FILE=$app/ota/app.conf" \
  "-DSB_CONFIG_BOOT_SIGNATURE_KEY_FILE=\"$key\"" \
  "-Dbci_CONFIG_MCUBOOT_IMGTOOL_SIGN_VERSION=\"$version\""
```

### 在 VS Code 中构建

在 nRF Connect 的 **Add Build Configuration** 中，选择目标板 `nrf52833dk/nrf52833`，将 **Build directory name** 填为 `build`，并选择 **Use sysbuild**。

在 **Extra CMake arguments** 下点三次 **Add Argument**，每个输入框粘贴一行。保留密钥路径两侧的双引号。

```text
-DSB_CONF_FILE=/Users/guo/Guo/pro/nrf/bci/ota/sysbuild.conf
-Dbci_EXTRA_CONF_FILE=/Users/guo/Guo/pro/nrf/bci/ota/app.conf
-DSB_CONFIG_BOOT_SIGNATURE_KEY_FILE="/Users/guo/Guo/pro/nrf/bci/key/signing.pem"
```

默认版本由 [ota/app.conf](ota/app.conf) 提供，目前是 `1.0`。保持 **Generate only** 未勾选，点击 **Generate and Build**。成功后，展开 `build` 可以看到 `bci` 和 `mcuboot` 两项。首次 SWD 烧录时选 `build` 父项，再点 **Flash**。

| 构建产物 | 用途 |
| --- | --- |
| `build/domains.yaml` | 列出两个构建域，记录先烧录 MCUboot 再烧录应用的顺序 |
| `build/mcuboot/zephyr/zephyr.hex` | MCUboot 引导程序 |
| `build/bci/zephyr/zephyr.signed.bin` | 手机上传用的签名应用固件 |

### 首次安装与手机升级

1. 首次安装时连接 SWD，执行 `west flash -d "$app/build"`，一起烧录 MCUboot 和应用。OTA 应用启动时会通过 RTT 打印 `bci firmware version: 1.0`。
2. 停止采集并断开上位机。用 **nRF Connect Device Manager** 连接 `CQUT BCI LowPower` 并按提示配对，上传 `build/bci/zephyr/zephyr.signed.bin`。
3. 选择 **Test Only** 并重启。重新连接确认版本，断开手机后用上位机验证采集。
4. 重新连接手机并选择 **Confirm** 保留新版本。验证回滚时，在确认前再次重启，检查设备是否返回上一版。上传中断时可以重新连接并重试。

保留首次安装的镜像和签名密钥，便于通过 SWD 恢复。
