# RHS2116 Zephyr 示例

| 示例参数 | 源码 | 预期 RTT 输出 |
| --- | --- | --- |
| `probe` | [probe.c](probe.c) | INTAN 芯片 ID、die revision 和通道数 |
| `single` | [single.c](single.c) | 每约 250 ms 输出通道 0 的 AC/DC 原始值和换算值 |
| `scan` | [scan.c](scan.c) | 每约 1 s 输出 16 路 AC/DC 原始值 |

[使用指南](../doc/使用指南.md) 提供供电、接线和排查步骤。示例使用 DK 的 SPI3 默认 Arduino 引脚，片选为 D10。使用其他接线时修改 [板级 overlay](boards/nrf52833dk_nrf52833.overlay)。

在已配置 Zephyr SDK 的终端里，先用 `realpath` 取工程的绝对路径，再进入自己的 west 工作区。例如，下方第一行在 blinky 工程根目录执行，第二行换成你的 west 工作区。

```sh
APP="$(realpath src/lib/rhs2116/example)"
cd /path/to/zephyr-workspace
west build -b nrf52833dk/nrf52833 -d "$APP/build/probe" "$APP" -- -DRHS2116_EXAMPLE=probe
west flash -d "$APP/build/probe"
```

打开 RTT 通道 0 后复位目标板。运行其他示例时，将构建目录末尾和 `RHS2116_EXAMPLE` 参数同时换为 `single` 或 `scan`，并用对应的构建目录烧录。
