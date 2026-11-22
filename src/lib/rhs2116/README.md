# RHS2116 驱动

`src/` 提供可移植的命令、寄存器和采样接口，`interface/` 提供 Zephyr SPI 适配。驱动按大端字节序发送 32 位命令，每帧独立切换片选，按芯片的两帧延迟配对返回值。

先看 [芯片使用指南](doc/使用指南.md) 和 [可独立编译的 Zephyr 示例](example/README.md)。

## Zephyr 接线和调用

在板级 overlay 中选择实际接线对应的 SPI 控制器和 pinctrl，配置低有效的 `cs-gpios`，并在该控制器下加入类似的节点。例中的 `reg = <0>` 使用 `cs-gpios` 的第 0 项。

```dts
rhs2116: rhs2116@0 {
    compatible = "intan,rhs2116";
    reg = <0>;
    spi-max-frequency = <4000000>;
    spi-cs-setup-delay-ns = <20>;
    spi-cs-hold-delay-ns = <20>;
};
```

此适配层使用单端 SPI mode 0 和 8 位 SPI 字，以四个连续字节组成一帧。单端接线时将芯片 `LVDS_en` 置低。手册列出了供电和电平要求。仅做采集时可将硬件 `stim_en` 保持低电平。

```c
#include "driver_rhs2116_zephyr.h"

static const struct spi_dt_spec rhs_spi =
    RHS2116_SPI_DT_SPEC_GET(DT_NODELABEL(rhs2116));
static rhs2116_handle_t rhs;

int read_rhs2116(rhs2116_sample_t samples[RHS2116_CHANNEL_COUNT])
{
    return rhs2116_read_channels(&rhs, true, samples);
}

int initialize_rhs2116(void)
{
    int err = rhs2116_zephyr_bind(&rhs, &rhs_spi);

    return err == 0 ? rhs2116_init(&rhs) : err;
}
```

供电稳定后在采集线程中调用一次 `initialize_rhs2116()`，成功后调用 `read_rhs2116()`。同一芯片的访问应由应用串行化。初始化验证 INTAN 标识、芯片 ID 和通道数，用 CLEAR 初始化 ADC，配置 AC/DC 放大器并保持刺激禁用。默认采用 offset binary，按总 ADC 采样速率不超过 120 kS/s 配置偏置，并关闭依赖实际采样率的数字高通滤波器。可用寄存器接口按采样率调整偏置、带宽和 DSP 设置。

`rhs2116_read_channels()` 每次发 16 条转换命令及两条读取命令来收齐回包，适合调试和低速采集。连续采样可以用 `rhs2116_exchange()` 自行组织流水线，按发送顺序把回包归属到前两帧。Zephyr 同步 SPI 适配层有逐帧调用和片选延时开销，实际吞吐量须在板上测量。

触发型寄存器的读回值来自缓冲区。用 `RHS2116_FLAG_UPDATE` 一次提交全部触发型寄存器，更新发生在下一帧。写入回显只确认命令被接收。AC 换算接口返回 nV，DC 换算接口返回 µV，并按手册清除 DC 最低位。
