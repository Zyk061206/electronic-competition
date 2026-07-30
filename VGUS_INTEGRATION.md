# VTc070C34AN / VGUS 集成说明

## 接线与串口

- STM32 `PE8 / UART7_TX` → 串口屏 `RX`
- STM32 GND → 串口屏 GND，必须共地
- `PE7 / UART7_RX` 当前不使用
- UART7：115200、8 数据位、1 停止位、无校验
- VGUS 帧头：`A5 5A`
- CRC：关闭

屏幕工程 `CONFIG.txt` 中的 `R1=07`、`R3=A5`、`RA=5A`、
`R2=0C` 与上述设置一致。

## 板载按键

- `K1 / PE3`：切换 1T 和 3T 时域显示
- `K2 / PC5`：开始一次测量并刷新全部显示
- 两键均为低电平按下，软件采用约 20 ms 消抖

启动时先清除曲线通道 0 和通道 1。每次按 K2 只执行一次
4096 点 FFT；分析完成后连续写完全部数值和两条 320 点曲线，
发送期间不再重复执行 FFT。

## VGUS 变量地址

| 内容 | VP 地址 | MCU 发送值 |
|---|---:|---:|
| VPP | `0x1000` | `VPP(V) × 10000` |
| RMS | `0x1001` | `RMS(V) × 10000` |
| 基波频率 | `0x1002` | 16 位，`频率(Hz) ÷ 100` |
| 显示周期 | `0x1004` | `1` 或 `3` |
| 状态文本 | `0x1010-0x1015` | 12 字节 ASCII |
| C1/C2/C3 频率 | `0x1020/0x1022/0x1024` | 16 位，`频率(Hz) ÷ 100` |
| C1/C2/C3 峰值 | `0x1026-0x1028` | `峰值(V) × 10000` |

VPP、RMS、基波频率、保留字和周期作为一个连续 VP 数据块发送；
三组分量频率之间各保留一个 VP，再与三组幅值组成第二个连续数据块。
频率显示范围为 0.0～500.0 kHz，屏幕控件设置 1 位小数；缩放后最大值
5000，可安全使用 16 位有符号整数。状态文本包括 `READY`、
`ANALYZING`、`VALID` 和 `NO SIGNAL`。

## 曲线

- 通道 0：时域波形，320 点，控件数据中心 110、范围 0～220
- 通道 1：频谱，320 点，控件数据范围 0～150
- 两个曲线控件的描述指针必须为 `FFFF`
- 两个曲线控件的水平间隔均为 2；320 点正好覆盖 640 像素
- 每帧发送 32 点，共 10 帧；每次重绘前清除对应通道
- 1T 模式在 320 点内重建 1 个完整周期，3T 模式重建 3 个完整周期
- 时域波形去除 ADC 的直流偏置，并按当次波形自动缩放到控件高度
- 数值栏仍使用真实电压值，不受绘图自动缩放影响
- 频谱横轴按 0～500 kHz 映射，纵轴按本次最大分量归一化
- 已识别的谐波频率显示为精测基波频率的整数倍；独立 FFT 峰值仍用于
  确认谐波阶次和测量幅值
- 输入幅度使用 50 mVpp 与 250 mVpp 两点得到的过原点最小二乘增益校准

## 代码模块

- `ec_vgus.c/.h`：VGUS 二进制协议和 UART 中断发送
- `ec_two_button.c/.h`：两个低有效按键的轮询消抖
- `ec_g_vgus_display.c/.h`：测量触发、数值更新和双曲线状态机
- `ec_periodic_signal_analyzer.c/.h`：FFT 分量检测及分量相位

旧陶晶驰/Nextion 的 `ec_hmi`、`ec_signal_hmi` 和
`ec_g_waveform_hmi` 已从 26G 工程删除。

## 建议观察的 Debug 变量

```text
g_adc_start_status
g_adc_stream.error_count
g_g_measurement_app.result.valid
g_g_measurement_app.result.sampled_vpp_v
g_g_measurement_app.result.vpp_v
g_g_measurement_app.result.true_rms_v
g_g_measurement_app.result.fundamental_hz
g_g_measurement_app.result.component_count
g_g_measurement_app.result.components[0].observed_frequency_hz
g_g_measurement_app.result.components[1].observed_frequency_hz
g_g_measurement_app.result.components[2].observed_frequency_hz
g_g_measurement_app.result.components[0].relative_phase_deg
g_g_measurement_app.result.components[1].relative_phase_deg
g_g_measurement_app.result.components[2].relative_phase_deg
g_board_buttons.period_press_count
g_board_buttons.start_press_count
g_g_vgus_display.period_count
g_g_vgus_display.last_sent_period_count
g_g_vgus_display.state
g_g_vgus_display.completed_refresh_count
g_g_vgus_display.displayed_result_valid
g_g_vgus_display.last_vpp_mv_x10
g_g_vgus_display.last_rms_mv_x10
g_g_vgus_display.last_fundamental_khz_x10
g_g_vgus_display.last_component_khz_x10
g_g_vgus_display.last_component_mv_x10
g_vgus.started_frame_count
g_vgus.completed_frame_count
g_vgus.start_error_count
g_vgus.uart_error_count
```
