# 简易数字扩频信号收发机

2026 年盟升杯竞赛高年级组 F 题。系统采用两块 STM32H743ZIT6，分别构建 1 Mcps 直接序列扩频发射终端和数字同步接收终端，支持 4 MHz 定频载波、±5 kHz 正弦变频、本地已知伪码同步以及载波自动恢复。

[竞赛原题 PDF](docs/problem-statement.pdf) · [设计报告 PDF](docs/design-report.pdf)

![系统总体结构](docs/figures/system.png)

## 系统设计

| 终端 | 核心器件 | 功能 |
| --- | --- | --- |
| 发射端 | STM32H743、AD9959 | TIM1 与 DMA 连续发送 1000 chip 伪码，CH0 输出 A，CH1 通过硬件相位选择输出 BPSK 扩频信号 C |
| 接收端 | STM32H743、AD9226、AD9834 | 20 MSPS 连续采样、循环相关捕获、连续码时钟同步、数字锁相及载波输出控制 |
| 显示 | TJC 串口屏 | 分别显示载波锁定、伪码锁定状态 |

发射端与接收端采用独立时钟，C 与 C′ 通过 50 Ω 同轴电缆连接。A、C、A′、C′ 使用 SMA 接口，B 与 B′ 为数字电平。

## 信号模型

将题定二进制伪码映射为双极性码：

```math
b_k\in\{0,1\},\qquad d_k=1-2b_k
```

发射端产生未调制载波 A 与扩频信号 C：

```math
\begin{aligned}
u_A(t)&=U_A\cos\theta(t),\\
u_C(t)&=U_Cd(t)\cos\theta(t).
\end{aligned}
```

码率为 1 Mcps，周期 1000 chip，即码片宽度 1 μs、完整码周期 1 ms。4 MHz 定频载波的周期为 250 ns。矩形码片形成约 3–5 MHz 的主瓣。

![理论扩频频谱](docs/figures/spectrum.png)

变频模式采用：

```math
f_A(t)=4\times10^6+5\times10^3\sin(0.2t)\ \mathrm{Hz}
```

频率范围 3.995–4.005 MHz，变化周期约 31.416 s。AD9959 两路频率字在同一次 IO_UPDATE 生效，载波与伪码持续生成，A/C 开关控制模拟输出。

DDS 的频率控制字为：

```math
\mathrm{FTW}=\mathrm{round}\left(\frac{2^N f_{\mathrm{out}}}{f_{\mathrm{clk}}}\right),\qquad
\Delta f=\frac{f_{\mathrm{clk}}}{2^N}
```

AD9959 使用 475 MHz 系统时钟、32 位频率字；AD9834 使用 75 MHz 主时钟、28 位频率字。

## 接收算法

![接收端信号处理流程](docs/figures/receiver-flow.png)

### 载波粗测频和伪码捕获

AD9226 以 20 MSPS 采集 12 位数据，每个码片含 20 个样点，每帧 20 000 个样点。平方操作消除双极性码符号，得到用于粗测频的二倍频分量：

```math
x^2(t)=\frac{U_C^2}{2}\bigl[1+\cos(2\theta(t))\bigr]
```

粗测频后进行复数下变频，对 1000 chip 已知本地码执行循环相关，利用相关能量峰定位码周期中的位置：

```math
R(\tau)=\sum_n z_n\,d(n-\tau),\qquad
\hat{\tau}=\mathrm{arg\,max}_{\tau}|R(\tau)|^2
```

捕获后采用局部相关及抛物线插值跟踪码相位。B′ 由本地 ROM 码表输出，相关峰只用于同步本地时间基准。

### 连续码时钟 DLL

输出路径独立维护本地码时钟。对最多 192 个相关码头、最长 960 ms 的观测执行稳健回归，估计码周期和码相位；滤波后的残差通过小幅周期调整逐渐收敛。

```math
P_{\mathrm{cmd}}=\widehat P+\Delta P,\qquad
\Delta P=\mathrm{clip}\left(\frac{e_f\widehat P}{f_{\mathrm{TIM}}T_{\mathrm{corr}}},-L,L\right)
```

其中 $e_f$ 是滤波并扣除死区后的相位误差（计数），$f_{\mathrm{TIM}}=200\,\mathrm{MHz}$，$T_{\mathrm{corr}}$ 为相位修正时间常数，$L$ 为周期校正限值。稳态相位误差死区为 3 ns，每个完整码周期的校正量限制在 ±0.18 个 5 ns 计数；持续相位偏离时切换至 100 ms 短窗。TIM2 与 TIM3 配合 DMA 直接输出 PF10，校准相对延迟目标为 +100 ns。

### 载波数字锁相

对齐的本地已知码移除扩频信号的 180° 翻转。相关复相角给出输入载波相位，AD9834 的 S1 边沿由接收端 TIM2 输入捕获，形成闭环反馈。

```math
e_\phi=\mathrm{wrap}(\hat\theta_{\mathrm{in}}-\hat\theta_{\mathrm{DDS}}),\qquad
f_{\mathrm{cmd}}=f_{\mathrm{base}}+K_pe_\phi+K_i\int e_\phi\,dt
```

固定载波采用窄带相位 PI，频率字每批最大变更 2 LSB。变频模式建立相位（周）、频率和频率变化率联合状态模型：

```math
\begin{aligned}
\varphi(t+\Delta t)&=\varphi(t)+f(t)\Delta t+\frac{1}{2}a(t)\Delta t^2,\\
f(t+\Delta t)&=f(t)+a(t)\Delta t.
\end{aligned}
```

稳定变频跟踪时，TIM2_CH3 每 2 ms 独立预测并更新 AD9834 的频率控制字。

### 输出状态

| 接收状态 | A′（AD9834 S3） | B′（PF10） |
| --- | --- | --- |
| 等待有效 C′ | 频率字为零，模拟 DAC 关闭 | 关闭 |
| 捕获 | 按实测频率启动 S1 反馈，DAC 保持关闭 | 等待码同步 |
| 锁定 | 清除 SLEEP12，输出恢复载波 | 输出同步本地码 |
| 失锁 | 关闭模拟 DAC，重新捕获 | 码失锁时关闭 |

## 硬件连接

### 发射端

| 信号 | H743 引脚 / 模块端口 |
| --- | --- |
| B / PN 相位选择 | PA4（B）、PA2（AD9959 P1） |
| AD9959 串行控制 | PG0（CS）、PB1（SCLK）、PG10（SDIO0）、PA8（SDIO3） |
| AD9959 复位及更新 | PA10（RESET）、PA9（PWRDN）、PB0（IO_UPDATE） |
| A、C | AD9959 CH0、CH1 |
| A / C / FM / HOLD | PB12 / PB13 / PB14 / PB15，常开按键接地 |

[发射端详细电路原理图](docs/figures/tx-schematic.png)

### 接收端

| 信号 | H743 引脚 / 模块端口 |
| --- | --- |
| C′ | AD9226 模拟输入 |
| AD9226 D0–D11 | PC6、PC7、PC8、PC9、PC11、PB6、PB8、PB9、PC10、PC12、PB5、PD2 |
| AD9226 时钟和同步 | PB14（20 MHz CLK）至 PA6（PIXCLK）；PF11 至 PB7（VSYNC）；PA4（HSYNC）；PF7（OTR） |
| AD9834 控制 | PA3（FSYNC）、PA5（SCLK）、PA7（SDATA）、PB0（RESET）、PB1（SLEEP）、PB10（FSELECT）、PB11（PSELECT） |
| A′ / B′ | AD9834 S3（OUT2）、PF10（ADC-F10 SMA） |
| S1 本机反馈 | AD9834 S1 → PF14 SMA → PA1 短接线 |
| 锁定指示 | PB12（伪码）、PB13（载波） |
| TJC 串口屏 | PB4（TX）→ RX，PB3（RX）← TX，115200 / 8N1，共地 |

[接收采样电路](docs/figures/rx-adc-schematic.png) · [接收恢复与显示电路](docs/figures/rx-dds-schematic.png)

## 构建与烧录

依赖：CMake 3.22+、Ninja、Arm GNU Toolchain（`arm-none-eabi-gcc`）、STM32CubeProgrammer。两套工程可独立编译；SDK、HAL、CMSIS 所需源码及许可文件随工程保存。

Windows 使用 STM32CubeCLT 时，在 PowerShell 设置安装目录和工具路径：

```powershell
$env:STM32_CUBECLT = 'D:\STM32CubeCLT_1.21.0'
$env:Path = "$env:STM32_CUBECLT\CMake\bin;$env:STM32_CUBECLT\Ninja\bin;$env:STM32_CUBECLT\GNU-tools-for-STM32\bin;$env:Path"
```

分别在 `firmware/tx`、`firmware/rx` 目录运行：

```shell
cmake --preset Release
cmake --build --preset Release
```

`build/Release` 生成 ELF、HEX 和 BIN。使用 STM32CubeProgrammer 通过 ST-LINK 烧录对应终端的 HEX，起始地址为 `0x08000000`。

VS Code 分别打开两套工程的根目录，选择 STM32 扩展以及 CMake 构建预设；发射端 ST-LINK 调试端口为 42430，接收端为 42440。

预编译固件：[发射端 HEX](prebuilt/H743_AD9959_TX.hex) · [接收端 HEX](prebuilt/H743_AD9226_RX.hex) · [SHA-256](prebuilt/SHA256SUMS.txt)。

## 测试记录

| 测试项目 | 结果 |
| --- | --- |
| 定频载波实板调试 | A/A′ 同频，观察到约 2–3 ns 相对边沿抖动 |
| 伪码延迟校准 | 原始约 +240 ns，提前 140 ns，目标 +100 ns |
| 无输入状态 SWD 读取 | 频率字为 0、模拟输出使能为 0、B′ DMA 未启动 |
| 连续码时钟含噪模型，−10 ppm | RMS 误差由 15.14 ns 降至 5.79 ns |
| 变频启动软件捕获模型 | 中心、上峰、下峰的锁定时间分别为 0.153 s、0.117 s、0.117 s |

主机算法测试程序位于各工程 `Tests` 中。在安装本机 GCC 的 Windows PowerShell 中运行：

```powershell
pwsh -File tools/test-host.ps1
```

## 文件结构

| 路径 | 内容 |
| --- | --- |
| [`firmware/tx`](firmware/tx) | 发射端 CMake 工程、AD9959 驱动、DMA 码生成、按键及变频控制 |
| [`firmware/rx`](firmware/rx) | 接收端 CMake 工程、AD9226 采样、循环相关、DLL、载波锁相、AD9834 与 TJC 驱动 |
| [`docs/figures`](docs/figures) | 系统框图、频谱、软件流程及详细电路原理图 |
| [`docs/design-report.pdf`](docs/design-report.pdf) | 盟升杯完整报告，含电路图和重要源程序附录 |
| [`docs/design-report.docx`](docs/design-report.docx) | 可编辑 Word 报告 |
| [`docs/problem-statement.pdf`](docs/problem-statement.pdf) | 2026 年盟升杯 F 题原始题目及伪码附件 |
| [`prebuilt`](prebuilt) | TX/RX Release 固件及校验值 |

接收端的连续码时钟及动态载波跟踪实现参考 GNSS-SDR、GNU Radio 和 PocketSDR 的同步环思路。STM32 HAL、CMSIS 和 USB 驱动的版权及许可信息保留在各源码目录中。
