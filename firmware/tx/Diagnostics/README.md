# AD9959 寄存器回读诊断

本诊断固件保留原 ad9959 的四通道演示（CH0 ASK，CH1 FSK，CH2 PSK，CH3 10 MHz 参考），不改正式发射端引脚。上电后经 SDIO0 单线双向串行回读 AD9959 的实际寄存器，每秒经 H743 Type-C 的 USB CDC 输出一份报告，不占用网络端口。PA9、PA10 保持 DDS 的 PWRDN、RESET 控制，USB 使用 PA11/PA12，关闭 VBUS 检测。

- 编译：cmake --preset Debug -B build/Diagnostic -DTX_USB_DIAG=ON，随后 cmake --build build/Diagnostic。
- 诊断固件：build/Diagnostic/H743_AD9959_TX.hex。正式发射固件仍是 build/Debug/H743_AD9959_TX.hex。
- USB DFU 烧录后，从 0x08000000 启动，Windows 应出现 STM32 Virtual COM Port；打开串口等待 AD9959_DIAG BEGIN/END。串口参数 115200 8N1。
- step、writes、dwt 为 H743 本地软件信息。CSR、FR1、FR2、各通道 CFR/FTW/POW/ACR/CW1 为 SDIO0 读取的数据。
- FR1 预期 0xCC0000；10 MHz FTW = 0x0563B48C（按 475 MHz DDS 系统时钟向下取整，具体以公式为准）；CH3 预期 CFR=000300、ACR=0013FF。
- 若读回全 0、全 1 或明显不符合预期，应继续检查 CS、SCLK、SDIO0、SDIO3、IO_UPDATE 和供电；软件计数不代表 DDS PLL 锁定。若回读正确，仍需实测 SYNC_CLK 约 118.75 MHz 和 CH3 10 MHz。

正式发射端边运行边回读的独立构建：cmake --preset Debug -B build/TxDiagnostic -DTX_USB_DIAG=ON -DTX_DIAG_ORIGINAL_DEMO=OFF，随后 cmake --build build/TxDiagnostic。该版本与正式发射端的轻触按键行为一致，每秒报告 A/C/FM、PN DMA、初始化阶段和实际 DDS 寄存器。原始四通道演示仍在 build/Diagnostic。
