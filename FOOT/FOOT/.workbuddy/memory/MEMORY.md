# FOOT 项目长期记忆

## 硬件与工具链
- MCU：STM32F030K6Tx（LQFP32），CubeMX 6.1.2，FW_F0 V1.11.6，工程名 FOOT。
- 工具链：MDK-ARM V5.27（Keil uVision）+ **ARM Compiler 5**（uvprojx 中 `<uAC6>0</uAC6>`），
  **启用 MicroLib**（`<useUlib>1`）。
- 时钟：HSI → PLL×12 → SYSCLK 48 MHz，APB1 = 48 MHz。
- 外设：
  - USART1：PA9 = TX，PA10 = RX，**115200-8-N-1**，无硬件流控，异步模式。`MX_USART1_UART_Init()` 已生成，串口已可用，无需重写初始化。
  - ADC：PA0~PA7 = ADC_IN0~IN7（8 通道，疑似鞋垫压力采集）。
  - SWD：PA13/PA14。
- 代码分区：只改 `/* USER CODE BEGIN ... */` 与 `/* USER CODE END ... */` 之间，保持 CubeMX 可重新生成。

## 编码事实（重要，勿再判断错）
- `Core/Src/main.c` 原始编码 = **UTF-8 无 BOM + CRLF**，6756 字节，229 行。**不是 GBK。**
- 坑：UTF-8 的中文字节几乎都是合法 GBK 双字节序列，所以"能按 GBK 解码"**不能**推出是 GBK。
  判断方法：用「文件总字节数 + 首个 UTF-8 解码错误偏移」两个锚点做交叉验证
  （例：main.c 首个解码错误在偏移 2785，正好是"样"的 UTF-8 起始，且整文件按 UTF-8 编码恰好 6756 字节 → 判定 UTF-8）。
- 原文件偏移 2785 处曾有一个损坏字节（"样"的中间字节 A0 被写成 3F），已顺手写回正常汉字。

## 编译验证（可用！）
- Keil 已装在 **`D:\keil5`**，编译器 **ARMCC V5.06 update 5 (build 528)**。
- 命令行批量编译：`D:\keil5\UV4\UV4.exe -b "<工程>.uvprojx" -j0 -o "<日志>.log"`
  （Git Bash 直接调用会被沙箱拒绝执行，**要用 PowerShell 工具**跑）。
- 基线：还原版 Code=7236 / 0 Error 0 Warning；串口发送版 Code=6440。

## 串口发送中文的写法
- 需要"保证线上字节是 UTF-8"时，**不要直接写中文字符串字面量**，改用十六进制转义，
  例如 我=`\xE6\x88\x91`、爱=`\xE7\x88\xB1`、你=`\xE4\xBD\xA0`。
  这样源文件编码和编译器字符集都不会影响实际发出的字节。

## 用户偏好
- 中文交流，代码注释用中文；偏好单文件、简洁实现，只要能用的完整代码。
- 每次改动后喜欢先看结论，再决定是否迭代。
