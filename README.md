足底压力步态检测系统
一个基于柔性压力传感器的鞋垫式步态检测系统。
采集走路时的足底压力变化，用 STM32 判断脚何时踩地、何时抬起，识别步态相位，并给每个动作打上时间标记。
课程设计项目，固件基于 HAL 库开发。
硬件部分
整套硬件由三部分组成：柔性压力鞋垫、主控采集板、锂电池。

柔性压力鞋垫
<img width="4284" height="5712" alt="358d10bb2d6c60134f673e22a06a908" src="https://github.com/user-attachments/assets/1c18c263-9aa2-45b3-899e-4fab466d1c4d" />
- 型号：ZNX-01 柔性压力片
- 数量：8 个圆形感应点
- 分布：后跟 3/4/5 号点，前脚掌 1/2/6/7/8 号点
- 引出：柔性排线接到主控板

主控采集板
<img width="4284" height="5712" alt="f8d88f22fa0b42dae6caf540ba6a625" src="https://github.com/user-attachments/assets/f37a68ec-dae6-462b-96f8-18cdc803935d" />
- 主控：STM32F030K6
- 信号链：4.7kΩ 分压 + 运放缓冲滤波
- ADC + DMA 一次搬运 8 路数据
- 采样率 100Hz（每 10ms 一帧）
- 蓝牙模块：VG6328A，SPP 透传
- 串口：USART1，115200-8N1

电源
<img width="4284" height="5712" alt="8ddbdb02ec0f32560c578ad47659dd0" src="https://github.com/user-attachments/assets/98551162-1812-4fbb-9e4e-de77befa7594" />
- 聚合物锂电池，红黑线接板子电源口

  整机连接
  <img width="4284" height="5712" alt="074f3f898b18d7d8128c39441cb55cd" src="https://github.com/user-attachments/assets/ee8011d7-4a22-4189-8277-f7cad90fd00e" />
  - 鞋垫排线接主控板，板子接电池供电
- 电脑蓝牙配对后生成虚拟串口
- VOFA+ 打开该串口实时看波形

软件部分
工程结构
- CubeMX 生成的 HAL 工程
- Keil5 中编写、编译
- 改动写在 USER CODE BEGIN / USER CODE END 之间
数据处理
- 3 点中值滤波，滤掉偶发尖峰
- 上电采 1 秒空载作零点，后续计算扣除零点
- 若上电时鞋垫被压着，自动放弃并重新采样
- 电压查表换算成重量
- 0.1kg 死区 + 8 帧滑动平均 + 整体标定系数
步态识别
- 四状态机：
  - 1 = 踮脚（前脚掌支撑、后跟抬起）
  - 2 = 悬空
  - 3 = 后跟落地
  - 4 = 全掌落地
- 0.4kg / 0.25kg 回差阈值
- 状态切换需连续 3 帧确认，防止抖动
- 完成一次完整迈步后步数加 1
- 记录本步用时（步态周期），换算成步频
- 每帧附带开机毫秒时间戳
发送
- 数据以 50Hz 发出，降低蓝牙压力
- 采样与步态判定仍为 100Hz
上位机
- VOFA+，FireWater 协议，波特率 115200
- 实时观察 8 路压力、重量、步态状态
- 支持录制与回放
输出数据格式
每帧一行，逗号分隔：
ADC1,ADC2,...,ADC8,KG,G,STEP,TIME,CYCLE,CADENCE

各通道含义见下图：
<img width="819" height="749" alt="3c51664c09fdb6eeaf5b3c3326518f4" src="https://github.com/user-attachments/assets/fb0132f1-7b8b-43f5-adae-6db47dbb7251" />

- ADC18：原始值 04095，空载接近 4095
- KG：总重量（kg）
- G：步态状态 1~4
- STEP：步数
- TIME：开机时间（秒）
- CYCLE：上一步用时（秒）
- CADENCE：步频（步/分钟）
- VOFA+ 中对应通道 I0~I13

功能实现情况
已实现
- 足底压力采集
- 踩地 / 抬起判断
- 四相位步态识别
- 步数统计
- 时间特征提取
已知限制
- 单点 10kg 量程，换算用通用曲线
- 重量读数存在误差
- 按老师要求暂不做精确标定
- 项目重点放在步态识别与时间特征
演示
点击观看完整演示录屏（VOFA+ 实时波形，走路时压力点周期性下压回弹）：
https://github.com/user-attachments/assets/be35b7b9-1fba-4a9f-8a7f-4b15f4451c51

波形截图：
<img width="1945" height="1305" alt="066e6d7a1acf443950949fe8c9086df" src="https://github.com/user-attachments/assets/9898ff39-c79f-4214-9151-0e8ed38dba57" />
<img width="1945" height="1305" alt="0620bc88b6d353bfb5546674a0c4b04" src="https://github.com/user-attachments/assets/60df184a-140d-4ced-86b1-fd1a6cb1cafd" />
<img width="1945" height="1305" alt="0ded5bb4afc428ff62c4bce6c29c8f9" src="https://github.com/user-attachments/assets/b69c17e1-d416-4f1d-9ee4-cd52def480f4" />
<img width="1945" height="1305" alt="df52a70a0dcc3e813e406e65541e6e3" src="https://github.com/user-attachments/assets/cfacf12f-053f-4277-8d82-2967c8e65afb" />


  
