F103_FOC 开发路线
STM32F103 + DRV8313 + MT6701  |  2026-12-03

当前任务：让电机上电后可靠待机，故障时停止输出。
下一步只写 User/Motor_System.c 里的 PWM_Idle()，验收通过后再接保护和运行输出。

一、先弄清当前程序在做什么

主循环
  Motor_Task() 读取 MT6701，Usart_Task() 每 10 ms 发送一帧 VOFA 数据。

实时控制入口
  TIM1 CH4 的 OC4REF → TRGO → ADC1、ADC2 同步注入采样
  → ADC1 回调读取 U、V 两相 → 累计 1024 组数据求零点
  → 计算 Iu、Iv、Iw → Motor_System_Run() → Current_Open_Loop()
  → 正余弦、反 Park、SVPWM → 得到 DutyCycleA、B、C。

当前代码已经能计算三相比较值，尚未把计算结果写入 TIM1 的 CCR1～CCR3。
Motor_System_Run() 只判断 Ubus > 0。Ubus 在 param.c 中暂填 12 V，
这个条件无法确认母线实际电压、驱动状态或启动意图。
当前 ADC 校准结束后才调用系统调度，后续要让故障检查也覆盖校准阶段。

二、文件分工（均在 User 目录）

  param.h / param.c        全局 System、参数初始化、ADC 中断入口
  Motor_System.h / .c      运行状态、模式选择、分频、保护、PWM 写入
  Encoder.h / .c           原始角度、方向、零点、跨零、差分和 PLL 测速
  Current.h / .c           电流偏置校准、两相换算、重建 Iw = -Iu - Iv
  Sensoruse.h / .c         有感开环、电流环、速度环、位置环
  foc_drv.h / .c           Clarke、Park、反 Park、SVPWM
  pid_drv.h / .c           PID_Control()、PID_Clear()
  math_drv.h / .c          正余弦查表、限幅
  Usart_can.h / .c         VOFA 串口通信

三、控制周期和执行顺序

  任务                   标称频率      周期       调度方式
  ADC、保护、电流环      20 kHz        50 µs      每次 ADC 回调
  速度估算、速度环        5 kHz       200 µs      每 4 次回调
  位置环、轨迹规划        1 kHz         1 ms      每 20 次回调
  VOFA 发送             100 Hz         10 ms      主循环按时间执行

  SpeedCnt、PosCnt 都按 ADC 回调计数。第 20 次三个环同时到期，
  先更新反馈，再依次执行位置环、速度环、电流环，最后计算并提交 PWM。
  外环没到期时，内环沿用上一次目标值。
  验收：每 20000 次有效调度，对应 5000 个速度周期、1000 个位置周期。
  测量三个环同时执行时的最长耗时，确保在下一次采样前完成。

  当前编码器由主循环读取，串口阻塞会改变两帧间隔。使用固定 200 µs
  测速前，需保证每次拿到对应时刻的新样本。电流环还要检查角度时效。

四、运行状态和运动模式

  上电 → MOTOR_INIT → MOTOR_CALIB → MOTOR_IDLE
  待机收到启动命令 → 检查故障、校准和反馈 → 按需 MOTOR_ALIGN → MOTOR_RUN
  收到停止命令 → MOTOR_STOP → MOTOR_IDLE
  任何状态检测到故障 → MOTOR_FAULT → 故障解除并手动复位 → MOTOR_IDLE
  复位后需要新的启动命令。零点对齐会主动给绕组加电，单独授权进入。

  运行模式                 输入                 输出关系
  MOTOR_VOLTAGE_OPEN       Uq（V）              编码器电角度 → 反 Park → SVPWM
  MOTOR_CURRENT            Iq（A）              D/Q 电流 PI → Ud、Uq
  MOTOR_SPEED              转速（RPM）          速度 PI → Iq 给定 → 电流环
  MOTOR_POSITION           位置（°）            位置环 → 速度给定 → 速度环 → 电流环

  现有 Current_Open_Loop() 使用编码器角度，直接给定电压。
  固定电压下的实际电流随转速和负载变化，零转速时尤其需要限流。

五、按顺序开发，每次验证一项

[ ] 1. 待机和输出管理
    先在 param.h 中引入 Motor_System.h，把 Motor_Struct Motor 加入 System。
    PWM_Idle() 清零 Ud、Uq，统一设置三相软件比较值和 CCR1～CCR3。
    当前为 PWM2、高有效、ARR = 1799，待机三相均取 PWM_INIT_CCR = 1800。
    CCR4 = 1790 专用于采样。三相同低属于低侧制动，转动时仍会有阻力。
    电机断开后验证上电和复位，确认 PA8、PA9、PA10 都为低。
    断电后再接线。若静止电源电流异常，先切断母线并排查。

[ ] 2. 保护和运行输出
    Motor_Protection() 检查 PB12 低有效 nFAULT、TIM1 刹车标志和相电流。
    软件过流阈值依据实板和电机额定参数确定，保留硬件刹车。
    PWM_Update() 仅在允许输出时统一提交三相比较值。
    禁用、故障或反馈失效时撤销运行输出，避免保留上一帧占空比。
    验收：上电默认待机，故障后锁定，解除故障不会自动重新启动。

[ ] 3. 编码器校准
    排查此前原始值在零点附近跳到半圈的现象，检查 SPI 传输结果。
    确认 7 极对、方向 Enc_Dir 和零点 RawOffest，统一角度与速度的正方向。
    验收：机械轴一圈对应 7 个电周期，ElecAnglePu 始终在 [0, 1)。
    已知电角度 0° 和 90° 处，标幺值应分别接近 0（或 1）和 0.25。

[ ] 4. 有感电流开环
    核对实际母线电压、电流方向、相序和输出限幅。
    先验证软件计算。Ud = Uq = 0 时，当前 SVPWM 计算值三相约为 899。
    待机分支写入 1800，运行计算得到 899，两者对应不同的输出状态。
    确认保护有效后，再用限流电源做带电验证。

[ ] 5. 电流闭环
    相电流 → Clarke → Park → D/Q 轴 PI → 电压矢量限幅 → 反 Park → SVPWM。
    验收：零给定时电流接近零，小幅给定时反馈方向正确，停止后积分清零。

[ ] 6. 速度环和位置环
    先对比差分与 PLL 测速，验证正反转及跨零。电角转速 = 机械转速 × 极对数。
    速度环输出限制为允许的 Iq，位置环输出限制为允许的转速。
    多圈位置使用连续累计值，进入位置模式时用当前位置初始化目标。

六、调试时先看这些量

  校准     sys.Adc.CalibEndFlag、IuOffset、IvOffset
  电流     sys.Adc.IuReal、IvReal、IwReal
  编码器   sys.Encoder.RawAngle、ElecAnglePu
  测速     sys.Speed_PLL.MechanicalSpeed、ElectricalSpeed
  输出     sys.Foc.DutyCycleA/B/C，对照 TIM1->CCR1、CCR2、CCR3
  状态     加入 Motor 成员后看 sys.Motor.State、Mode、Enable、Error

每完成一项，记录实际波形或数值再打勾。上面的验收值是预期值。