# FPGA 多功能数字秒表

## 平台

- 开发板：EGO1（XC7A35T-1CSG324C）
- 时钟：100 MHz 板载晶振
- 显示：6 位七段数码管，1 kHz 动态扫描
- 输入：4 个按键（启动/暂停、计圈、复位、查看）

## 设计

- **5 状态机**：`S_IDLE → S_RUN → S_TMR / S_STOP → S_VIEW`，按键经 10 ms 消抖后产生单周期脉冲。
- **时基**：100 MHz 分频出 10 ms 计时节拍，再累加分、秒、百分秒，显示为 `mm:ss:cs`。
- **圈速**：RUN 态下按计圈键锁存当前值，最多保存 4 组（`lap_mc/lap_sc/lap_cs[0..3]`），VIEW 态循环回看。
- **显示**：1 kHz 位扫描，段码与位选分离，避免闪烁。

## 文件

```
rtl/stopwatch.v       顶层：状态机、时基、圈速存储、扫描显示
rtl/stopwatch_tb.v    仿真：复位、启动、暂停、计圈
rtl/stopwatch.xdc     引脚与电平约束（EGO1）
```

## 构建

Vivado 新建工程，加入 `rtl/stopwatch.v` 与 `rtl/stopwatch_tb.v`，约束用 `rtl/stopwatch.xdc`，综合—实现—生成比特流。

## 已知限制

- 第 6 位数码管存在显示异常，最终版本未定位到具体原因；其余位与计时、圈速功能正常。
- 按键为机械按键，10 ms 消抖在快速连按场景下仍可能丢一次计圈。
