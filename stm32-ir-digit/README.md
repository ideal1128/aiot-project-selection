# STM32 红外手写数字识别

## 硬件

- 主控：STM32G0B1RBT6（Cortex-M0+，64 MHz）
- 传感：8 路红外对管，覆盖书写区域，扫描反射强度
- 采集：12-bit ADC + DMA 连续扫描，UART 115200 输出
- 板级：自制双层板，AMS1117-3.3 供电、CH340N 串口、共阴数码管显示

## 设计

1. 8 路红外通道按行列扫描，得到一笔书写过程的强度序列；
2. ADC 多通道扫描 + DMA 搬运，按帧打包；
3. 归一化后送入 X-CUBE-AI 部署的 int8 CNN，输出 0–9 分类；
4. 结果送数码管显示，同时经 UART 上报原始特征，便于离线复算。

模型与权重在 `X-CUBE-AI/App/`（`network.c`、`network_data_params.c`），CubeMX 配置在 `infrared_scanner.ioc`。

## 结果与限制

- 5 折交叉验证准确率 **56.2%**。样本规模小、书写者数量有限，这个数字只说明采集—训练—部署链路跑通，不代表实际识别率。
- 训练数据、个人实验报告未包含在本仓库。
- 仓库只保留 `Core/` 与 `X-CUBE-AI/`，`Drivers/`、`Middlewares/` 请用 STM32CubeMX 打开 `.ioc` 重新生成。

## 目录

```
Core/            应用与板级初始化（main.c、main_app.c 等）
scripts/         红外标定、全通道扫描的独立测试程序
X-CUBE-AI/       int8 网络与权重
infrared_scanner.ioc
```
