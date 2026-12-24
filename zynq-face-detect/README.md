# Zynq-7000 人脸检测硬件加速

## 平台

- 板卡：ALINX AX7020（XC7Z020-2CLG400I）
- PL：3 层 CNN 加速器，AXI DMA 搬数，UART 与 PS 通信
- PS：Linux 用户态跑摄像头采集、UART 服务与显示

## 已验证结果

| 项 | 结果 |
|---|---|
| 逐层仿真 | L0–L3 与顶层 36 word 逐字节比对，0 mismatch |
| 单块 CNN | 板上 36/36 word 匹配，约 2.48–2.50 ms/块 |
| 3 tiles | 端到端约 7.3 ms，host 实测约 9.1 fps |
| UART | 3 Mbaud 下 3 块往返约 103 ms |
| 真人摄像头 | 正脸检出，红框基本包住整张脸，Score ≈ 0.97 |

## 实现要点

- 参考 RTL 存在 3 个阻塞性 bug，已修复并调整 BRAM 深度到 4096，详见提交记录。
- 加速器基址 `0x40000000`，DMA `0x40400000`；位流经 `/dev/xdevcfg` 加载。
- host 端 `uint8 → int8` 量化与 `img.hex` 反量化逐 word 核对一致。

## 目录

```
rtl/cnn_accel_top.v     加速器顶层（修复后版本）
tcl/build_bd.tcl         Block Design 与地址分配
tcl/ps7_params.tcl       PS7 参数
tcl/package_core.tcl     封装 IP
mem/                     权重与输入 .mem
sim/                     逐层比对、离线评测脚本与测试向量
host_scripts/            采集脚本
board_scripts/           板端 UART 服务与测试
```

## 说明与限制

- 本工程基于课程实验提供的参考 RTL 修改，只保留个人改动后的版本；原始课件、实验手册、位流二进制未入库。
- 4 MB 位流不便入库，按 `tcl/build_bd.tcl` 重新综合即可生成。
- 加速器面向固定 3 层小网络，输入尺寸与层参数写死，不做通用 CNN 支持。
