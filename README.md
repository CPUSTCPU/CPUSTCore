<div align="center">

# CPUSTCore

**面向 FPGA 的 32 位 LoongArch 乱序处理器核**

[![Test](https://github.com/CPUSTCPU/CPUSTCore/actions/workflows/test.yml/badge.svg)](https://github.com/CPUSTCPU/CPUSTCore/actions/workflows/test.yml)
[![Chisel](https://img.shields.io/badge/Chisel-6.7.0-DC322F)](https://www.chisel-lang.org/)
[![Scala](https://img.shields.io/badge/Scala-2.13.16-CB0000)](https://www.scala-lang.org/)

[English](README.en.md)

</div>

CPUSTCore 是一个使用 Chisel 实现、可综合的 32 位 LoongArch 乱序处理器核，面向
FPGA 实现与处理器微架构研究。仓库包含处理器源码、ChipLab 集成顶层、仿真顶层和
定向 Chisel 测试。

设计资料： [设计报告](docs/design.pdf) · [可编辑架构图](docs/drawio/CPUSTCore.drawio)

本实验分支的 [D3 动态预测版](#d3-动态预测版100-mhz) 已通过 100 MHz 布线后内部时序检查，尚未上板。

## 设计亮点

| | |
| --- | --- |
| **宽发射乱序后端** | 3 路整数、2 路访存发射，33 项 ROB，支持分支恢复与精确异常。 |
| **默认静态分支预测** | 条件分支后向预测跳转、前向预测不跳转。预解码处理 B 和 BL，后端解析 JIRL。 |
| **非阻塞访存系统** | Load replay、Store forwarding、4 项 MSHR、2 项写回缓冲和可选统一 L2 解耦 miss 与流水线。 |
| **面向 FPGA 的存储组织** | LVT PRF、Banked 队列和 Xilinx RAM wrapper 降低多端口存储与高扇出路径的实现成本。 |

## 微架构规格

| 项目 | 默认配置 |
| --- | --- |
| ISA / 数据宽度 | 32 位 LoongArch / 32 位整数数据通路 |
| 取指 / 译码 / 提交 | 4 / 3 / 3 指令每周期 |
| 发射 | 3 路整数 + 2 路访存 |
| ROB / 物理寄存器 | 33 / 64 项 |
| IntIQ / MemIQ | 9 / 6 项 |
| Load Queue / Store Queue | 10 / 8 项 |
| 分支预测 | 默认静态预测，生成时可选动态 BPU |
| L1 ICache | 16 KiB，4-way，64 B cache line |
| L1 DCache | 8 KiB，2-way，双请求端口，64 B cache line |
| L2 Cache | 默认 64 KiB，4-way，可在 elaboration 时关闭 |

容量和开关的权威定义位于
[`Parameters.scala`](src/main/scala/Config/Parameters.scala) 与
[`MemoryConfig.scala`](src/main/scala/MemorySystem/MemoryConfig.scala)。

## 架构概览

![CPUSTCore 微架构概览](docs/architecture.svg)

Archify 源文件：[architecture.json](docs/architecture.json)。详细设计图：[CPUSTCore.drawio](docs/drawio/CPUSTCore.drawio)。

## 快速开始

### 环境

- JDK 17 或更新版本
- sbt 1.12.9（由 [`project/build.properties`](project/build.properties) 固定）
- 首次构建时可访问 Maven 依赖仓库
- Vivado 2023.2（仅 FPGA 综合、实现和 ChipLab 集成需要）

项目使用 Chisel 6.7.0 和 Scala 2.13.16，完整依赖见 [`build.sbt`](build.sbt)。

### 获取与验证

```bash
git clone --branch experiment/dcache https://github.com/CPUSTCPU/CPUSTCore.git
cd CPUSTCore
sbt --no-colors test
```

当前测试覆盖分支预测、访存 replay/flush、MSHR 合并、ICache/TLB 响应配对和
Load recovery 等关键行为。

## 仓库结构

```text
.
├── src/main/scala/
│   ├── Backend/              # Rename、Issue、Execute、ROB、Writeback
│   ├── Frontend/             # IFU、FTQ、IBuffer 与分支预测
│   ├── MemorySystem/         # Cache、LSQ、TLB、MSHR 与总线接口
│   ├── Decode/               # 预译码、主译码与功能单元译码
│   ├── Config/               # 核心参数和公共硬件函数
│   └── Utils/                # 队列、RAM 和 FPGA wrapper
├── src/test/scala/           # Chisel 定向测试
├── docs/
│   ├── architecture.svg       # GitHub 展示用架构概览
│   ├── architecture.json      # Archify 架构图源文件
│   ├── drawio/               # 可编辑架构图
│   │   └── CPUSTCore.drawio
│   └── design.pdf            # 设计报告
```

物理目录按微架构组织；Scala 源码统一使用 `CPUSTC.*` 顶层包名。

## FPGA 与 ChipLab

完整 ChipLab 功能、性能、综合实现和 bitstream 流程依赖外部 ChipLab 工程，
不包含在本仓库中。

### D3 动态预测版（100 MHz）

D3 保留 D2 的预测器，简化整数发射队列延迟唤醒目的寄存器的写使能。
生成参测 RTL 时须显式选择 `d3`，省略模式仍使用静态预测。

```bash
sbt 'runMain CPUSTC.GenerateChipLabTop single d3'
```

Vivado 2023.2，`xc7a200tfbg676-2`，沿用 ChipLab 工程策略。时序单位为 ns。

| 全片时序 | WNS | TNS | WHS | THS | Setup / Hold 负端点 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 综合后 | −0.139 | −0.139 | −0.806 | −94.190 | 1 / 233 |
| 布线后 | +0.009 | 0 | +0.051 | 0 | 0 / 0 |

105,936 条网络全部布通，0 个布线错误。全片使用 76,456 LUT、47,210 FF、56 BRAM 和 4 DSP。
在现有内部约束下通过 100 MHz，建立时间余量仅 9 ps。17 个输入和 42 个输出未设置外部延时。

ChipLab 带延迟 SRAM 仿真通过 19/19，退休 3,567,699 条指令，耗时 2,732,458 个 CPU 周期，总 IPC 为 1.305674。
相对 95.05 MHz 的 `fee913d`，逐项 IPC 比的几何平均为 0.987970×，按布线通过的频率与仿真 IPC 估算，**主频 × IPC 提升 3.94%**。尚未实际上板。

参测 `generated/chiplab-single/CPU.sv` 的 SHA-256 为
`aa980b052a73fb691f860db8769426b4605bba3851d0d7d7545903682bc28f8d`。

### 动态预测与 BTB 索引（D1、D2）

D1 用 BTB 局部计数器作快速方向预测，保留 MiniTAGE 和 RAS。D2 并行计算候选目标的 BTB 索引。
使用 `sbt 'runMain CPUSTC.GenerateChipLabTop single d2'` 生成 D2，改用 `d1` 可生成 D1。
两版均通过 19 项带延迟 SRAM 仿真。100 MHz 布线后，D1 和 D2 的 WNS 分别为 −0.054 ns 和 −0.187 ns，均未收敛。

### 静态预测基线（`07-pack`）

第七版将发射队列的派发选择提前到 Rename，保留 Load 预测唤醒和整数 P0、P1
到 MemIQ 的快速唤醒。105 MHz 布线后全片 WNS −0.048 ns，TNS −0.071 ns，
WHS +0.049 ns。仍有两个 setup 违例端点，均在 MemIQ。尚未上板。

延迟 SRAM 仿真通过 19 项基准，合计 3,567,699 条退休指令、7,489,267 个 CPU
周期，IPC 为 0.476375。15 项定向单测全部通过。

### 既有 DCache 时序实验（`fee913d`）

本实验合并 Store miss，分开控制 refill 期间的请求入口和结果返回通道，并在
MSHR 捕获数据的已有周期提前计算替换行是否需要写回。refill 握手保持原有周期。

#### FPGA 综合与布局布线

器件为 `xc7a200tfbg676-2`，使用 Vivado 2023.2 和原 ChipLab 工程的综合与实现策略，
CPU、SoC、DDR 参考时钟分别约束为 95.05、100、200 MHz。

| 全片时序 | Setup WNS | Setup 违例端点 | Hold WHS | Hold 违例端点 |
| --- | ---: | ---: | ---: | ---: |
| 综合后 | +0.252 ns | 0 | −0.806 ns | 233 |
| 常规布局布线后 | +0.104 ns | 0 | +0.036 ns | 0 |

108,342 条需布线网络全部完成，布线错误为 0。全片占用 76,888 个 LUT、
48,372 个寄存器、57 个 BRAM Tile 和 4 个 DSP。**本实验尚未实际烧录上板，
也没有实板性能数据。** FPGA 结果来自 Vivado 布线后的静态时序分析。

#### ChipLab 仿真性能

Verilator 运行 ChipLab 带延迟的 SRAM 性能仿真。各版本使用相同发布包镜像、
相同 CPU/SoC 仿真时钟和 CR0 测量区间。19 项用例全部通过（本轮跳过
`stringsearch`）。每项的 CPU 周期、SoC 周期和退休指令数均与首次
Cache 组合版相同，IPC 几何平均比为 **1.000000×**。相对首次公开提交
`d34dae6`，IPC 几何平均比为 **1.111428×（提升约 11.14%）**。

在 `fee913d` 上运行 `sbt 'runMain CPUSTC.GenerateChipLabTop single'` 可生成该基线的顶层 RTL。
本节记录的 `fee913d` 参测 `CPU.sv` 的 SHA-256 为
`3854f0dc07e40a2432966a31e7ecb83bd5a9067df71789cbda01c0e523de14de`。
