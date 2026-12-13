<div align="center">

# CPUSTCore

**A 32-bit out-of-order LoongArch core designed for FPGA implementation**

[![Test](https://github.com/CPUSTCPU/CPUSTCore/actions/workflows/test.yml/badge.svg)](https://github.com/CPUSTCPU/CPUSTCore/actions/workflows/test.yml)
[![Chisel](https://img.shields.io/badge/Chisel-6.7.0-DC322F)](https://www.chisel-lang.org/)
[![Scala](https://img.shields.io/badge/Scala-2.13.16-CB0000)](https://www.scala-lang.org/)

[Chinese](README.md)

</div>

CPUSTCore is a synthesizable 32-bit out-of-order LoongArch processor written
in Chisel. The repository contains the processor source, ChipLab integration
and simulation tops, and focused Chisel tests.

Design resources: [design report](docs/design.pdf) · [editable architecture diagram](docs/drawio/CPUSTCore.drawio)

## Highlights

| | |
| --- | --- |
| **Wide out-of-order backend** | Three integer and two memory issue ports, a 33-entry ROB, branch recovery, and precise exceptions. |
| **Static branch prediction by default** | Conditional branches use backward-taken, forward-not-taken prediction. Predecode handles B and BL, and the backend resolves JIRL. |
| **Non-blocking memory system** | Load replay, store forwarding, four MSHRs, two writeback buffers, and an optional unified L2 decouple misses from the pipeline. |
| **FPGA-oriented storage** | An LVT physical register file, banked queues, and Xilinx RAM wrappers reduce the cost of multi-port storage and high-fanout paths. |

## Default Configuration

| Item | Configuration |
| --- | --- |
| ISA / datapath | 32-bit LoongArch / 32-bit integer datapath |
| Fetch / decode / commit | 4 / 3 / 3 instructions per cycle |
| Issue | 3 integer + 2 memory ports |
| ROB / physical registers | 33 / 64 entries |
| IntIQ / MemIQ | 9 / 6 entries |
| Load Queue / Store Queue | 10 / 8 entries |
| Branch prediction | Static by default, with selectable dynamic predictors |
| L1 instruction cache | 16 KiB, 4-way, 64-byte lines |
| L1 data cache | 8 KiB, 2-way, two request ports, 64-byte lines |
| L2 cache | 64 KiB, 4-way by default; optional at elaboration time |

The authoritative definitions are in
[`Parameters.scala`](src/main/scala/Config/Parameters.scala) and
[`MemoryConfig.scala`](src/main/scala/MemorySystem/MemoryConfig.scala).

## Architecture

![CPUSTCore microarchitecture overview](docs/architecture.svg)

Archify source: [architecture.json](docs/architecture.json). Detailed diagram: [CPUSTCore.drawio](docs/drawio/CPUSTCore.drawio).

## Quick Start

### Requirements

- JDK 17 or newer
- sbt 1.12.9, pinned by [`project/build.properties`](project/build.properties)
- Access to Maven repositories for the first build
- Vivado 2023.2 for FPGA synthesis, implementation, and ChipLab integration

The project uses Chisel 6.7.0 and Scala 2.13.16. See [`build.sbt`](build.sbt)
for the complete dependency list.

### Clone and Test

```bash
git clone --branch experiment/dcache https://github.com/CPUSTCPU/CPUSTCore.git
cd CPUSTCore
sbt --no-colors test
```

The focused tests cover branch prediction, memory replay and flush behavior,
MSHR merging, ICache/TLB response pairing, and load recovery.

## Repository Layout

```text
.
|-- src/main/scala/
|   |-- Backend/              # Rename, issue, execute, ROB, and writeback
|   |-- Frontend/             # IFU, FTQ, instruction buffer, and predictors
|   |-- MemorySystem/         # Caches, LSQ, TLB, MSHRs, and bus interfaces
|   |-- Decode/               # Predecode, main decode, and FU decode
|   |-- Config/               # Core parameters and shared hardware helpers
|   `-- Utils/                # Queues, RAMs, and FPGA wrappers
|-- src/test/scala/           # Focused Chisel tests
|-- docs/
|   |-- architecture.svg       # Architecture overview for GitHub
|   |-- architecture.json      # Archify diagram source
|   |-- drawio/               # Editable architecture diagrams
|   |   `-- CPUSTCore.drawio
|   `-- design.pdf            # Design report
```

Physical directories follow the microarchitecture. Scala sources use the
common `CPUSTC.*` top-level package.

## FPGA and ChipLab Scope

The complete ChipLab functional, performance, implementation, and bitstream
flow depends on an external ChipLab project and is not included here.

### D3 dynamic prediction at 100 MHz

D3 keeps the D2 predictor and simplifies the write enable for the deferred wakeup destination in the integer issue queue.
Select `d3` explicitly to generate the tested design. Omitting the mode selects static prediction.

```bash
sbt 'runMain CPUSTC.GenerateChipLabTop single d3'
```

Vivado 2023.2 targeted `xc7a200tfbg676-2` with the original ChipLab strategies. All slacks are in ns.

| Stage | WNS | TNS | WHS | THS | Failing setup / hold endpoints |
| --- | ---: | ---: | ---: | ---: | ---: |
| Synthesis | −0.139 | −0.139 | −0.806 | −94.190 | 1 / 233 |
| Routing | +0.009 | 0 | +0.051 | 0 | 0 / 0 |

All 105,936 nets routed without errors. Internal timing passed with 9 ps of setup margin.
External delays remain unspecified for 17 inputs and 42 outputs.
The delayed SRAM simulation passed all 19 benchmarks with 3,567,699 retired instructions in
2,732,458 CPU cycles (aggregate IPC 1.305674). Relative to `fee913d` at 95.05 MHz, the geometric
mean IPC ratio was 0.987970×. Combining simulated IPC with the timing-qualified clock gives an
estimated **3.94% throughput gain**. No hardware tests were run.

### Dynamic prediction and BTB indexing (D1 and D2)

D1 uses local BTB counters for fast direction prediction and retains MiniTAGE and the RAS.
D2 computes BTB indices for candidate targets in parallel. Pass `d1` or `d2` as in
`sbt 'runMain CPUSTC.GenerateChipLabTop single d2'`. Both passed 19 delayed SRAM tests.
Routed WNS at 100 MHz was −0.054 ns for D1 and −0.187 ns for D2. Both missed timing.

### Static baseline (`07-pack`)

The `07-pack` development baseline moves dispatch selection into Rename and
keeps both predictive load wakeup and fast wakeup from P0 and P1 to MemIQ.
At 105 MHz, routed WNS was −0.048 ns, TNS was −0.071 ns, and WHS was +0.049 ns.
Two setup violations remain in MemIQ. All 19 delayed SRAM benchmarks and 15
focused tests passed. Aggregate IPC was 0.476375. No board tests were run.
