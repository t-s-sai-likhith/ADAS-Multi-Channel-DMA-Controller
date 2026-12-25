# 1. Problem statement and requirements

## 1.1 The real-world problem

A modern ADAS (Advanced Driver Assistance System) computer ingests data from several sensors at the same time:

| Sensor | Behaviour | What matters |
|---|---|---|
| Front camera | very high bandwidth, continuous frames | throughput, never lose pixels |
| Radar | small bursty packets | **latency** - it feeds emergency braking |
| LiDAR | medium bandwidth point-cloud packets | throughput + bounded latency |
| Diagnostics / logging | bulk memory-to-memory copies | must not disturb the sensors, but must not starve forever |

If the CPU copies this data (processor-centric movement) it burns cycles, adds jitter and, under
load, causes exactly the bottleneck that makes a perception pipeline miss its deadline.

**Solution:** a configurable multi-channel DMA subsystem that moves sensor data straight into
memory, arbitrates between the streams by criticality, and reports status/errors by interrupt, so the
CPU only programs descriptors and handles completions.

## 1.2 Brief from the course (and where each item is delivered)

| Item in the brief | Delivered in |
|---|---|
| Multiple concurrent data streams | 4 channels, shared burst engine (`rtl/dma_channel.sv`, `dma_engine.sv`) |
| Prioritise critical sensor transfers | 2-bit priority per channel + `dma_arbiter.sv` |
| Burst transactions | AXI4 INCR bursts of 1-16 beats |
| Status interrupts | per-channel `DONE / ERR / SENSOR_STALL` + global irq |
| Reliable error handling | AXI SLVERR/DECERR capture, illegal-config check, bus watchdog, abort, recovery |
| M1: channel configuration registers, arbitration, datapath/controller architecture, block diagram | `docs/02_architecture.md`, `docs/03_register_map.md`, `docs/block_diagram.svg` |
| M2: channel controller, arbitration, transfer FSM, interrupt/status registers, RTL simulation | `rtl/` + `sim/` |
| M3: SV testbench, UVM agents + sequences, scoreboard, assertions, functional + code coverage | `tb/`, [archived coverage](../results/coverage.md), regenerated `sim/report/` |

## 1.3 Extra features added on top of the brief

1. **Sensor-stream source** (valid/ready port + 32-word FIFO per channel) in addition to memory-to-memory.
2. **Anti-starvation aging** in the arbiter - a low-priority job that keeps losing is promoted above all static priorities.
3. **4 KB boundary splitting** - bursts never cross a 4 KB page (AXI rule), done automatically.
4. **Continuous (ring) mode** for back-to-back camera frames with a frame-done interrupt each frame.
5. **Bus watchdog** that turns a hung memory into a clean `ERR_TIMEOUT` instead of a frozen SoC.
6. **Abort** and **restart/recovery** after any error.
7. **Sensor back-pressure visibility**: `SENSOR_STALL` interrupt + per-channel stall counters (tells software the memory system is too slow).
8. **Performance counters** (bus-busy cycles, beats, enabled cycles) for bandwidth/utilisation measurements.
9. **Illegal configuration detection** (zero length, unaligned address, start without enable).
10. **Self-checking UVM environment with independent reference model**, assertions bound to the RTL, merged coverage regression and an FPGA synthesis flow.

## 1.4 Functional requirements

| ID | Requirement |
|---|---|
| R1 | The subsystem shall provide 4 independent channels, each configurable for memory-to-memory or sensor-stream-to-memory transfers. |
| R2 | The memory interface shall be AXI4 (32-bit data/address, INCR bursts up to 16 beats). No burst may cross a 4 KB boundary. |
| R3 | Channels shall be configured through an APB register interface. |
| R4 | At each burst boundary the arbiter shall select a requesting channel with the highest effective priority. |
| R5 | With aging enabled, a channel that loses `N` consecutive arbitration rounds shall be promoted above all static priorities. Promoted requests share the same effective priority. |
| R6 | Equal-priority channels shall share the bus fairly (round-robin). |
| R7 | The subsystem shall raise a per-channel interrupt on completion, on error, and when a sensor had to be stalled. Interrupts are write-1-to-clear. |
| R8 | AXI SLVERR/DECERR on any beat shall stop only the affected channel, record the cause and raise `ERR`; other channels shall continue. |
| R9 | An unresponsive memory shall be detected by a programmable watchdog (`ERR_TIMEOUT`). |
| R10 | Illegal configurations shall be rejected at START with `ERR_CFG` and shall generate no bus traffic. |
| R11 | Continuous mode shall reload the descriptor after each frame without software intervention. |
| R12 | Software shall be able to abort a running channel and restart it afterwards. |
| R13 | Data shall never be lost or reordered: a sensor that cannot be accepted is back-pressured. |

## 1.5 Non-functional goals

* Synthesizable, single clock, asynchronous active-low reset.
* Meets 100 MHz on a 7-series FPGA at synthesis level (results in `README.md`).
* All parameters (channels, FIFO depth, burst size) are constants in `rtl/dma_pkg.sv`.
