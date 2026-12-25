# ADAS Multi-Channel DMA Controller

A four-channel SystemVerilog DMA controller moves camera, radar and LiDAR data into memory while a fourth channel copies diagnostic data. Software configures the channels over APB. One AXI4 master schedules the transfers a burst at a time.

In the [sensor fusion simulation](results/logs/dma_sensor_fusion_test_s1.log), **radar finished first after 1,556 clock cycles**. All four channels together transferred 6,400 words. The UVM scoreboard checked the transfer addresses, burst sizes and data.

[Architecture](docs/02_architecture.md) · [Register map](docs/03_register_map.md) · [Regression results](results/regression.md) · [Coverage](results/coverage.md) · [Run the project](#run-the-project)

## How the controller shares memory

![Four DMA channels with stream FIFOs, an APB register interface, a priority arbiter and a shared AXI4 burst engine](docs/block_diagram.svg)

Each [channel](rtl/dma_channel.sv) keeps its own addresses, transfer length, priority and interrupt status. A 32-word [FIFO](rtl/dma_sfifo.sv) buffers each sensor stream. Channels can also read from memory or reload their configuration after each frame in continuous mode.

The [arbiter](rtl/dma_arbiter.sv) compares priorities at each burst boundary. Round-robin scheduling resolves ties. With aging enabled, a channel that repeatedly loses arbitration moves above the static priorities. Simultaneously promoted channels still share the bus.

The [transfer engine](rtl/dma_engine.sv) buffers up to 16 words before writing them to memory. It splits bursts at 4 KiB boundaries. The [top-level module](rtl/dma_top.sv) exposes interrupts for completion, errors and sensor stalls, plus performance counters and a programmable watchdog.

## Four channels under load

All channels started together in the [sensor fusion sequence](tb/uvm/dma_tb_seqs.svh). Higher numbers indicate higher static priority. The aging threshold was 16 lost rounds.

| Channel | Source | Priority | Max beats per burst | Words | Completion cycle |
|---|---|---:|---:|---:|---:|
| CH0 | Camera stream | 1 | 16 | 4,608 | 17,259 |
| CH1 | Radar stream | 3 | 4 | 256 | **1,556** |
| CH2 | LiDAR stream | 2 | 8 | 1,024 | 5,288 |
| CH3 | Diagnostic memory copy | 0 | 16 | 512 | 17,345 |

The engine was busy for 16,833 of 17,399 enabled cycles. This counter includes time spent waiting for handshakes. The completion times describe this workload, with different transfer sizes and arrival patterns for each sensor.

## Verification and synthesis

The [UVM environment](tb/uvm/dma_tb_env.svh) builds a reference model from observed APB writes. The scoreboard checks AXI traffic against that model and the words accepted from each sensor. [Bound assertions](tb/sva/dma_sva.sv) check protocol timing, burst boundaries, arbitration, FIFO limits and interrupt logic.

The following results come from the archived Vivado 2025.2 runs.

| Check | Recorded result |
|---|---|
| [Regression](results/regression.md) | 16/16 passed across 11 directed tests and 5 random seeds, with zero UVM errors or fatals |
| [Functional coverage](results/coverage.md#functional-coverage) | 99.94% across seven covergroups, with one arbitration cross bin uncovered |
| [RTL code coverage](results/coverage.md#rtl-code-coverage) | 100% statement coverage on all five RTL modules and 92.31–100% branch coverage |
| [Artix-7 utilization](synth/utilization_synth.rpt) | 2,023 LUTs, 1,415 flip-flops and 0 block RAM tiles |
| [Timing](synth/timing_synth.rpt) | 100 MHz target with +0.039 ns worst setup slack after out-of-context synthesis |

The synthesis target was the Artix-7 `xc7a100tcsg324-1`. The timing report covers the synthesized design before placement and routing. It omits external input and output delay constraints. The engine supports one outstanding 32-bit INCR burst at a time. Watchdog recovery assumes the memory system will discard an abandoned request.

## Run the project

Use Vivado 2025.2 with XSim, UVM 1.2 and XCRG. The included scripts target Windows. Set `VIVADO_BIN` to your installation’s Vivado bin directory if it differs from [the default](sim/env.bat). Run these commands from the repository root in Command Prompt.

### Single simulation

~~~bat
call sim\build.bat
call sim\run_test.bat dma_sensor_fusion_test 1
~~~

Look for `TEST PASSED: dma_sensor_fusion_test` in the console or open `sim/logs/dma_sensor_fusion_test_s1.log`.

### Full regression

~~~bat
call sim\regress.bat
~~~

The regression rebuilds the simulation and replaces the local run logs and coverage directories. It runs the directed tests and seeds 11–15 of `dma_random_test` with 40 iterations per seed. Use the [test list](docs/04_verification_plan.md) to choose another scenario.

Open the regenerated XCRG dashboards locally at `sim/report/functional/functionalCoverageReport/dashboard.html` and `sim/report/code/codeCoverageReport/dashboard.html`. The [archived results](results/) stay separate from these working directories.

For Git Bash on Windows, check the Vivado path in the [shell scripts](sim/) and run `./sim/regress.sh`.

### FPGA synthesis

From a Vivado command prompt at the repository root, run the following commands. The script regenerates the two reports in [synth/](synth/).

~~~bat
cd synth
vivado -mode batch -source synth.tcl
~~~

## Project guide

- [Requirements](docs/01_problem_and_requirements.md) and [design architecture](docs/02_architecture.md)
- [APB register map and programming example](docs/03_register_map.md)
- [Verification plan and mutation checks](docs/04_verification_plan.md)
- [Complete project walkthrough (.docx)](docs/ADAS_DMA_Complete_Project_Flow.docx)
- [RTL](rtl/) · [Testbench](tb/) · [UVM agents and sequences](tb/uvm/) · [Simulation scripts](sim/)

## Credits

**T S Sai Likhith** maintains this portfolio repository. The related [ADAS DMA project by Shashank Bedre](https://github.com/ShashankBedre18/ADAS-Multi-Channel-DMA-Controller) is the reference for this work. The results above correspond to the version in this repository.
