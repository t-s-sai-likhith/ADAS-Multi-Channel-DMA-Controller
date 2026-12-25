# Coverage results

Vivado XCRG 2025.2 reported **99.94% merged functional coverage** for the [16 simulation runs](regression.md). The tables below reproduce the relevant scores from the archived groups and modules reports.

## Functional coverage

| Covergroup | Score |
|---|---:|
| cg_cfg | 100% |
| cg_axi | 100% |
| cg_arb | 99.5798% |
| cg_irq | 100% |
| cg_err | 100% |
| cg_sensor | 100% |
| cg_apb | 100% |

The arbitration cross covering winner priority, highest competing priority and aging status hit 33 of 34 bins. The missing case is a priority-3 winner promoted by aging with no other requester. See the [coverage model](../tb/uvm/dma_tb_env.svh).

## RTL code coverage

| Module | Instances | Statement | Branch | Condition | Toggle |
|---|---:|---:|---:|---:|---:|
| [dma_top](../rtl/dma_top.sv) | 1 | 100% | 97.2973% | 75% | 64.47% |
| [dma_channel](../rtl/dma_channel.sv) | 4 | 100% | 100% | 97.2222% | 54.32% |
| [dma_sfifo](../rtl/dma_sfifo.sv) | 4 | 100% | 100% | 100% | 99.51% |
| [dma_arbiter](../rtl/dma_arbiter.sv) | 1 | 100% | 92.3077% | 94.4444% | 100% |
| [dma_engine](../rtl/dma_engine.sv) | 1 | 100% | 100% | 98% | 88.81% |

The module table covers the five synthesizable RTL modules. The full XCRG summary, which also counts the testbench, interfaces, assertions and packages, reports 97.9712% statement coverage and 59.0323% branch coverage. The testbench uses covergroups for functional coverage. XSim 2025.2 ignores the source’s concurrent assertion cover directives in this flow.

Run the [regression](../README.md#run-the-project) to generate the interactive XCRG dashboards locally.
