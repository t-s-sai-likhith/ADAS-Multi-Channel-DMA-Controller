# UVM regression results

The archived XSim 2025.2 regression ran 11 directed tests and five seeds of the constrained-random test. Each random run used 40 iterations. Click a test to inspect its log excerpt.

| Test | Seed | Scoreboard checks | Read bursts | Write bursts | Write beats | Errors | Fatals | Result |
|---|---:|---:|---:|---:|---:|---:|---:|---|
| [dma_abort_test](logs/dma_abort_test_s1.log) | 1 | 164 | 9 | 9 | 144 | 0 | 0 | PASS |
| [dma_backpressure_test](logs/dma_backpressure_test_s1.log) | 1 | 2,686 | 0 | 96 | 1,536 | 0 | 0 | PASS |
| [dma_burst_sweep_test](logs/dma_burst_sweep_test_s1.log) | 1 | 2,946 | 463 | 463 | 1,972 | 0 | 0 | PASS |
| [dma_cfg_err_test](logs/dma_cfg_err_test_s1.log) | 1 | 316 | 17 | 17 | 272 | 0 | 0 | PASS |
| [dma_continuous_test](logs/dma_continuous_test_s1.log) | 1 | 697 | 35 | 81 | 576 | 0 | 0 | PASS |
| [dma_error_test](logs/dma_error_test_s1.log) | 1 | 504 | 34 | 30 | 416 | 0 | 0 | PASS |
| [dma_priority_test](logs/dma_priority_test_s1.log) | 1 | 2,748 | 152 | 152 | 2,432 | 0 | 0 | PASS |
| [dma_regs_test](logs/dma_regs_test_s1.log) | 1 | 3 | 0 | 0 | 0 | 0 | 0 | PASS |
| [dma_sensor_fusion_test](logs/dma_sensor_fusion_test_s1.log) | 1 | 6,948 | 32 | 512 | 6,400 | 0 | 0 | PASS |
| [dma_smoke_test](logs/dma_smoke_test_s1.log) | 1 | 110 | 4 | 8 | 96 | 0 | 0 | PASS |
| [dma_timeout_test](logs/dma_timeout_test_s1.log) | 1 | 152 | 8 | 8 | 128 | 0 | 0 | PASS |
| [dma_random_test](logs/dma_random_test_s11.log) | 11 | 27,436 | 1,205 | 3,389 | 15,806 | 0 | 0 | PASS |
| [dma_random_test](logs/dma_random_test_s12.log) | 12 | 28,006 | 1,390 | 3,430 | 17,107 | 0 | 0 | PASS |
| [dma_random_test](logs/dma_random_test_s13.log) | 13 | 29,771 | 1,284 | 3,663 | 17,802 | 0 | 0 | PASS |
| [dma_random_test](logs/dma_random_test_s14.log) | 14 | 31,001 | 1,671 | 4,302 | 18,160 | 0 | 0 | PASS |
| [dma_random_test](logs/dma_random_test_s15.log) | 15 | 26,604 | 1,659 | 3,388 | 15,737 | 0 | 0 | PASS |

**16 of 16 runs passed.** The scoreboards recorded 160,092 checks across these runs. All UVM warning, error and fatal counts were zero.

The excerpts retain the test configuration, result, selected UVM messages and severity counts. Local paths, host details and simulator boilerplate are omitted. [Coverage results](coverage.md) use the merged report for the full regression.
