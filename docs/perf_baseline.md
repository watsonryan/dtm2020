# Performance measurements

## Reproduce a vertical sweep

```sh
cmake -S . -B build/bench -G Ninja -DCMAKE_BUILD_TYPE=Release -DDTM2020_BUILD_BENCHMARKS=ON
cmake --build build/bench --target dtm2020_workloads --parallel
build/bench/dtm2020_workloads operational /path/to/DTM_2020_F107_Kp.dat
build/bench/dtm2020_workloads research /path/to/DTM_2020_F30_ap60.dat
```

The [benchmark](../benchmarks/workloads.cpp) uses the [reference tables](../validation/reference.json). It samples 256 heights from 121 through 886 km at 3 km intervals. Each timed block performs 120 sweeps. Every mode has one warm-up sweep and 11 timed blocks. The profile cost includes one preparation per sweep. File I/O, model loading and vector allocation are outside the timed loops. The executable fails on an evaluation error, inconsistent repeats or different sums of SI density across modes.

## Historical single-precision measurements

Apple M4, macOS arm64, AppleClang 17, CMake Release, strict floating point, single-threaded, 2026-12-25. Values are median nanoseconds per evaluated height across three runs. Each run reports the median of its 11 blocks. Parentheses show the range of those three medians.

| Model | Scalar | Batch | Prepared profile |
|---|---:|---:|---:|
| Operational | 1,059 (926–1,085) | 947 (875–1,169) | 113 (93–196) |
| Research | 1,288 (1,126–1,458) | 1,243 (1,222–1,483) | 146 (86–208) |

A profile reused the calculations common to all heights. The median cost per height was about 9 times lower in this workload. The batch and scalar measurements overlap. Benchmark on your target host with representative inputs before choosing an interface. A trajectory that changes time or position needs fresh calculations.

## Independent synthetic queries

`tools/profile_operational.sh` and `tools/profile_research.sh` build a host profile preset and exercise the original scalar API on 4,096 changing inputs. Override the defaults of 15 samples and 80 iterations with `DTM2020_PERF_SAMPLES` and `DTM2020_PERF_ITERATIONS`. The programs report average, median, p95 and a checksum. Their synthetic tables serve only as repeatable software inputs.

The earlier 2026-02-18 profile runs recorded operational medians of 542.70 and 446.99 ns, and research medians of 635.69 and 607.79 ns, before and after that optimization. The fixtures and workload have since changed. Use the same revision, host and input corpus for comparative runs.
