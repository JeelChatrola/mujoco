# CPU compilation and implicit steps on wide models

With 32,768 sliding children under a common sliding joint, the median complete
`mj_step` fell from **611.99 ms to 7.56 ms** on one CPU core. The derivative
stage used **22.75 MiB → 10.50 MiB** of engine stack. At 16 children the same
step took 3.99 → 3.86 µs. The advantage comes from the width of the tree.

These tests compare [upstream dc610028a](https://github.com/google-deepmind/mujoco/commit/dc610028a9355d9f9b178191a6d718ee6375ce65)
and [the combined fork at 84b94ac0f](https://github.com/JeelChatrola/mujoco/commit/84b94ac0fc4394fb9028c03b040fa5f0c1e36604).
The [raw file](branches.csv) records all 34 models, compiler timings,
minimum and maximum step samples, peak process RSS, engine stack bytes and
SHA-256 digests. Stage ratios overlap with the complete step and with earlier
[CPU work](SCALING.md).

## Whole steps

Each case is one model. All use the implicit integrator, sparse matrices, CG,
zero gravity, nonzero starting velocities and disabled contact. The sizes
count branches or, for `paired`, independent slides. These stress tests isolate
work that grows with ancestry and sparsity. They do not predict contact-heavy
robot performance.

| Model | Size | Upstream ms | Fork ms | Speedup | Derivative scratch MiB, upstream → fork |
| --- | ---: | ---: | ---: | ---: | ---: |
| `symmetric` | 16 | 0.00399 | 0.00386 | 1.03× | 0.011 → 0.005 |
| `symmetric` | 1,024 | 0.835 | 0.201 | 4.16× | 0.711 → 0.328 |
| `symmetric` | 4,096 | 10.583 | 0.795 | 13.31× | 2.844 → 1.313 |
| `symmetric` | 32,768 | 611.990 | 7.560 | 80.95× | 22.750 → 10.500 |
| `spokes` | 16,384 | 333.966 | 5.918 | 56.43× | 30.128 → 12.752 |
| `multi` | 4,096 | 21.942 | 1.377 | 15.93× | 7.538 → 3.191 |
| `weld` | 4,096 | 22.979 | 2.260 | 10.17× | 11.472 → 4.502 |
| `bones` | 4,096 | 293.211 | 4.858 | 60.36× | 27.878 → 12.377 |
| `paired` | 32,768 | 211.089 | 6.115 | 34.52× | 10.750 → 6.000 |

The `symmetric` model has one sliding parent. The `spokes` model has a free
root and hinge children. The `multi` variant adds two unrelated trees so that
the parent row covers only part of the model. The `weld` variant adds a fixed
body to each hinge. The `bones` variant adds a child with a ball joint. In
`paired`, each fixed tendon and its motor couple two slides from opposite ends
of the index range.

Across the 8 smallest controls (4 or 16 branches), step ratios ranged from 1.03× to 1.37×.

## How the changes reduce work

- The [reference inertia solve](https://github.com/JeelChatrola/mujoco/tree/jeel/inertia-chains)
  follows the ancestors touched by a row. [Cross-tree solves](https://github.com/JeelChatrola/mujoco/tree/jeel/spanning-inertia)
  skip the independent trees between two active branches.
- [Reference validation](https://github.com/JeelChatrola/mujoco/tree/jeel/body-row-validation)
  still checks bounds and strict column order. Every column belongs to a
  validated full parent row. For smaller parents, contiguous matches and
  binary search avoid scanning the same sibling branches for each child.
- The [backward derivative pass](https://github.com/JeelChatrola/mujoco/tree/jeel/implicit-branch-rows)
  accumulates matching ranges in the original body order. The
  [forward pass](https://github.com/JeelChatrola/mujoco/tree/jeel/stream-bias-derivatives)
  computes one velocity derivative row at a time, stores acceleration
  derivatives by the last degree of freedom and shares them with welded
  children. It skips the world and motion-capture roots with no generalized
  velocities. The combined fork also includes the earlier
  [sparse LU change](https://github.com/JeelChatrola/mujoco/tree/jeel/implicit-sparse-lu).

For the 32,768-child sliding model the stage timings were as follows.

| Operation | Upstream ms | Fork ms | Speedup |
| --- | ---: | ---: | ---: |
| Compile | 20,334.648 | 129.970 | 156.46× |
| Recompute constants | 16,247.727 | 11.630 | 1,397.03× |
| Validate references | 259.810 | 0.996 | 260.81× |
| Smooth force derivative | 247.561 | 3.535 | 70.03× |
| Complete step | 611.990 | 7.560 | 80.95× |

Compilation includes validation and constant setup. Those operations are
also timed separately on a compiled model. XML parsing is outside `mj_compile`.
Process peak RSS through compilation changed from 366.19 to 342.78 MiB.
The peak engine stack for a separate `mj_setConst` changed from 3,408,000 to
524,328 bytes. The derivative stack measures `mjd_smooth_vel` with bias enabled.
It excludes persistent model and data allocations.

## Checks and reproduction

Use the [Linux build function](SCALING.md#reproduce-on-linux) and the driver
in this checkout. The measured builds used GCC 15.3, Release, double precision,
AVX, link-time optimization and disabled floating-point contraction. The driver
pins itself to logical core 4 of a Ryzen 9 9900X. Other test processes shared
the machine, so small timing differences are sensitive to scheduling and
clock speed.

```bash
build_mujoco base dc610028a9355d9f9b178191a6d718ee6375ce65
build_mujoco candidate 84b94ac0fc4394fb9028c03b040fa5f0c1e36604
python3 research/measure_tendons.py "$tmp/base/lib" "$tmp/candidate/lib" \
  --inertia --trials 3 --cpu 4 > "$tmp/branches.csv"
```

Use `--case spokes --size 4096` to run one model. For single precision, build
both libraries with `mjUSESINGLE` and pass `--single` to the driver.

The [driver](measure_tendons.py) alternates the order of three fresh compiler
processes per build. It checks each pair of serialized models byte for byte.
The [stage driver](tendon_bench.cc) saves the full velocity derivative
matrix after forward dynamics for comparison. The [step driver](rollout.cc) restores the
post-warmup integration state before each of nine timed batches. It reports
process CPU time per step. A separate run compares integration state, sensors,
actuator outputs, mass and factor data, accelerations, forces, derivatives and
LU factors after every step including warmup. All 846 checked steps matched.
The CSV stores one digest for each matching pair of compiled models,
derivative arrays and trajectories.

The final derivative change was also checked against the previous fork build
on 264 inputs in each precision, including 200 generated trees with mixtures
of slides, hinges, ball joints, free roots and fixed bodies. A regression test
compares the sparse result with dense recursive Newton–Euler derivatives on a
branching tree with a motion-capture root. Both full CPU test suites passed
(5,111 double and 5,110 single tests). AddressSanitizer with leak detection
passed 1,684 tests in 18 suites.
