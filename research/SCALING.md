# Where CPU simulation time and memory go

The same model and controls ran on one Ryzen 9 9900X core with
[MuJoCo dc610028a](https://github.com/google-deepmind/mujoco/commit/dc610028a9355d9f9b178191a6d718ee6375ce65)
and the [combined changes at 519013207](https://github.com/JeelChatrola/mujoco/commit/519013207d76f5f62bcd3328aea12f891e4fb616).
The [raw measurements](scaling.csv) include **all 65 cases**, the fastest and
slowest timed step batches, sizes in bytes, peak RSS in KiB and SHA-256
digests of the compared outputs. The [first experiment](README.md) used an
earlier base revision and eight of the changes.

For the next set of 51 models, see [tendon and actuator scaling](TENDONS.md).

See [wide trees and implicit integration](BRANCHES.md) for the compilation,
validation and derivative results on a further 34 models.

## Complete steps

In each row, one `mj_step` advances the whole scene. The replicas share one
model and one data object. Both builds used the same solver settings, precision,
geometry and sensor outputs. Times are medians in milliseconds.

| Scene | Upstream | Combined | Speedup |
| --- | ---: | ---: | ---: |
| Standard humanoid | 0.01008 | 0.01008 | 1.00× |
| One reference-site arm | 0.00448 | 0.00448 | 1.00× |
| 1,024 reference-site arms | 68.946 | 3.806 | 18.1× |
| 1,024 sliding fingers on a shared base | 2.450 | 0.429 | 5.7× |
| 2,048 adhesion pads, elliptic cone | 19.416 | 1.037 | 18.7× |
| 3,072 adhesion pads, 64 MiB arena | 43.280 | 1.562 | 27.7× |
| 4,096 touch and contact sensor pairs | 42.442 | 2.250 | 18.9× |
| 4,096 separated bodies | 0.550 | 0.548 | 1.00× |
| 4,096 overlapping bounds with incompatible masks | 23.888 | 0.492 | 48.5× |
| Same layer with a collidable floor | 25.750 | 2.012 | 12.8× |
| Four moving probes against a 4,096-body layer | 24.039 | 0.978 | 24.6× |
| Orthographic depth, 64 × 64 spheres | 121.743 | 0.253 | 481.2× |
| Perspective depth, 64 × 64 spheres | 8.248 | 0.321 | 25.7× |
| Perspective depth, 4,096 occluding boxes | 18.185 | 0.441 | 41.2× |
| 1920 × 1080 plane with distance, depth and normals | 50.800 | 39.586 | 1.28× |

The two sphere grids and the boxes use a **127 × 95** moving camera. In the
orthographic grid most pixels can only hit a few objects. Dense overlap,
plugins and less selective scenes can take the fallback path. At 16 separated
bodies, the measured step went from 2.51 to 2.53 µs. Small differences at this
scale are sensitive to clock resolution and system load.

## Slider-crank extension

The [next build](https://github.com/JeelChatrola/mujoco/commit/94cb230a853ab47e9593d4b98fcacbb997805c46)
adds [sparse slider-crank moments](https://github.com/JeelChatrola/mujoco/tree/jeel/slider-crank-moments).
It merges the joint chains affecting each pair of sites and evaluates one column
at a time, retaining common ancestors. The [separate measurements](slider_cranks.csv)
replicate the complete linkage from the bundled slider-crank model. Every copy
includes a forward, backward and out-of-reach actuator.

| Linkages | Upstream step (µs) | Combined step (µs) | Speedup |
| ---: | ---: | ---: | ---: |
| 1 | 1.189 | 1.073 | 1.11× |
| 16 | 13.92 | 9.02 | 1.54× |
| 128 | 274.5 | 69.8 | 3.93× |
| 512 | 4,263 | 277.5 | 15.4× |
| 1,024 | 16,795 | 550.8 | 30.5× |
| 2,048 | 63,823 | 1,119 | 57.1× |
| 4,096 | 281,789 | 2,326 | 121.1× |

At 4,096 linkages, timing just `mj_transmission` after a position update gave
282,238 → 152 µs. Peak scratch was 1,278,000 → 24 bytes. This stage uses a
separate wall-clock measurement, so it can slightly exceed the full-step CPU
time. Both builds use a 1 GiB arena from 2,048 linkages onward to accommodate
the upstream collision stack.

All seven traces matched in each precision. A separate randomized test checked
32,768 configurations per precision, including shared ancestors, free bodies,
welds and zero gear. CTest reported zero failures across 5,101 double-precision
and 5,100 single-precision cases (14 skips in single precision). A separate
AddressSanitizer build passed 1,328 tests.

To reproduce just this table, substitute `94cb230a853ab47e9593d4b98fcacbb997805c46`
for the candidate below and add `--case cranks` to the Python command.

## Allocation and initialization

**8,192 pads, 1 GiB arena.** On an already compiled model, allocating a new
`mjData`, setting controls and completing its first step took **967.86 → 8.02 ms
(120.6×)**. Peak process RSS including XML loading fell from 4,866,000 to
138,000 KiB (rounded). Minor faults during creation fell from 1,186,060 to
221. The underlying data buffer still reserves 510,030,895 bytes. Demand
paging leaves untouched capacity unresident. Explicit resets, data copies,
different allocators and larger live contact sets can commit more pages.

| Operation or allocation | Upstream | Combined |
| --- | ---: | ---: |
| 1,024 arms, reserved moment entries | 28,339,200 | 55,296 |
| 1,024 arms, used moment entries | 20,480 | 20,480 |
| 1,024 arms, data buffer | 333.16 MiB | 9.48 MiB |
| 3,072 pads, 64 MiB arena, data buffer | 657.39 MiB | 38.40 MiB |
| Same pads, reset | 22.83 ms | 0.83 ms |
| Same pads, copy to existing data | 26.93 ms | 1.79 ms |
| 4,096-body layer with probes, collision stack | 67,658,288 B | 400,252 B |
| 12,288 disabled bodies, collision stack | 302,088,249 B | 467,033 B |
| 1920 × 1080 plane, sensor stack | 124,416,120 B | 28,768 B |
| Parse 8,192 XML replicas | 1,776.11 ms | 34.86 ms |

`data_bytes` is `mjData.nbuffer`. The arena has a separate reservation.
`stack_bytes` is the high-water mark for the indicated stage. Peak RSS covers
the benchmark process, including compilation of the XML model and up to three
simultaneous data objects in the reusable-buffer experiment. The startup case
uses one at a time. Standalone creation with immediate destruction can amplify
the benefit of lazy zero pages. Use the combined startup measurement when
estimating time to first simulation output.

## Changes in this round

The branches below live in the fork under `jeel/`. Some changes build on the
others in the same row. The combined measurements include all of them plus
the [eight earlier changes](../PERFORMANCE.md).

| Branches | Work avoided |
| --- | --- |
| [`so3-moment-storage`](https://github.com/JeelChatrola/mujoco/tree/jeel/so3-moment-storage), [`so3-binary-size`](https://github.com/JeelChatrola/mujoco/tree/jeel/so3-binary-size), [`adhesion-capacity`](https://github.com/JeelChatrola/mujoco/tree/jeel/adhesion-capacity) | Bound moment capacity using the relative joint path or the maximum number of incident contacts the arena could hold. Preserve the older dense capacity in compatible binary headers. |
| [`fresh-data`](https://github.com/JeelChatrola/mujoco/tree/jeel/fresh-data) | Start large fresh buffers from zero-filled pages. Keep array alignment at 64 bytes. The raw `d->buffer` pointer can now have ordinary `calloc` alignment. Custom allocators, Windows, MemorySanitizer and plugin initialization retain the explicit path. |
| [`cpu-contacts`](https://github.com/JeelChatrola/mujoco/tree/jeel/cpu-contacts), [`contact-sensors`](https://github.com/JeelChatrola/mujoco/tree/jeel/contact-sensors) | Share ordered incident-contact lists and accumulate only the touched actuator columns. |
| [`sap-collision-masks`](https://github.com/JeelChatrola/mujoco/tree/jeel/sap-collision-masks), [`broadphase-storage`](https://github.com/JeelChatrola/mujoco/tree/jeel/broadphase-storage), [`sparse-sweep`](https://github.com/JeelChatrola/mujoco/tree/jeel/sparse-sweep) | Recognize incompatible layers, scan a small compatible set directly and size scratch by actual overlaps. The general sweep remains available. |
| [`body-dof-sparsity`](https://github.com/JeelChatrola/mujoco/tree/jeel/body-dof-sparsity), [`replicate-trees`](https://github.com/JeelChatrola/mujoco/tree/jeel/replicate-trees) | Construct sorted body rows in order and defer repeated global list rebuilds when copying independent XML trees. |
| [`camera-raster`](https://github.com/JeelChatrola/mujoco/tree/jeel/camera-raster), [`rangefinder-batches`](https://github.com/JeelChatrola/mujoco/tree/jeel/rangefinder-batches), [`prepared-rays`](https://github.com/JeelChatrola/mujoco/tree/jeel/prepared-rays), [`ray-occlusion`](https://github.com/JeelChatrola/mujoco/tree/jeel/ray-occlusion) | Limit pixel candidates with projected bounds, reuse ray preparation, bound scratch and cull boxes behind a fully covering face. |

## Validation and method

The harness compares bytes **before accepting** each row. The 62 simulated
cases covered 1,228 steps per precision, including warmups. It checks
integration state, sensor values, contact IDs, distances, positions and frames,
actuator outputs, active entries and indices of the moment matrix, constraint
forces and implicit factors where applicable. The three parsing cases compare
serialized models. Both single- and double-precision comparisons passed.
The CSV records double-precision timings. The sampled traces cover the first
5 to 36 steps of a case and do not establish equality for arbitrary models
or long trajectories.

CTest reported zero failures across 5,100 double-precision and 5,099
single-precision cases, including 14 skips in single precision. Disabled
tests are excluded. A separate Clang 18
AddressSanitizer run covered 1,327 tests in 14 relevant executables. Additional
differential checks covered 8,192 occlusion scenes of 257 rays each, 1,500
collision configurations, and cross-loading compact and legacy actuator
models. These additional stress checks are separate from the 65-row matrix.

The Linux x86-64 Release builds used GCC 15.3, link-time optimization, AVX and
disabled floating-point contraction. CPU affinity was set to logical core 4.
`rollout.cc` restores the warmed integration state before each of nine batches
and measures process CPU time. `data_bench.cc` uses a monotonic wall clock and
nine samples, or five for XML parsing and make/delete pairs. Startup adds the
creation and first-step times per trial before taking the median. A median of
sums can differ from the sum of the reported medians.

## Reproduce on Linux

Run from this checkout with Bash, Python 3.11 or newer, a C++17 compiler,
CMake and Ninja. The largest baseline cases use several GiB of RAM and
temporary disk space. Pick a logical core available on the machine.

```bash
set -euo pipefail
tmp=$(mktemp -d)
build_mujoco() {
  local name=$1 commit=$2
  mkdir -p "$tmp/$name-src"
  git archive "$commit" | tar -x -C "$tmp/$name-src"
  cmake -S "$tmp/$name-src" -B "$tmp/$name" -G Ninja \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_LIBDIR=lib \
    -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DMUJOCO_BUILD_TESTS=OFF \
    -DMUJOCO_BUILD_EXAMPLES=OFF -DMUJOCO_BUILD_SIMULATE=OFF
  cmake --build "$tmp/$name" --target mujoco --parallel 8
}
build_mujoco base dc610028a9355d9f9b178191a6d718ee6375ce65
build_mujoco candidate 519013207d76f5f62bcd3328aea12f891e4fb616
python3 research/measure_scaling.py "$tmp/base/lib" "$tmp/candidate/lib" \
  --cpu 4 > "$tmp/scaling.csv"
```

The original 65 cases exclude the slider-crank extension.
Use `--case both --size 4096` to isolate one scene or `--check-only` to skip
timing. For single precision, rebuild both libraries with
`-DCMAKE_C_FLAGS=-DmjUSESINGLE -DCMAKE_CXX_FLAGS=-DmjUSESINGLE` and pass
`--single` to the Python driver. The [scene generators](measure_scaling.py),
[step driver](rollout.cc) and [allocation driver](data_bench.cc) define the
exact workloads.
