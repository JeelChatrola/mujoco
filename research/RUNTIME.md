# Where a 10× CPU speedup appears

The fork already had a **13.71×** improvement on the unchanged
[body-distance fixture](../test/engine/testdata/sensor/fromto_body_body.xml).
The new changes give **13.99×** over the starting fork on a humanoid with a
360-beam lidar. The unmodified humanoid stays near 1× in both comparisons.
These are complete `mj_step` measurements on one CPU core.

## What the fork already did

The [upstream comparison](runtime-upstream.csv) uses the common ancestor
`dc610028a` and the starting fork `992cee90c`. The distance sensor looks
for the closest points between two bodies with 50 capsules each. The fork can
exclude distant pairs before the exact tests. In double precision the step
took 71.01 µs upstream and 5.18 µs on the starting fork.
The [earlier measurements](README.md#controls-and-additional-benchmarks)
used an older upstream baseline and recorded 13.65× on this fixture.
As a cross-check, the repository's [BM_StepBodyDistance](../test/benchmark/step_benchmark_test.cc)
measured 71.18 µs upstream and 5.17 µs on the starting fork, using five
repetitions on CPU 4. `BM_StepHumanoid` took 10.42 and 10.34 µs respectively.

On the generated 360-beam scanner, the starting fork was slower than
upstream (1.270 vs 1.058 ms). The new grouping brings that same scene to
58.17 µs. The table below uses a separate measurement of the starting fork
paired with the revised engine.

## Whole-step timings

[All 41 double-precision cases](runtime-double.csv) and
[the same cases in single precision](runtime-single.csv) compare
`992cee90c` with engine revision `4a8f359de`. The times below are
microseconds per complete step in double precision. Each speedup compares
builds at the same precision. Values close to 1× are sensitive to timing noise.

| Scene | Starting fork (µs) | Revised (µs) | Double | Single |
| --- | ---: | ---: | ---: | ---: |
| Stock humanoid | 9.95 | 10.02 | 0.99× | 0.99× |
| Stock 100 humanoids | 1,052.43 | 1,055.02 | 1.00× | 1.00× |
| Stock 300 leaves | 585.70 | 458.80 | 1.28× | 1.34× |
| Stock body-distance fixture | 5.21 | 5.25 | 0.99× | 1.01× |
| Humanoid with 16 beams | 71.37 | 70.83 | 1.01× | 1.00× |
| Humanoid with 360 beams | 1,251.12 | 89.43 | 13.99× | 14.68× |
| Humanoid with 1,080 beams | 3,658.32 | 187.92 | 19.47× | 20.95× |
| Rotating scanner with 64 beams | 238.66 | 21.02 | 11.35× | 12.00× |
| Rotating scanner with 360 beams | 1,280.47 | 58.17 | 22.01× | 23.17× |
| Rotating scanner with 1,080 beams | 3,785.13 | 122.02 | 31.02× | 33.19× |
| 16 hinges with ellipsoid drag | 29.63 | 17.07 | 1.74× | 1.99× |
| 128 hinges with ellipsoid drag | 708.42 | 122.98 | 5.76× | 6.32× |
| 1,024 hinges with ellipsoid drag | 29,307.50 | 977.69 | 29.98× | 31.80× |
| 1,024 hinges on a nested hub | 32,401.94 | 1,071.25 | 30.25× | 31.89× |
| 1,024 hinges with inertia-box drag | 11,860.88 | 751.88 | 15.78× | 15.70× |
| 4,096 site velocity servos | 20,997.50 | 1,624.50 | 12.93× | 14.12× |
| 8,192 tendon force sensors | 30,426.50 | 1,663.25 | 18.29× | 19.32× |
| 16,384 active joint limits | 93,572.75 | 6,499.00 | 14.40× | 12.44× |
| 16,384 active tendon limits | 93,248.25 | 6,741.75 | 13.83× | 12.17× |

Fifteen of 41 cases exceeded 10× in double precision and 16 in single
precision. The first four rows use unchanged repository XML. The generated
cases deliberately put much of the step time into repeated work. These
results cover CPU simulation only. End-to-end training also depends on the
controller, environment code and hardware.

- The lidar scenes have 1,024 static boxes and report distance, point and
  normal. The standalone scanner rotates on a motorized hinge. The
  [humanoid](../model/humanoid/humanoid.xml) carries the sites on its head and
  retains the floor, joint limits and contacts. All three head-mounted scans
  use the same 256-step batch.
- The implicit tests use sparse Jacobians and disable contact. The hinges
  share a free base, or in the nested case a hub below a slide with an earlier
  sibling. The fluid cases use wind, viscosity and density. The site servos
  use velocity feedback.
- The force case uses two motors on each spatial tendon. The limit cases
  measure position, velocity and force on independent sliding joints or their
  fixed tendons.

## Engine changes

- **Site rangefinders** share visibility checks and bounding cones for at least
  64 consecutive beams with the same origin and excluded body in a scene with
  at least 32 geoms. Each beam keeps its own direction, output fields and cutoff.
  The scalar sphere test still decides grazing hits. History, sleep filtering,
  plugins, active mesh BVH visualization, shared stacks and tight arenas use
  the original path.
- **Implicit integration** uses the body's existing ancestor columns for all
  six fluid Jacobian rows. The engine updates matching columns together and
  indexes a contiguous remainder directly. The general merge skips long gaps
  in sorted rows. The addition order for each output entry stays the same.
- **Joint and tendon limit sensors** search the ordered active limits by type
  and ID. The sensor still reads the first row when both sides are active.
  Visualization still uses the last one.
- **Tendon force sensors** sum the contributing motors once in actuator order,
  including motors with no damping or armature. Sampled or delayed sensors use
  the existing history logic.
- **IPC contact solving** reserves temporary Jacobian storage just for the rows
  admitted to the current solve. A subsequent solve can admit more rows.
  This leaves the contact set and solver settings intact.

On the [USB-C insertion example](../model/flex/usbc.xml), the first step
with the insert keyframe previously exceeded the 64 MiB arena in double
precision. The original build peaked at 96.75 MiB with a larger arena.
The revised solve used 57.49 MiB and completed with the original XML.

## Validation

The [runner](measure_runtime.py) compiles [one driver](rollout.cc) for both
libraries of a given precision. Each process loads the same XML, uses the same
fixed controls and takes four warmup steps. A separate run compares binary
traces before accepting any timing. The trace includes warmup and at least one
full timed batch, with a minimum of eight additional steps. It covers the
integration state, sensor readings, contacts and frames, actuator outputs and
sparse moments, tendon quantities, inertia and factors, accelerations, damper
and passive forces, constraint forces and, for implicit integration, the
velocity derivative and LU factor. Each CSV includes a SHA-256 digest of the
matching bytes.

For timing, the driver restores the warmed integration state before each of
nine batches. The reported time is the median of four process medians per
build, alternating which build runs first. The CSV ranges span all 36 batches.
Loading, trace output, rendering and the Python harness are outside the timer.
The measurements use process CPU time on logical CPU 4 of a Ryzen 9 9900X
running Linux x86-64. Both builds use GCC 15.3, Release, LTO, AVX and disabled
floating-point contraction.

The traces matched byte for byte across 15,860 steps per precision. Separate
checks compared 12-step traces for 111 XML files under `model/` and 256
randomized joint trees in each precision. For the USB-C comparison in double
precision, the baseline alone used a 256 MiB arena. A separate 64-step
insertion check matched for three commands in both precisions.
Stress tests also compared 864,000 rays against `mj_ray` and 100,000 sparse
row pairs against a linear merge. These checks cover the sampled inputs.

CTest passed 5,117 double-precision and 5,102 single-precision tests, with 14
single-precision skips and one disabled test in each build. The Clang 21
AddressSanitizer run passed 1,049 tests across 14 engine executables, with
one skip. The [mj_setConst fixture](../test/engine/testdata/flex_setconst.xml)
puts the inelastic flex first so the test reaches the passive contact lookup
before the stiffness check returns early on GCC with LTO.

## Reproduce on Linux

Use Bash, Python 3.11 or newer, CMake, Ninja and a C++17 compiler. Run from
the repository root. Choose a logical CPU available on the host.

```bash
set -euo pipefail
tmp=$(mktemp -d)
cpu=4
build_mujoco() {
  local name=$1 rev=$2
  shift 2
  mkdir -p "$tmp/$name-src"
  git archive "$rev" | tar -x -C "$tmp/$name-src"
  cmake -S "$tmp/$name-src" -B "$tmp/$name" -G Ninja \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_LIBDIR=lib \
    -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DMUJOCO_BUILD_TESTS=OFF \
    -DMUJOCO_BUILD_EXAMPLES=OFF -DMUJOCO_BUILD_SIMULATE=OFF "$@"
  cmake --build "$tmp/$name" --target mujoco --parallel 8
}
base=992cee90c6b97f0945be656aced1425e9588c2cc
candidate=4a8f359de3bb6220a49893783e7aaca464cc7e88
build_mujoco base "$base"
build_mujoco candidate "$candidate"
run=(python3 research/measure_runtime.py "$tmp/base/lib" "$tmp/candidate/lib" --cpu "$cpu" --trials 4)
"${run[@]}" --case head --size 360
"${run[@]}" > "$tmp/runtime-double.csv"
```

For a local MJCF, use `"${run[@]}" --model path/to/robot.xml --steps 256`.
The driver starts at the default pose with small deterministic controls.
Controllers, keyframes and plugin loading may need model-specific setup.
To check the earlier gains and run single precision in the same shell, use

```bash
build_mujoco upstream dc610028a9355d9f9b178191a6d718ee6375ce65
python3 research/measure_runtime.py "$tmp/upstream/lib" "$tmp/base/lib" \
  --cpu "$cpu" --trials 4 --case distance --case humanoid --case lidar \
  --size 1 --size 360 > "$tmp/runtime-upstream.csv"
flags=(-DCMAKE_C_FLAGS=-DmjUSESINGLE -DCMAKE_CXX_FLAGS=-DmjUSESINGLE)
build_mujoco base32 "$base" "${flags[@]}"
build_mujoco candidate32 "$candidate" "${flags[@]}"
python3 research/measure_runtime.py "$tmp/base32/lib" "$tmp/candidate32/lib" \
  --cpu "$cpu" --trials 4 --single > "$tmp/runtime-single.csv"
```
