# Scaling one MuJoCo scene on the CPU

For the expanded 65-case experiment, see [CPU time and memory](SCALING.md) and
the [full CSV](scaling.csv). The results below cover the original eight fixes.

These measurements count complete `mj_step` calls on one CPU core. Each row
compares the same inputs and simulation settings in two builds. All copies
share a single `mjModel` and `mjData`. They are spatially separated, with
independent joints and four site actuators per copy. This is a scaling test
for the CPU implementation. It does not measure independent GPU worlds,
learning throughput, rendering, or controller inference.

## Results

The baseline is [upstream 8d5d3859c](https://github.com/google-deepmind/mujoco/commit/8d5d3859c2471356a511106cb708b17759146463).
The candidate is [the eight fixes together](https://github.com/JeelChatrola/mujoco/commit/5d90513d90af637aaa774c8f62c548b36259ca01).
Both use the default double-precision Release settings, including link-time
optimization, on Linux x86-64 with GCC 15.3 and an AMD Ryzen 9 9900X.
Times are medians of nine batches on logical CPU 4. Speedup is the ratio
of the two medians before rounding.

| Scene | Copies | Upstream | Combined | Speedup |
| --- | ---: | ---: | ---: | ---: |
| Crazyflie | 1 | 3.875 µs | 3.730 µs | 1.04× |
| Crazyflie | 128 | 1.509 ms | 427.367 µs | 3.53× |
| Crazyflie | 512 | 21.687 ms | 1.697 ms | 12.78× |
| Crazyflie | 1,024 | 83.407 ms | 3.437 ms | 24.27× |
| Arm | 1 | 4.435 µs | 4.422 µs | 1.00× |
| Arm | 128 | 1.442 ms | 458.750 µs | 3.14× |
| Arm | 512 | 18.118 ms | 1.860 ms | 9.74× |
| Arm | 1,024 | 66.138 ms | 3.733 ms | 17.72× |
| Sites | 1 | 0.965 µs | 0.908 µs | 1.06× |
| Sites | 128 | 325.510 µs | 56.736 µs | 5.74× |
| Sites | 512 | 5.230 ms | 225.938 µs | 23.15× |
| Sites | 1,024 | 20.771 ms | 452.417 µs | 45.91× |
| Sites | 2,048 | 81.192 ms | 904.500 µs | 89.76× |
| Sites | 4,096 | 385.3625 ms | 1.8275 ms | 210.87× |

The two builds produced byte-identical traces over 1,724 steps across these
17 scene configurations. The standalone actuator change passed the same
trace check in both precisions.

[All configurations, batch lengths, timing ranges and trace lengths](release.csv)
are available in CSV format. The [individual fixes](../PERFORMANCE.md) have
separate benchmarks, including a stock humanoid and a body-distance sensor
on an unmodified test model. A faster operation accelerates a full step
only to the extent that the step spends time in that operation.

The actuator change on its own also has [double-precision](site-double.csv)
and [single-precision](site-single.csv) results for all 17 cases. These runs
used logical CPU 9, with link-time optimization disabled, while other cores
were building and testing. They compare the isolated actuator branch to
upstream within each precision. Use the default Release measurements above
for the combined result.

## Controls and additional benchmarks

These [additional timings](controls.csv) use the same two Release libraries
and one shared set of Google Benchmark executables. Only the first three
rows measure simulation steps. See [the benchmark instructions](../PERFORMANCE.md#reproduce-on-linux)
to build the executables. Point `LD_LIBRARY_PATH` at the Release library
directories from this page for these runs.

| Operation | Upstream (µs) | Combined (µs) | Speedup |
| --- | ---: | ---: | ---: |
| Step, stock humanoid | 10.374 | 10.280 | 1.01× |
| Step, stock body-distance fixture | 70.888 | 5.193 | 13.65× |
| Step, 16,384 implicit pendulums | 53,321.419 | 2,779.551 | 19.18× |
| Recompute constants, stock humanoid | 20.675 | 19.114 | 1.08× |
| Recompute constants, 100 humanoids | 126,410.421 | 2,398.049 | 52.71× |

## Why the gap grows

A site actuator projects a force and torque onto joints to determine its
effect. For every actuator, the old code constructed translation and rotation
Jacobians across **all** degrees of freedom, projected them, then scanned the
result to keep nonzero entries. A site on a free body in these scenes can
only affect its own six degrees of freedom.

With 4,096 free bodies, there are 16,384 actuator rows and 24,576 degrees of
freedom. The original projection considers 402,653,184 potential columns
per transmission pass. Walking just the joint chains visits 98,304.
The implementation also handles a moving reference site, skips shared ancestors
whose motion cancels, and preserves sorted sparse columns. It keeps the same
timestep, integration method, control signals and solver settings.

The arm uses implicit integration. Even after reducing actuator work,
a CPU sample profile attributed 79% of a 1,024-arm run to sparse LU
factorization. That routine used to check every preceding row above each
pivot. The structural nonzeros in the pivot row already identify the
corresponding rows. Following those entries preserves the reverse pivot order
and removes checks of disconnected branches. The matrix values may still be
asymmetric. [The solver fix](https://github.com/JeelChatrola/mujoco/tree/jeel/implicit-sparse-lu)
is independent of [the actuator change](https://github.com/JeelChatrola/mujoco/tree/jeel/site-actuator-moments).

## Inputs

- **Crazyflie** uses the [Menagerie Crazyflie 2](https://github.com/google-deepmind/mujoco_menagerie/blob/526cc497b73413ecd990200b926be9357c6e6b26/bitcraze_crazyflie_2/cf2.xml)
  with all 39 meshes, sensors, air drag and RK4. Thrust is set to 0.26487 N
  with small, nonzero torque commands. Replication removes the original
  keyframe because its control vector fits only one drone.
- **Arm** starts from [refsite.xml](../test/engine/testdata/actuation/refsite.xml).
  Each nine-degree-of-freedom arm has its own reference site. The three
  translation servos are unchanged. One three-axis orientation servo with
  the same gain and damping ratio replaces the three rotation servos. Both
  builds run this same variant with the original implicit integrator.
- **Sites** starts from [sites.xml](../test/engine/testdata/actuation/sites.xml).
  Each free box retains four different site shapes and two integrated controls.
  Gravity stays disabled as in the original file. This deliberately simple
  case isolates the scaling problem with little other work in a step.

The [generator](run_rollouts.py) places copies in rows of 16. Scenes with
at least 1,024 copies use a 192 MiB arena in both builds. The [driver](rollout.cc)
sets deterministic controls, runs four warmup steps, and saves the integration
state. It restores that state before each timed batch. Only the stepping loop
is timed, using process CPU time. Both builds use the same number of steps
per batch. Loading, state restoration, control initialization and output
checks are outside the timed loop.

With `--check`, a separate process records outputs after every checked step,
including warmup. A binary comparison covers the integration state, sensor
readings, generalized actuator forces, actuator lengths, velocities, forces,
sparse moment rows and column indices, constraint forces, and the velocity
derivative and LU factor for implicit integration. The driver fails on a
MuJoCo warning, a non-finite checked velocity or a trace difference.

## Reproduce on Linux

Use Bash, Python 3, a C++17 compiler, CMake and Ninja. Run from the repository
root on `research/evaluate`. Pick an available logical CPU. The builds use the
same compiler and checkout headers. For a quick check, skip the download and
run with `--max-copies 128` in place of `--crazyflie "$out/cf2"`.

```bash
set -euo pipefail
cpu=4
out=$(mktemp -d)
base=8d5d3859c2471356a511106cb708b17759146463
candidate=HEAD
# Some Nix GCC wrappers omit the archive tools needed for link-time optimization.
if command -v gcc >/dev/null && ! command -v gcc-ar >/dev/null; then
  cc1=$(gcc -print-prog-name=cc1)
  gccbin=${cc1%%/libexec/*}/bin
  if [[ -x "$gccbin/gcc-ar" && -x "$gccbin/gcc-ranlib" ]]; then
    mkdir -p "$out/tools"
    ln -s "$gccbin"/gcc-{ar,ranlib} "$out/tools/"
    export PATH="$out/tools:$PATH"
  fi
fi
for label in base candidate; do
  mkdir -p "$out/src-$label"
  git archive "${!label}" | tar -x -C "$out/src-$label"
  cmake -G Ninja -S "$out/src-$label" -B "$out/$label" \
    -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_LIBDIR=lib \
    -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DMUJOCO_BUILD_TESTS=OFF \
    -DMUJOCO_BUILD_EXAMPLES=OFF -DMUJOCO_BUILD_SIMULATE=OFF
  cmake --build "$out/$label" --target mujoco -j 6
done

url=https://raw.githubusercontent.com/google-deepmind/mujoco_menagerie/526cc497b73413ecd990200b926be9357c6e6b26/bitcraze_crazyflie_2
mkdir -p "$out/cf2/assets"
curl -fsSL --retry 3 "$url/cf2.xml" -o "$out/cf2/cf2.xml"
for mesh in cf2_{0..6}.obj cf2_collision_{0..31}.obj; do
  curl -fsSL --retry 3 "$url/assets/$mesh" -o "$out/cf2/assets/$mesh"
done

python3 research/run_rollouts.py "$out/base/lib" "$out/candidate/lib" \
  --cpu "$cpu" --crazyflie "$out/cf2" --check | tee "$out/times.csv"
```

Use `--model sites`, `--model refsite`, or `--model cf2` to run a single family.
The initial build and the larger XML files can take several minutes.
The CSV includes the fastest and slowest batch for each revision to make
timing variability visible.

For the isolated actuator runs, set `candidate=jeel/site-actuator-moments`
and add `-DCMAKE_INTERPROCEDURAL_OPTIMIZATION=OFF` to both builds. For single
precision add `-DCMAKE_C_FLAGS=-DmjUSESINGLE -DCMAKE_CXX_FLAGS=-DmjUSESINGLE`
to both builds and pass `--single` to the driver.
