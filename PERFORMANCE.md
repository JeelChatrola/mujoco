# MuJoCo CPU performance measurements

The [latest whole-step comparison](research/RUNTIME.md) measures what the
starting fork already accelerated and what changed for lidar, fluid forces,
motors and sensors. It includes a [runner for local MJCF models](research/measure_runtime.py).

The [earlier CPU results](research/SCALING.md) cover 23 changes and 65 cases,
including first-step latency, allocation, contact sensors and rangefinders.
[Download the measurements](research/scaling.csv).

## Initial eight changes

Each of the first eight branches starts from the same [upstream revision](https://github.com/google-deepmind/mujoco/commit/8d5d3859c2471356a511106cb708b17759146463).
The [original combined commit](https://github.com/JeelChatrola/mujoco/commit/5d90513d90af637aaa774c8f62c548b36259ca01) includes all eight. Start with the
[full-step measurements](research/README.md) for the default Release build,
including the Crazyflie, articulated arm and site actuator workloads. The
largest gains come from avoiding work on unrelated bodies in the same scene.
These numbers describe the CPU engine. MuJoCo Warp has a separate implementation.

| Branch | Change |
| --- | --- |
| [jeel/site-actuator-moments](https://github.com/JeelChatrola/mujoco/tree/jeel/site-actuator-moments) | Project site forces and torques, including orientation servos, onto the joint chains that can move the sites relative to each other. |
| [jeel/implicit-sparse-lu](https://github.com/JeelChatrola/mujoco/tree/jeel/implicit-sparse-lu) | Visit only the rows connected to each pivot when factoring the implicit integrator's matrix. |
| [jeel/body-distance-sensors](https://github.com/JeelChatrola/mujoco/tree/jeel/body-distance-sensors) | Eliminate distant geometry pairs before evaluating exact distance, normal and from-to sensors. |
| [jeel/inertia-constants](https://github.com/JeelChatrola/mujoco/tree/jeel/inertia-constants) | Restrict inertia solves in model setup to the relevant kinematic trees and compute only the diagonal entries needed for inverse weights. |
| [jeel/limit-sensor-lookup](https://github.com/JeelChatrola/mujoco/tree/jeel/limit-sensor-lookup) | Stop joint and tendon limit searches before the contact rows. |
| [jeel/spec-tree-iteration](https://github.com/JeelChatrola/mujoco/tree/jeel/spec-tree-iteration) | Use the model's depth-first list when a whole-tree query has a valid element ID. |
| [jeel/discard-visual](https://github.com/JeelChatrola/mujoco/tree/jeel/discard-visual) | Filter each geometry and asset list once, keeping the order of surviving elements. |
| [jeel/subtree-matrices](https://github.com/JeelChatrola/mujoco/tree/jeel/subtree-matrices) | Accumulate only the Jacobian columns for joints that affect each body. |

## Individual fixes

Median CPU time over nine repetitions on one pinned AMD Ryzen 9 9900X core,
Linux x86-64, GCC 15.3, Release, AVX enabled, interprocedural optimization off.
Times are in microseconds for double precision. The last two columns show
baseline time divided by changed time in each precision. Each measurement
compares a standalone branch against upstream. See the [benchmark medians](research/isolated.csv)
and [site actuator measurements](research/README.md) for the individual timings.

| Operation | Baseline (µs) | Changed (µs) | Double | Single |
| --- | ---: | ---: | ---: | ---: |
| Step, stock humanoid | 11.82 | 11.86 | 1.00× | 1.00× |
| Step, 1 Crazyflie | 4.91 | 4.87 | 1.01× | 1.02× |
| Step, 1,024 Crazyflies | 86,793.75 | 4,737.00 | 18.32× | 16.07× |
| Step, 1,024 arms with orientation servos | 70,229.00 | 22,505.50 | 3.12× | 3.01× |
| Step, 4,096 free boxes with site actuators | 384,989.00 | 2,493.50 | 154.40× | 123.30× |
| Step, 16 sliders | 15.44 | 12.30 | 1.26× | 1.20× |
| Step, 256 sliders | 838.59 | 206.99 | 4.05× | 3.25× |
| Step, 2,048 sliders | 38,961.60 | 1,997.43 | 19.51× | 18.56× |
| Step, body distance sensor | 119.88 | 7.07 | 16.96× | 17.18× |
| Step, 64 implicit pendulums | 13.40 | 12.10 | 1.11× | 1.08× |
| Step, 1,024 implicit pendulums | 398.47 | 187.63 | 2.12× | 1.96× |
| Step, 8,192 implicit pendulums | 14,165.01 | 1,495.86 | 9.47× | 8.61× |
| Step, 16,384 implicit pendulums | 53,475.97 | 3,023.40 | 17.69× | 16.02× |
| Recompute constants, humanoid | 23.64 | 22.13 | 1.07× | 1.06× |
| Recompute constants, humanoid and 100 objects | 823.41 | 76.00 | 10.83× | 9.32× |
| Recompute constants, leaves | 13,470.32 | 372.23 | 36.19× | 34.32× |
| Recompute constants, 100 humanoids | 124,410.25 | 2,692.93 | 46.20× | 44.29× |
| Enumerate 16 sites | 0.423 | 0.090 | 4.71× | 4.78× |
| Enumerate 256 sites | 69.20 | 1.24 | 55.73× | 52.25× |
| Enumerate 2,048 sites | 4,673.30 | 10.35 | 451.58× | 463.36× |
| Discard visuals, 100 geoms | 3.70 | 2.42 | 1.53× | 1.53× |
| Discard visuals, 1,000 geoms | 139.31 | 21.98 | 6.34× | 6.31× |
| Discard visuals, 8,000 geoms | 6,462.61 | 185.97 | 34.75× | 36.24× |
| Discard visuals, 16,000 geoms | 25,600.44 | 624.82 | 40.97× | 29.47× |
| COM Jacobian, humanoid | 0.429 | 0.267 | 1.60× | 1.63× |
| COM Jacobian, humanoid and 100 objects | 19.91 | 1.52 | 13.07× | 11.28× |
| COM Jacobian, particles | 1,164.19 | 7.61 | 152.99× | 100.66× |
| Angular momentum matrix, humanoid | 1.563 | 0.513 | 3.04× | 2.81× |
| Angular momentum matrix, humanoid and 100 objects | 158.98 | 2.78 | 57.21× | 43.10× |
| Angular momentum matrix, particles | 5,515.97 | 14.90 | 370.19× | 272.16× |

The Crazyflie, arm and site-actuated box rows here measure the
[actuator branch alone](https://github.com/JeelChatrola/mujoco/tree/jeel/site-actuator-moments).
The [combined Release comparison](research/README.md) also includes the implicit
solver change, which affects the arm workload.

The slider benchmark uses boxes resting on a plane, four contacts and three
inactive limit sensors per slider. The 2,048-slider case has 32,768 contact
constraint rows. The stock humanoid control for this change varied by less than 0.5%.

The distance benchmark uses the [unchanged upstream fixture](test/engine/testdata/sensor/fromto_body_body.xml).
Two stationary bodies with 50 capsules each give the sensor 2,500 pairs to
consider. The search keeps the original visitation order for ties. It retains
the full search for custom colliders and when native CCD is disabled.

The pendulums have independent hinge joints, gravity and damping with contact
disabled. Their implicit matrix is diagonal. The old factorization checked
134,209,536 possible upper entries per step at 16,384 joints. The new one
visits the stored entries. This change applies to `integrator="implicit"`.
Euler, RK4 and `implicitfast` use other paths.

The constants benchmark calls `mj_setConst` on an already compiled model.
It measures the cost of recomputing model constants, for example after
varying inertial parameters. Whole XML loading also includes parsing,
asset processing, compilation and validation.

The enumeration benchmark walks a compiled spec with one site per body through the
C API. Subtree queries and invalidated IDs retain the original traversal.
The discard benchmark removes nine of every ten geoms on the world body and
excludes spec creation and teardown. The 16,000-geom single-precision result
had high variability (19% coefficient of variation).

Both matrix benchmarks query the world subtree of the bundled
`humanoid/humanoid.xml`, `humanoid/humanoid100.xml` and
`replicate/particle.xml` models after kinematics and center-of-mass setup.
Independent trees benefit most. The matrix and editing speedups cannot be
added to the step speedup.

## Correctness checks

On the combined branch, 5,085 double-precision tests passed. In single
precision, 5,070 passed and 14 were skipped. Both configurations have one
disabled test. All 64 targeted tests run with AddressSanitizer passed.

The integration state, limit sensor readings and constraint forces matched the
baseline byte for byte over 768 steps per precision in dense and sparse models.
The two subtree queries also matched byte for byte on 7,480 matrices per
precision across 11 models, sampling 12 poses per model.

The distance sensors matched 64,800 scalar outputs per precision across 3,600
randomized poses, five cutoffs, and a mix of primitives, meshes and a plane.
The implicit solver produced byte-identical factors on 10,000 randomized
tree matrices per precision, including clamped pivots and sleeping trees.
Thirteen simulation trajectories per precision matched over 132 steps each,
including the constraint forces, velocity derivatives and implicit factors.

The inertia change also produced identical serialized models for 349
repository XML files per precision, both on initial compilation and after
increasing each dof's armature and calling `mj_setConst` again.

## Reproduce on Linux

Run from the repository root on `research/evaluate` with Bash, CMake, Ninja
and a C/C++ compiler. Set `cpu` to an available logical CPU. The same benchmark
executables load each library in a separate process. To isolate one change,
set `candidate` to its revision. The benchmarks are built from the combined
branch so all filters remain available.

```bash
set -euo pipefail
cpu=4
base=8d5d3859c2471356a511106cb708b17759146463
candidate=HEAD
out=$(mktemp -d)
opts=(-G Ninja -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_LIBDIR=lib
      -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DCMAKE_INTERPROCEDURAL_OPTIMIZATION=OFF
      -DMUJOCO_BUILD_EXAMPLES=OFF -DMUJOCO_BUILD_SIMULATE=OFF
      -DMUJOCO_BUILD_TESTS=ON -DMUJOCO_TEST_PYTHON_UTIL=OFF)
# For single precision, uncomment the next line before building both libraries.
# opts+=(-DCMAKE_C_FLAGS=-DmjUSESINGLE -DCMAKE_CXX_FLAGS=-DmjUSESINGLE)
mkdir -p "$out/src-base" "$out/src-candidate"
git archive "$base" | tar -x -C "$out/src-base"
git archive "$candidate" | tar -x -C "$out/src-candidate"
git archive HEAD test/benchmark | tar -x -C "$out/src-candidate"
for label in base candidate; do
  cmake -S "$out/src-$label" -B "$out/$label" "${opts[@]}"
  cmake --build "$out/$label" -j 6 --target mujoco
done
cmake --build "$out/candidate" -j 6 --target step_benchmark_test spec_benchmark_test \
  engine_util_spatial_benchmark_test inertia_benchmark_test
cd test
for rev in base candidate; do
  echo "$rev"
  for bin in step_benchmark_test spec_benchmark_test engine_util_spatial_benchmark_test inertia_benchmark_test; do
    LD_LIBRARY_PATH="$out/$rev/lib" taskset -c "$cpu" "$out/candidate/bin/$bin" \
      --benchmark_filter='BM_StepHumanoid$|BM_StepLimitSensors|BM_StepBodyDistance|BM_StepSiteActuators|BM_StepImplicitPendulums|BM_SetConst|BM_SpecIterateSites|BM_SpecDiscardVisual|BM_SubtreeMatrix' \
      --benchmark_min_time=0.12s --benchmark_repetitions=9 \
      --benchmark_out="$out/$rev-$bin.json" --benchmark_out_format=json
  done
done
cd ..
echo "Measurements saved in $out"
```
