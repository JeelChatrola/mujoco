# MuJoCo performance measurements

Each change is available separately from the same [upstream revision](https://github.com/google-deepmind/mujoco/commit/8d5d3859c2471356a511106cb708b17759146463).
The `research/evaluate` branch combines all four. The timings below compare each
individual branch with that baseline. Only the first group measures full physics steps.

| Branch | Change |
| --- | --- |
| [jeel/limit-sensor-lookup](https://github.com/JeelChatrola/mujoco/tree/jeel/limit-sensor-lookup) | Stop joint and tendon limit searches before the contact rows. |
| [jeel/spec-tree-iteration](https://github.com/JeelChatrola/mujoco/tree/jeel/spec-tree-iteration) | Use the model's depth-first list when a whole-tree query has a valid element ID. |
| [jeel/discard-visual](https://github.com/JeelChatrola/mujoco/tree/jeel/discard-visual) | Filter each geometry and asset list once, keeping the order of surviving elements. |
| [jeel/subtree-matrices](https://github.com/JeelChatrola/mujoco/tree/jeel/subtree-matrices) | Accumulate only the Jacobian columns for joints that affect each body. |

## Results

Median CPU time over nine repetitions on one pinned AMD Ryzen 9 9900X core,
Linux x86-64, GCC 15.3, Release, AVX enabled, interprocedural optimization off.
Times are in microseconds for double precision. The last two columns show
baseline time divided by changed time in each precision.

| Operation | Baseline (µs) | Changed (µs) | Double | Single |
| --- | ---: | ---: | ---: | ---: |
| Step, stock humanoid | 11.82 | 11.86 | 1.00× | 1.00× |
| Step, 16 sliders | 15.44 | 12.30 | 1.26× | 1.20× |
| Step, 256 sliders | 838.59 | 206.99 | 4.05× | 3.25× |
| Step, 2,048 sliders | 38,961.60 | 1,997.43 | 19.51× | 18.56× |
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

The slider benchmark uses boxes resting on a plane, four contacts and three
inactive limit sensors per slider. The 2,048-slider case has 32,768 contact
constraint rows. The stock humanoid control changed by less than 0.5%.

The site benchmark walks a compiled spec with one site per body through the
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

On the combined branch, 5,079 double-precision tests passed. In single
precision, 5,064 passed and 14 were skipped. Both configurations have one
disabled test. The 24 targeted tests run with AddressSanitizer passed.

The integration state, limit sensor readings and constraint forces matched the
baseline byte for byte over 768 steps per precision in dense and sparse models.
The two subtree queries also matched byte for byte on 7,480 matrices per
precision across 11 models, sampling 12 poses per model.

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
  engine_util_spatial_benchmark_test
for rev in base candidate; do
  echo "$rev"
  for bin in step_benchmark_test spec_benchmark_test engine_util_spatial_benchmark_test; do
    LD_LIBRARY_PATH="$out/$rev/lib" taskset -c "$cpu" "$out/candidate/bin/$bin" \
      --benchmark_filter='BM_StepHumanoid$|BM_StepLimitSensors|BM_SpecIterateSites|BM_SpecDiscardVisual|BM_SubtreeMatrix' \
      --benchmark_min_time=0.12s --benchmark_repetitions=9 \
      --benchmark_out="$out/$rev-$bin.json" --benchmark_out_format=json
  done
done
echo "Measurements saved in $out"
```
