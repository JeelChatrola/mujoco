# CPU tendon and actuator scaling

Two motors driving each of 16,384 independent slides took **1.562 ms per
step** on the fork and **217.088 ms** upstream. The same test at four
slides took **0.77–0.78 µs** on both builds. The gains depend on the
number of transmissions sharing targets and the length of the tendon path.

These stress tests compare [upstream dc610028a](https://github.com/google-deepmind/mujoco/commit/dc610028a9355d9f9b178191a6d718ee6375ce65)
with [the combined fork at a14eb093a](https://github.com/JeelChatrola/mujoco/commit/a14eb093a9deee589a5f23e84c61bd7ef53eb8cc).
They use sparse Jacobians, no contacts and the same physics options and
controls in both builds. All 51 cases are in the [measurement log](tendons.csv).
The [general scaling study](SCALING.md) covers collisions, range sensors,
contacts, startup and ordinary robot controls.

## Complete steps

| Model | Size | Upstream ms | Fork ms | Speedup |
|---|---:|---:|---:|---:|
| Two motors per joint | 128 | 0.0301 | 0.0115 | 2.63× |
| Two motors per joint | 8,192 | 58.073 | 0.811 | 71.6× |
| Two motors per joint | 16,384 | 217.088 | 1.562 | 139.0× |
| Two motors per spatial tendon | 8,192 | 98.102 | 1.622 | 60.5× |
| One motor per spatial tendon | 8,192 | 0.795 | 0.808 | 0.98× |
| One fixed tendon | 32,768 | 265.969 | 2.557 | 104.0× |
| One fixed tendon with alternating endpoints | 16,384 | 59.895 | 1.138 | 52.6× |
| One spatial tendon | 32,768 | 70.496 | 4.957 | 14.2× |
| One spatial tendon with alternating endpoints | 16,384 | 21.164 | 1.315 | 16.1× |

Size counts independent slides. For the paired drives, both motors have
armature and damping and their gears have opposite signs. For a single
long path, every slide contributes one joint or one site. Alternating paths
visit the outermost remaining slides in turn. The single-motor control has
one short tendon per slide. Its step took up to 4.8% longer in these trials.

## Where the savings came from

- A shared joint or tendon previously triggered repeated scans of every
  actuator. A temporary index visits contributors in their original order.
  At 16,384 shared joints, the passive stage took 110.198 → 0.127 ms.
  The index added 196,632 bytes of peak MuJoCo stack use in that stage.
  The original scan remains available when stack space is limited.
- Looking up a column for each wrap could scan the same row from its start
  many times. Direct indexing and binary search reduced `mj_tendon` on the
  longest fixed path from 230.585 ms to 74.27 µs. That 3,105× figure
  describes the isolated stage. The complete step improved 104×.
- Sparse derivative scratch follows the maximum columns a segment can use.
  On the 32,768-slide spatial path, the peak stack for `mj_tendonDot` fell
  from 2,752,536 to 192 bytes. Its runtime was similar because all 32,768
  segments still need evaluation. In the separate shared-trunk test, the
  walk now ends at the common ancestor. With 480 three-DoF trunk bodies and
  64 moving endpoints the sweep took 400.58 → 7.71 µs and 137,112 → 528
  stack bytes. The four shared-trunk cases measure stages only.
- Compilation now counts tendon contributions while computing the sparse
  layout and reuses visited marks across paths. With 8,192 paired tendon
  drives, `mj_compile` took 1,072.81 → 63.34 ms, excluding XML parsing.
  A separate `mj_setConst` took 678.47 → 2.37 ms. Peak process RSS through
  compilation was nearly unchanged at about 153 MiB. The single-motor
  8,192-tendon case also improved in setup, with `mj_setConst` taking
  124.13 → 1.65 ms.

## Reproduction and checks

The [Python driver](measure_tendons.py) builds the [stage driver](tendon_bench.cc)
and [step driver](rollout.cc). Linux x86-64, Ryzen 9 9900X logical core 4,
GCC 15.3 Release, AVX, link-time optimization, disabled floating-point
contraction, double precision. Use the [build function](SCALING.md#reproduce-on-linux)
from the earlier study in this checkout with the commits below.

```sh
build_mujoco base dc610028a9355d9f9b178191a6d718ee6375ce65
build_mujoco candidate a14eb093a9deee589a5f23e84c61bd7ef53eb8cc
python3 research/measure_tendons.py "$tmp/base/lib" "$tmp/candidate/lib" \
  --cpu 4 > "$tmp/tendons.csv"
```

Use `--case twin --size 8192` for a single scene. The compiler ran in five
fresh processes per build and case, alternating order. Times use process
CPU clocks. The medians cover parsing, compilation and a separate constant
reset. `rss_kib` records the high-water mark through compilation. Columns
ending in `_stack` record peak engine stack use in bytes for one stage.

Step timings are medians of nine batches restored to the same integration
state after four warm-up steps. Each stage timing also uses nine batches,
with a separate velocity perturbation. Controls and XML are generated
deterministically. Durations are measured independently and should not be
added. Sub-microsecond changes are particularly sensitive to machine load.

Binary comparisons covered every compiled MJB pair, 51 stage outputs and
**1,118 steps across 47 trajectories**. Checks include integration state,
moments and forces, mass matrices and factors, accelerations, damping forces,
tendon length, velocity and Jacobians. Digests in the CSV identify the
compared files. The largest cases include six checked steps, the smallest
36. These checks cover the specified inputs and fields.
