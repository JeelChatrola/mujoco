"""Compare Linux CPU model compilation, sparse tendons and implicit derivatives."""

import argparse
import csv
import filecmp
import hashlib
import os
from pathlib import Path
import statistics
import subprocess
import sys
import tempfile

from run_rollouts import ROOT


# Identical batch lengths per build. The trunk isolates shared-ancestor traversal.
BATCH = {4: 2048, 16: 512, 128: 128, 1024: 16, 4096: 4, 8192: 2,
         16384: 1, 32768: 1}
CASES = {
    'fixed': (4, 16, 128, 1024, 4096, 8192, 16384, 32768),
    'fixed-mix': (16, 128, 1024, 4096, 8192, 16384),
    'cable': (4, 16, 128, 1024, 4096, 8192, 16384, 32768),
    'zig': (16, 128, 1024, 4096, 8192, 16384),
    'many': (4, 16, 128, 1024, 4096, 8192),
    'dual': (4, 16, 128, 1024, 4096, 8192, 16384),
    'twin': (4, 16, 128, 1024, 4096, 8192),
    'trunk': (4, 64, 256, 480),
}


BRANCHES = {
    'symmetric': (4, 16, 128, 1024, 4096, 8192, 16384, 32768),
    'spokes': (4, 16, 128, 1024, 4096, 8192, 16384),
    'multi': (4, 128, 1024, 4096),
    'weld': (4, 128, 1024, 4096),
    'bones': (4, 128, 1024, 4096),
    'paired': (4, 128, 1024, 4096, 8192, 16384, 32768),
}


def branch(kind, n):
    """Wide trees or separate slides joined by pairwise transmission paths."""
    limbs, tendons, motors = [], [], []
    for i in range(n):
        if kind in ('symmetric', 'paired'):
            joint = f'<joint name="j{i}" type="slide" axis="0 0 1"/>'
        else:
            joint = f'<joint name="j{i}" axis="{i % 3 + 1} 1 .5"/>'
        end = f'<site name="s{i}" pos=".01 .01 0"/>'
        if kind == 'weld':
            end = f'<body pos="0 .01 .03"><geom/>{end}</body>'
        elif kind == 'bones':
            end = f'<body pos="0 .03 -.02"><joint type="ball"/><geom/>{end}</body>'
        pos = f'{.025 * (i % 32)} {.025 * (i // 32)} -.01'
        limbs.append(f'<body pos="{pos}">{joint}<geom/>{end}</body>')
        if kind == 'paired' and i < n // 2:
            j = n - 1 - i
            tendons.append(f'<fixed name="t{i}"><joint joint="j{i}" coef="1"/>'
                           f'<joint joint="j{j}" coef="-1"/></fixed>')
            motors.append(f'<motor tendon="t{i}"/>')
    body = ''.join(limbs)
    if kind != 'paired':
        root = '<joint type="slide" axis="0 0 1"/>' if kind == 'symmetric' else '<freejoint/>'
        body = f'<body>{root}<geom/>{body}</body>'
    if kind == 'multi':
        body = '<body><joint/><geom/></body>' + body + '<body><freejoint/><geom/></body>'
    return f"""<mujoco>
      <option integrator="implicit" gravity="0 0 0" jacobian="sparse" solver="CG">
        <flag contact="disable"/>
      </option>
      <size memory="256M"/>
      <default>
        <joint damping=".002" armature=".1"/>
        <geom mass=".02" size=".015" pos=".02 .01 .03" contype="0" conaffinity="0"/>
      </default>
      <worldbody>{body}</worldbody>
      <tendon>{''.join(tendons)}</tendon>
      <actuator>{''.join(motors)}</actuator>
    </mujoco>"""


def trunk(n):
    """A 3-DoF trunk with 64 endpoints, each driven by three slides."""
    joints = ('<joint type="slide" axis="1 0 0"/>'
              '<joint type="slide" axis="0 1 0"/>')
    bodies = []
    for i in range(n):
        axis = ('1 0 0', '0 1 0', '0 0 1')[i % 3]
        bodies.append(f'<body pos=".03 0 .01"><joint axis="{axis}"/>{joints}<geom/>')
    for i in range(64):
        bodies.append(f'<body pos=".03 {i * .025} .01"><joint type="slide" axis="0 0 1"/>'
                      f'{joints}<geom/><site name="s{i}"/></body>')
    path = ''.join(f'<site site="s{i}"/>' for i in range(64))
    return f"""
    <mujoco>
      <option gravity="0 0 0" jacobian="sparse" solver="CG"><flag contact="disable"/></option>
      <size memory="256M"/>
      <default>
        <joint armature=".2"/>
        <geom size=".02" mass=".02" contype="0" conaffinity="0"/>
      </default>
      <worldbody>{''.join(bodies)}{'</body>' * n}</worldbody>
      <tendon><spatial>{path}</spatial></tendon>
    </mujoco>"""


def scene(kind, n):
    """Slides with a single routed tendon or independently driven targets."""
    if kind == 'trunk':
        return trunk(n)
    bodies = ''.join(f'<body pos="{.017*i:.7f} {i % 3 * .02} .1"><joint name="j{i}"/>'
                     f'<geom/><site name="s{i}"/></body>' for i in range(n))
    route = range(n)
    if kind in ('fixed-mix', 'zig'):
        route = [i//2 if i % 2 == 0 else n - 1 - i//2 for i in range(n)]
    tendons = []
    actuators = []
    if kind in ('many', 'dual', 'twin'):
        for i in range(n):
            if kind != 'dual':
                tendons.append(f'<spatial name="t{i}"><site site="base"/>'
                               f'<site site="s{i}"/></spatial>')
            if kind == 'many':
                actuators.append(f'<motor tendon="t{i}"/>')
            else:
                target = f'joint="j{i}"' if kind == 'dual' else f'tendon="t{i}"'
                for gear in (1, -1):
                    actuators.append(f'<motor {target} armature=".01" damping=".05" gear="{gear}"/>')
    else:
        if kind.startswith('fixed'):
            items = ''.join(f'<joint joint="j{i}" coef="{1 - (i % 2)*2}"/>' for i in route)
            tendons.append(f'<fixed name="route">{items}</fixed>')
        else:
            items = ''.join(f'<site site="s{i}"/>' for i in route)
            tendons.append(f'<spatial name="route"><site site="base"/>{items}</spatial>')
        actuators.append('<motor tendon="route"/>')
    return f"""
    <mujoco>
      <option gravity="0 0 0" jacobian="sparse"><flag contact="disable"/></option>
      <size memory="128M"/>
      <default>
        <joint type="slide" axis="0 1 0" damping=".01"/>
        <geom size=".01" mass=".15" contype="0" conaffinity="0"/>
      </default>
      <worldbody><site name="base" pos="-.01 -.01 .1"/>{bodies}</worldbody>
      <tendon>{''.join(tendons)}</tendon>
      <actuator>{''.join(actuators)}</actuator>
    </mujoco>"""


def compile_drivers(out, lib, single):
    for name in ('rollout', 'tendon_bench'):
        subprocess.run([os.getenv('CXX', 'c++'), '-std=c++17', '-O3',
                        *(['-DmjUSESINGLE'] if single else []),
                        '-I', ROOT / 'include', '-I', ROOT, ROOT / 'research' / f'{name}.cc',
                        '-L', lib, '-lmujoco', '-o', out / name], check=True)


def read_metrics(command, env):
    values = subprocess.check_output(command, env=env, text=True)
    return {k: float(v) for k, v in (item.split('=') for item in values.split())}


def compare(files):
    if not files[0].stat().st_size or not filecmp.cmp(*files, shallow=False):
        raise ValueError(f'Missing or mismatched outputs: {files}')
    with files[0].open('rb') as f:
        return hashlib.file_digest(f, 'sha256').hexdigest()


def measure(args, out):
    libs = [args.base.resolve(), args.candidate.resolve()]
    for lib in libs:
        if not (lib / 'libmujoco.so').is_file():
            raise FileNotFoundError(lib / 'libmujoco.so')
    compile_drivers(out, libs[0], args.single)
    envs = [dict(os.environ, LD_LIBRARY_PATH=str(lib)) for lib in libs]
    if args.cpu is not None:
        os.sched_setaffinity(0, {args.cpu})
    writer = csv.writer(sys.stdout, lineterminator='\n')
    writer.writerow(['case', 'size', 'batch', 'trace_steps', 'compile_trials', 'metric',
                     'base', 'candidate', 'ratio', 'sha256'])
    cases = BRANCHES if args.inertia else CASES
    generate = branch if args.inertia else scene
    stage_mode = 'inertia' if args.inertia else 'stages'
    trace_mode = 'inertia' if args.inertia else 'tendons'
    for name, sizes in cases.items():
        if args.case and name not in args.case:
            continue
        for n in sizes:
            if args.size and n not in args.size:
                continue
            print(f'Checking {name} {n}', file=sys.stderr, flush=True)
            xml = out / f'{name}-{n}.xml'
            xml.write_text(generate(name, n))
            files = [out / f'{i}.mjb' for i in range(2)]
            traces = [out / f'{i}.bin' for i in range(2)]
            samples = [[], []]
            for rep in range(args.trials):
                for i in ((0, 1) if rep % 2 == 0 else (1, 0)):
                    files[i].unlink(missing_ok=True)
                    samples[i].append(read_metrics([out / 'tendon_bench', 'compile',
                                                    xml, files[i]], envs[i]))
                mjb_hash = compare(files)
            values = [{key: statistics.median(sample[key] for sample in runs)
                       for key in runs[0]} for runs in samples]
            batch = 64 if name == 'trunk' else BATCH[n]
            for i in range(2):
                values[i].update(read_metrics([out / 'tendon_bench', stage_mode, files[i],
                                               str(batch), traces[i]], envs[i]))
            stage = 'passive_us' if name == 'dual' else 'tendon_us'
            if args.inertia:
                stage = 'derivative_us'
            digests = {'compile_us': mjb_hash, stage: compare(traces)}
            checks = 0
            if name != 'trunk':
                checks = min(32, 2 * batch)
                for i in range(2):
                    with traces[i].open('wb') as f:
                        subprocess.run([out / 'rollout', files[i], str(checks), 'trace', trace_mode],
                                       env=envs[i], stdout=f, check=True)
                    output = subprocess.check_output(
                        [out / 'rollout', files[i], str(batch), 'time', trace_mode],
                        env=envs[i], text=True)
                    for k, v in zip(('step_us', 'min_us', 'max_us'), output.split()[-3:]):
                        values[i][k] = float(v)
                digests['step_us'] = compare(traces)
            for path in (*files, *traces, xml):
                path.unlink()
            for k, x in values[0].items():
                y = values[1][k]
                writer.writerow([name, n, batch, checks + 4 if checks else 0, args.trials,
                                 k, x, y, round(x / y, 5) if y else '', digests.get(k, '')])
            sys.stdout.flush()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base', type=Path, help='Directory with the baseline libmujoco.so')
    parser.add_argument('candidate', type=Path, help='Directory with the candidate libmujoco.so')
    parser.add_argument('--single', action='store_true', help='Both builds use mjUSESINGLE')
    parser.add_argument('--cpu', type=int, help='Pin to one logical processor')
    parser.add_argument('--trials', type=int, default=5, help='Independent compiler trials')
    parser.add_argument('--inertia', action='store_true', help='Run the implicit branch suite')
    parser.add_argument('--case', choices=(*CASES, *BRANCHES), action='append')
    parser.add_argument('--size', type=int, action='append')
    args = parser.parse_args()
    if args.case and not set(args.case).issubset(BRANCHES if args.inertia else CASES):
        parser.error('Selected case is outside this suite')
    if args.trials < 1:
        parser.error('Need at least one compiler trial')
    with tempfile.TemporaryDirectory() as tmp:
        measure(args, Path(tmp))
