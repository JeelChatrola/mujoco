"""Compare full CPU steps and binary traces on Linux, using two MuJoCo builds."""

import argparse
import csv
import os
import statistics
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from pathlib import Path

from measure_tendons import branch, compare, scene
from run_rollouts import ROOT

HUMANOID = ROOT / 'model/humanoid/humanoid.xml'
STOCK = {
    'humanoid': HUMANOID,
    'crowd': ROOT / 'model/humanoid/100_humanoids.xml',
    'leaves': ROOT / 'model/replicate/leaves.xml',
    'distance': ROOT / 'test/engine/testdata/sensor/fromto_body_body.xml',
}
# Each entry maps model size to the number of complete mj_step calls per batch.
BATCH = {
    'humanoid': {1: 4096},
    'crowd': {100: 48},
    'leaves': {300: 64},
    'distance': {1: 1024},
    'lidar': {16: 256, 64: 128, 360: 64, 1080: 32},
    'head': {16: 256, 360: 256, 1080: 256},
    'ellipsoid': {16: 1024, 128: 128, 512: 16, 1024: 8},
    'nested': {16: 1024, 128: 128, 512: 16, 1024: 8},
    'box': {16: 1024, 128: 128, 512: 16, 1024: 8},
    'motor': {16: 1024, 128: 128, 1024: 24, 4096: 4, 8192: 2},
    'tforce': {16: 2048, 128: 256, 1024: 32, 4096: 4, 8192: 2},
    'limits': {16: 1024, 1024: 32, 8192: 4, 16384: 2},
    'tlimits': {16: 1024, 1024: 32, 8192: 4, 16384: 2},
}


def lidar(kind, n):
    """A motorized scanner or the stock humanoid with a head-mounted scanner."""
    if kind == 'head':
        root = ET.parse(HUMANOID).getroot()
        mount = root.find(".//body[@name='head']")
    else:
        root = ET.fromstring("""
          <mujoco>
            <option gravity="0 0 0"/>
            <worldbody>
              <body pos="0 0 .45">
                <joint name="yaw"/>
                <geom size=".1" mass="1"/>
              </body>
            </worldbody>
            <actuator><motor joint="yaw"/></actuator>
          </mujoco>""")
        mount = root.find('worldbody/body')
    ET.SubElement(root, 'size', memory='16M')
    # Leave space for the humanoid and keep its original floor and collisions.
    gap = 2 if kind == 'head' else 1
    rows = ET.SubElement(root.find('worldbody'), 'replicate', count='32', offset=f'{gap} 0 0')
    grid = ET.SubElement(rows, 'replicate', count='32', offset=f'0 {gap} 0')
    ET.SubElement(
        grid,
        'geom',
        type='box',
        size=f'.14 .11 {gap / 2}',
        pos=f'{-15.5 * gap} {-15.5 * gap} {gap / 2}',
    )
    rays = ET.SubElement(mount, 'replicate', count=str(n), euler=f'0 0 {360 / n}')
    ET.SubElement(rays, 'site', name='beam', zaxis='1 0 0')
    ET.SubElement(
        ET.SubElement(root, 'sensor'), 'rangefinder', site='beam', data='dist point normal'
    )
    return root


def implicit(kind, n):
    """Hinges on a common free base, with fluid drag or site velocity servos."""
    root = ET.fromstring(branch('spokes', n))
    if kind == 'motor':
        for i in range(n):
            ET.SubElement(
                root.find('actuator'), 'velocity', site=f's{i}', gear='1 0 0 0 0 0', kv='.2'
            )
    else:
        root.find('option').attrib.update(density='1.2', viscosity='1.8e-5', wind='1 2 3')
        if kind in ('ellipsoid', 'nested'):
            root.find('default/geom').attrib.update(
                type='ellipsoid', fluidshape='ellipsoid', size='.015 .009 .006'
            )
        if kind == 'nested':
            # An earlier sibling leaves a hole in the hub's derivative rows.
            world = root.find('worldbody')
            hub = world.find('body')
            world.remove(hub)
            trunk = ET.SubElement(world, 'body')
            ET.SubElement(trunk, 'joint', type='slide')
            ET.SubElement(trunk, 'geom')
            trunk.append(ET.fromstring('<body><joint/><geom/></body>'))
            trunk.append(hub)
            hub.remove(hub.find('freejoint'))
            for axis in ('1 0 0', '0 1 0', '0 0 1'):
                ET.SubElement(hub, 'joint', type='slide', axis=axis)
            ET.SubElement(hub, 'joint', type='ball')
    return root


def limits(kind, n):
    """Independent slides with position, velocity and force sensors per limit."""
    joint = kind == 'limits'
    target, prefix = ('joint', 'j') if joint else ('tendon', 't')
    limit = 'range="0 .1" margin=".003"'
    bodies = ''.join(
        f'<body pos="{i * 0.1} 0 0"><joint name="j{i}" type="slide" '
        f'{limit if joint else ""}/><geom size=".02" mass=".1"/></body>'
        for i in range(n)
    )
    tendons = (
        ''
        if joint
        else ''.join(
            f'<fixed name="t{i}" {limit}><joint joint="j{i}" coef="1"/></fixed>' for i in range(n)
        )
    )
    sensors = ''.join(
        f'<{target}limit{meas} {target}="{prefix}{i}"/>'
        for i in range(n)
        for meas in ('pos', 'vel', 'frc')
    )
    return ET.fromstring(f"""<mujoco>
      <size memory="256M"/>
      <worldbody>{bodies}</worldbody>
      <tendon>{tendons}</tendon>
      <sensor>{sensors}</sensor>
    </mujoco>""")


def tendon_forces(_, n):
    """Two motors on each spatial tendon, with one force sensor per tendon."""
    root = ET.fromstring(scene('twin', n))
    sensors = ET.SubElement(root, 'sensor')
    for i in range(n):
        ET.SubElement(sensors, 'tendonactuatorfrc', tendon=f't{i}')
    return root


GENERATORS = {
    'lidar': lidar,
    'head': lidar,
    'ellipsoid': implicit,
    'nested': implicit,
    'box': implicit,
    'motor': implicit,
    'limits': limits,
    'tlimits': limits,
    'tforce': tendon_forces,
}


def models(args, out):
    if args.model:
        yield args.model.stem, '', args.model.resolve(), args.steps or 128
        return

    for name, batches in BATCH.items():
        if args.case and name not in args.case:
            continue
        for size, batch in batches.items():
            if args.size and size not in args.size:
                continue
            if name in STOCK:
                path = STOCK[name]
            else:
                path = out / f'{name}-{size}.xml'
                ET.ElementTree(GENERATORS[name](name, size)).write(path)
            yield name, size, path, args.steps or batch


def measure(args, out):
    libs = [args.base.resolve(), args.candidate.resolve()]
    for lib in libs:
        if not (lib / 'libmujoco.so').is_file():
            raise FileNotFoundError(lib / 'libmujoco.so')
    binary = out / 'rollout'
    subprocess.run(
        [
            os.getenv('CXX', 'c++'),
            '-std=c++17',
            '-O3',
            *(['-DmjUSESINGLE'] if args.single else []),
            '-I',
            ROOT / 'include',
            ROOT / 'research/rollout.cc',
            '-L',
            libs[0],
            '-lmujoco',
            '-o',
            binary,
        ],
        check=True,
    )
    envs = [dict(os.environ, LD_LIBRARY_PATH=str(lib)) for lib in libs]
    if args.cpu is not None:
        os.sched_setaffinity(0, {args.cpu})

    writer = csv.writer(sys.stdout, lineterminator='\n')
    writer.writerow(
        [
            'case',
            'size',
            'nv',
            'nu',
            'steps_per_batch',
            'trials',
            'trace_steps',
            'base_us',
            'candidate_us',
            'speedup',
            'base_min_us',
            'base_max_us',
            'candidate_min_us',
            'candidate_max_us',
            'sha256',
        ]
    )
    for name, size, path, steps in models(args, out):
        print(f'Checking {path.name}', file=sys.stderr, flush=True)
        checks = args.checks or max(8, steps)
        traces = [out / 'base.bin', out / 'candidate.bin']
        for env, dest in zip(envs, traces):
            with dest.open('wb') as stream:
                subprocess.run(
                    [binary, path, str(checks), 'trace', 'full'], env=env, stdout=stream, check=True
                )
        digest = compare(traces)

        samples = [[], []]
        for rep in range(args.trials):
            for i in (0, 1) if rep % 2 == 0 else (1, 0):
                line = subprocess.check_output(
                    [binary, path, str(steps), 'time'], env=envs[i], text=True
                )
                _, nv, nu, _, median, fastest, slowest = line.rsplit(maxsplit=6)
                samples[i].append((float(median), float(fastest), float(slowest)))
        a, b = [statistics.median(x[0] for x in trials) for trials in samples]
        if min(a, b) <= 0:
            raise ValueError(f'Batch below timer resolution for {path.name}. Increase --steps.')
        ranges = [
            value
            for trials in samples
            for value in (min(x[1] for x in trials), max(x[2] for x in trials))
        ]
        writer.writerow(
            [
                name,
                size,
                nv,
                nu,
                steps,
                args.trials,
                checks + 4,
                round(a, 6),
                round(b, 6),
                round(a / b, 4),
                *ranges,
                digest,
            ]
        )
        sys.stdout.flush()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base', type=Path, help='Directory with the baseline libmujoco.so')
    parser.add_argument('candidate', type=Path, help='Directory with the candidate libmujoco.so')
    parser.add_argument('--single', action='store_true', help='Both builds use mjUSESINGLE')
    parser.add_argument('--cpu', type=int, help='Pin to one logical processor')
    parser.add_argument(
        '--trials', type=int, default=2, help='Processes per build, nine batches each'
    )
    parser.add_argument('--case', choices=BATCH, action='append')
    parser.add_argument('--size', type=int, action='append')
    parser.add_argument('--model', type=Path, help='Run a custom MJCF in place of the suite')
    parser.add_argument('--steps', type=int, help='Override timed steps per batch')
    parser.add_argument(
        '--checks', type=int, help='Trace steps after warmup (default at least one batch)'
    )
    args = parser.parse_args()
    if args.model and (args.size or args.case):
        parser.error('--model is incompatible with --case and --size')
    if args.size and not any(
        set(args.size).intersection(BATCH[name]) for name in args.case or BATCH
    ):
        parser.error('No matching case and size')
    if any(n is not None and n < 1 for n in (args.trials, args.steps, args.checks)):
        parser.error('Trial and step counts must be positive')
    with tempfile.TemporaryDirectory() as tmp:
        measure(args, Path(tmp))
