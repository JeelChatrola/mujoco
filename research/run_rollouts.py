"""Run the site actuator comparison on Linux from a MuJoCo checkout."""

import argparse
import csv
import filecmp
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[1]
# Identical batch length for both revisions. Long batches for the faster cases
# keep the precision of the process CPU timer well below the measured interval.
SITES = {1: 65536, 16: 8192, 128: 512, 512: 32, 1024: 12, 2048: 4, 4096: 2}
CF2 = {1: 16384, 16: 1024, 128: 128, 512: 16, 1024: 4}
ARMS = {1: 8192, 16: 512, 128: 64, 512: 8, 1024: 4}


def replicate(source, out, n):
    tree = ET.parse(source)
    root = tree.getroot()
    if source.stem == 'refsite':
        # Use the same three translational servos and replace the three
        # independent rotation servos with a single orientation servo.
        actuators = root.find('actuator')
        for servo in actuators.findall("position[@class='rotation']"):
            actuators.remove(servo)
        ET.SubElement(actuators, 'orientation', name='rot', site='end_effector',
                      refsite='reference', kp='.5', dampratio='1')
    if n > 1:
        world = root.find('worldbody')
        body = world.find('body')
        world.remove(body)
        gap = 0.3 if source.stem == 'cf2' else 1.5
        rows = ET.SubElement(world, 'replicate', count=str(n // 16), offset=f'0 {gap} 0')
        cols = ET.SubElement(rows, 'replicate', count='16', offset=f'{gap} 0 0')
        if source.stem == 'refsite':
            reference = world.find("site[@name='reference']")
            world.remove(reference)
            cols.append(reference)
        cols.append(body)
        # The single-robot hover key has the wrong dimensions after replication.
        key = root.find('keyframe')
        if key is not None:
            root.remove(key)
        if n >= 1024:
            ET.SubElement(root, 'size', memory='192M')
    path = out / f'{source.stem}-{n}.xml'
    tree.write(path)
    return path


def compare(args, out):
    libs = [args.base.resolve(), args.candidate.resolve()]
    for lib in libs:
        if not (lib / 'libmujoco.so').is_file():
            raise FileNotFoundError(lib / 'libmujoco.so')
    models = []
    if args.crazyflie:
        folder = args.crazyflie.resolve()
        (out / 'assets').symlink_to(folder / 'assets', target_is_directory=True)
        models.append((folder / 'cf2.xml', CF2))
    actuation = ROOT / 'test/engine/testdata/actuation'
    models.extend([(actuation / 'refsite.xml', ARMS), (actuation / 'sites.xml', SITES)])

    binary = out / 'rollout'
    flags = ['-DmjUSESINGLE'] if args.single else []
    subprocess.run([os.getenv('CXX', 'c++'), '-O3', '-std=c++17', *flags,
                    '-I', ROOT / 'include', ROOT / 'research/rollout.cc',
                    '-L', libs[0], '-lmujoco', '-o', binary], check=True)
    if args.cpu is not None:
        os.sched_setaffinity(0, {args.cpu})

    writer = csv.writer(sys.stdout, lineterminator='\n')
    writer.writerow(['model', 'copies', 'nv', 'controls', 'steps_per_batch',
                     'base_us', 'candidate_us', 'speedup', 'trace_steps',
                     'base_min_us', 'base_max_us', 'candidate_min_us', 'candidate_max_us'])
    for source, batches in models:
        if args.model and source.stem != args.model:
            continue
        for n, steps in batches.items():
            if n > args.max_copies:
                continue
            model = replicate(source, out, n)
            traces = [out / 'base.bin', out / 'candidate.bin']
            check_steps = {1024: 32, 2048: 16, 4096: 8}.get(n, 128)
            times, ranges = [], []
            for lib, trace in zip(libs, traces):
                env = dict(os.environ, LD_LIBRARY_PATH=str(lib))
                if args.check:
                    with trace.open('wb') as stream:
                        subprocess.run([binary, model, str(check_steps), 'trace'],
                                       env=env, stdout=stream, check=True)
                line = subprocess.check_output([binary, model, str(steps), 'time'],
                                               env=env, text=True)
                _, nv, nu, _, median, fastest, slowest = line.rsplit(maxsplit=6)
                times.append(float(median))
                ranges.extend([fastest, slowest])
                if int(nv) != (9 if source.stem == 'refsite' else 6) * n:
                    raise ValueError(f'Unexpected DOF count in {model.name}')
                if int(nu) != (6 if source.stem == 'refsite' else 4) * n:
                    raise ValueError(f'Unexpected control count in {model.name}')
            if args.check:
                # compare the complete binary streams, including the four warmup steps
                if not filecmp.cmp(*traces, shallow=False):
                    raise RuntimeError(f'Outputs differ for {model.name}')
            writer.writerow([source.stem, n, nv, nu, steps, *times,
                             f'{times[0] / times[1]:.2f}',
                             check_steps + 4 if args.check else '', *ranges])
            sys.stdout.flush()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base', type=Path, help='directory containing upstream libmujoco.so')
    parser.add_argument('candidate', type=Path, help='directory containing patched libmujoco.so')
    parser.add_argument('--crazyflie', type=Path, help='directory containing cf2.xml and assets/')
    parser.add_argument('--cpu', type=int, help='pin the runs to one logical CPU')
    parser.add_argument('--single', action='store_true', help='both libraries use mjUSESINGLE')
    parser.add_argument('--check', action='store_true', help='compare per-step outputs as well')
    parser.add_argument('--max-copies', type=int, default=4096)
    parser.add_argument('--model', choices=('sites', 'refsite', 'cf2'), help='run only this model')
    args = parser.parse_args()
    if args.model == 'cf2' and not args.crazyflie:
        parser.error('--model cf2 requires --crazyflie')
    with tempfile.TemporaryDirectory() as tmp:
        compare(args, Path(tmp))
