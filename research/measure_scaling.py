"""Compare two ABI-compatible Linux builds on identical CPU simulation workloads."""

import argparse
import csv
import filecmp
import hashlib
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET

from run_rollouts import ROOT, replicate


def slider_cranks(count):
    """Replicate the complete linkage and its fixed sites in a grid."""
    model = ET.parse(ROOT / 'model/slider_crank/slider_crank.xml').getroot()
    if count > 1:
        world = model.find('worldbody')
        rows = ET.SubElement(world, 'replicate', count=str(count // 16), offset='0 1 0')
        replica = ET.SubElement(rows, 'replicate', count='16', offset='1 0 0')
        for item in list(world):
            if item.tag in ('body', 'site'):
                world.remove(item)
                replica.append(item)
        ET.SubElement(model, 'size', memory='128M' if count < 2048 else '1G')
    return ET.tostring(model, encoding='unicode')


def pads(count, slide, cone):
    """A grid of suction pads contacting a plane, free or attached to a shared carriage."""
    joint = '<joint type="slide" axis="0 0 1" damping=".1"/>' if slide else '<freejoint/>'
    bodies = ''.join(f"""
      <body name="pad{i}" pos="{i % 16 * .03} {i // 16 * .03} .0095">
        {joint}
        <geom size=".01" mass=".02" contype="1" conaffinity="2"/>
      </body>""" for i in range(count))
    if slide:
        bodies = f"""
          <body name="base">
            <freejoint/><inertial mass=".5" pos="0 0 .1" diaginertia=".01 .01 .01"/>
            {bodies}
          </body>"""
    actuators = ''.join(f'<adhesion body="pad{i}" gain="1" ctrlrange="0 1"/>'
                        for i in range(count))
    controls = ' '.join(['0.2'] * count)
    return f"""
    <mujoco>
      <size memory="256M"/>
      <option solver="CG" iterations="{50 if slide else 10}" jacobian="sparse"
              cone="{cone}" timestep=".001"/>
      <worldbody>
        <geom type="plane" size="1 1 .01" contype="2" conaffinity="1"/>
        {bodies}
      </worldbody>
      <actuator>{actuators}</actuator>
      <keyframe><key ctrl="{controls}"/></keyframe>
    </mujoco>"""


def sensors(count, kind):
    """One contact per free body and one or two matching sensors."""
    bodies = []
    probes = []
    for i in range(count):
        bodies.append(f"""
          <body name="b{i}" pos="{.03 * (i % 32)} {.03 * (i // 32)} .0095">
            <freejoint/><geom size=".01" name="g{i}" mass=".02" contype="1" conaffinity="2"/>
            <site name="s{i}" size=".013"/>
          </body>""")
        if kind != 'contact':
            probes.append(f'<touch site="s{i}"/>')
        if kind != 'touch':
            probes.append(f'<contact body1="b{i}" geom2="floor" data="found force torque pos"/>')
    return f"""
    <mujoco>
      <option solver="CG" jacobian="sparse" cone="elliptic" timestep=".001" iterations="10"/>
      <size memory="256M"/>
      <worldbody>
        <geom name="floor" type="plane" size="2 2 .01" contype="2" conaffinity="1"/>
        {''.join(bodies)}
      </worldbody>
      <sensor>{''.join(probes)}</sensor>
    </mujoco>"""


def collision(count, kind):
    """Exercise spatial separation, incompatible masks and valid floor contacts."""
    dx = .00001 if kind in ('layer', 'filter') else .04
    mask = ''
    if kind in ('layer', 'filter'):
        mask = 'contype="2" conaffinity="1"'
    if kind == 'disabled':
        mask = 'contype="0" conaffinity="0"'
    floor = '<geom type="plane" contype="1" conaffinity="2" size="2 2 .01"/>'
    return f"""
    <mujoco>
      <size memory="640M"/>
      <option jacobian="sparse" solver="CG"/>
      <worldbody>
        {floor if kind == 'layer' else ''}
        <replicate count="{count}" offset="{dx} 0 0">
          <body pos="0 0 .009"><freejoint/><geom size=".01" {mask}/></body>
        </replicate>
      </worldbody>
    </mujoco>"""


def targets(count, fixed):
    """Four moving targets can hit a layer whose members cannot hit one another."""
    joint = '' if fixed else '<freejoint/>'
    flags = '' if fixed else 'contype="2" conaffinity="1"'
    return f"""
    <mujoco>
      <size memory="512M"/>
      <option jacobian="sparse" solver="CG" iterations="5"/>
      <worldbody>
        <replicate count="{count}" offset=".00001 0 0">
          <body pos="0 0 .0095">{joint}<geom size=".01" mass=".02" {flags}/></body>
        </replicate>
        <replicate count="4" offset=".01 0 0">
          <body pos=".012 0 -.01045">
            <freejoint/><geom size=".01" mass=".02" contype="1" conaffinity="2"/>
          </body>
        </replicate>
      </worldbody>
    </mujoco>"""


def camera(n, kind):
    """A moving depth sensor scanning a grid, a stack of boxes or a single plane."""
    projection = 'orthographic' if kind == 'ortho' else 'perspective'
    fovy = 2 if kind == 'ortho' else 55
    fields = 'dist'
    resolution = '127 95'
    dx = 2 / n
    objects = f"""
      <geom type="plane" size="0 0 .1"/>
      <replicate count="{n}" offset="0 {dx} 0">
        <replicate count="{n}" offset="{dx} 0 0">
          <geom pos="{-1 + dx/2} {-1 + dx/2} .2" size="{dx * .37}"/>
        </replicate>
      </replicate>"""
    if kind == 'stack':
        objects = f"""<replicate count="{n}" offset="0 0 -.01">
          <geom type="box" size=".9 .9 .04"/></replicate>"""
    if kind == 'plane':
        objects = '<geom type="plane" size="0 0 .1"/>'
        resolution = {480: '640 480', 1080: '1920 1080'}[n]
        fields = 'dist normal depth'
    return f"""
    <mujoco>
      <size memory="256M"/>
      <option gravity="0 0 0"><flag contact="disable"/></option>
      <worldbody>
        {objects}
        <body pos="0 0 2">
          <joint type="slide" axis="1 0 0"/><geom size=".01"/>
          <camera name="depth" projection="{projection}" resolution="{resolution}" fovy="{fovy}"/>
        </body>
      </worldbody>
      <sensor><rangefinder camera="depth" data="{fields}"/></sensor>
      <keyframe><key qvel=".5"/></keyframe>
    </mujoco>"""


# Keys select which stage to measure in addition to complete steps. Each pair
# is the scene size and the number of steps per timed batch, fixed for both builds.
CASES = {
    'humanoid': ('', [(1, 2048)]),
    'cranks': ('transmission', [(1, 4096), (16, 1024), (128, 96), (512, 12),
                                (1024, 4), (2048, 2), (4096, 1)]),
    'arms': ('data', [(1, 8192), (128, 64), (512, 8), (1024, 4)]),
    'pads': ('data', [(1, 8192), (256, 128), (1024, 24), (2048, 12)]),
    'pads-64m': ('data', [(1, 8192), (1024, 24), (2048, 12), (3072, 8)]),
    'startup': ('startup', [(n, 1) for n in (1, 256, 1024, 2048, 4096, 8192)]),
    'pyramidal': ('data', [(256, 128), (2048, 12)]),
    'gripper': ('data', [(16, 1024), (256, 96), (1024, 16)]),
    'touch': ('', [(256, 128), (4096, 8)]),
    'contact': ('', [(256, 128), (4096, 8)]),
    'both': ('', [(1, 8192), (256, 128), (1024, 32), (4096, 8)]),
    'separate': ('collision', [(16, 1024), (4096, 16)]),
    'filter': ('collision', [(16, 1024), (1024, 32), (4096, 8)]),
    'layer': ('collision', [(16, 1024), (1024, 32), (4096, 8)]),
    'targets': ('collision', [(128, 128), (2048, 8), (4096, 4)]),
    'fixed': ('collision', [(128, 128), (2048, 8), (4096, 4)]),
    'disabled': ('collision', [(4096, 16), (12288, 4)]),
    'parse': ('parse', [(16, 0), (1024, 0), (8192, 0)]),
    'ortho': ('camera', [(4, 12), (16, 3), (32, 2), (64, 1)]),
    'persp': ('camera', [(4, 24), (16, 12), (32, 8), (64, 4)]),
    'stack': ('camera', [(32, 8), (256, 2), (1024, 2), (4096, 1)]),
    'plane': ('camera', [(480, 2), (1080, 1)]),
}


def scene(out, name, n):
    if name == 'humanoid':
        return ROOT / 'test/benchmark/testdata/humanoid.xml'
    if name == 'arms':
        return replicate(ROOT / 'test/engine/testdata/actuation/refsite.xml', out, n)
    if name == 'cranks':
        xml = slider_cranks(n)
    elif name == 'startup':
        xml = pads(n, False, 'elliptic').replace('memory="256M"', 'memory="1G"')
    elif name == 'pads-64m':
        xml = pads(n, False, 'elliptic').replace('memory="256M"', 'memory="64M"')
    elif name in ('pads', 'gripper', 'pyramidal'):
        xml = pads(n, name == 'gripper', 'pyramidal' if name == 'pyramidal' else 'elliptic')
    elif name in ('touch', 'contact', 'both'):
        xml = sensors(n, name)
    elif name in ('targets', 'fixed'):
        xml = targets(n, name == 'fixed')
    elif CASES[name][0] == 'camera':
        xml = camera(n, name)
    else:
        xml = collision(n, 'separate' if name == 'parse' else name)
    path = out / f'{name}-{n}.xml'
    path.write_text(xml)
    return path


def compile_drivers(out, lib, single):
    for name in ('rollout', 'data_bench'):
        subprocess.run([os.getenv('CXX', 'c++'), '-std=c++17', '-O3',
                        *(['-DmjUSESINGLE'] if single else []),
                        '-I', ROOT / 'include', ROOT / 'research' / f'{name}.cc',
                        '-L', lib, '-lmujoco', '-o', out / name], check=True)


def measure(args, out):
    libs = [args.base.resolve(), args.candidate.resolve()]
    for lib in libs:
        if not (lib / 'libmujoco.so').is_file():
            raise FileNotFoundError(lib / 'libmujoco.so')
    compile_drivers(out, libs[0], args.single)
    if args.cpu is not None:
        os.sched_setaffinity(0, {args.cpu})
    writer = csv.writer(sys.stdout, lineterminator='\n')
    writer.writerow(['case', 'size', 'batch', 'trace_steps', 'metric', 'base', 'candidate',
                     'ratio', 'trace_sha256'])
    for name, (mode, sizes) in CASES.items():
        if args.case and name not in args.case:
            continue
        for n, steps in sizes:
            if args.size and n not in args.size:
                continue
            print(f'Checking {name} {n}', file=sys.stderr, flush=True)
            model = scene(out, name, n)
            checks = min(32, max(1, steps))
            key = ['key0'] if name in ('pads', 'pads-64m', 'pyramidal', 'gripper') or mode == 'camera' else []
            if mode == 'startup':
                key = ['ctrl0']
            traces = [out / 'base.bin', out / 'candidate.bin']
            measurements = []
            for lib, trace in zip(libs, traces):
                env = dict(os.environ, LD_LIBRARY_PATH=str(lib))
                command = ([out / 'rollout', model, str(checks), 'trace', *key] if steps else
                           [out / 'data_bench', model, 'mjb'])
                with trace.open('wb') as f:
                    subprocess.run(command, env=env, stdout=f, check=True)
                values = {}
                if not args.check_only:
                    if steps and mode != 'startup':
                        output = subprocess.check_output(
                            [out / 'rollout', model, str(steps), 'time', *key], env=env, text=True)
                        for k, v in zip(('step_us', 'min_us', 'max_us'), output.split()[-3:]):
                            values[k] = v
                    if mode:
                        output = subprocess.check_output(
                            [out / 'data_bench', model, mode], env=env, text=True)
                        values.update(item.split('=') for item in output.split())
                measurements.append(values)

            if not filecmp.cmp(*traces, shallow=False):
                raise ValueError(f'Different traces for {name} {n}')
            with traces[0].open('rb') as f:
                digest = hashlib.file_digest(f, 'sha256').hexdigest()
            for trace in traces:
                trace.unlink()
            a, b = measurements
            for k in a or ['checked']:
                x, y = a.get(k, 1), b.get(k, 1)
                ratio = round(float(x) / float(y), 5) if float(y) else ''
                writer.writerow([name, n, steps, checks + 4 if steps else 0,
                                 k, x, y, ratio, digest if k in ('step_us', 'parse_ms', 'startup_us', 'checked') else ''])
            sys.stdout.flush()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('base', type=Path, help='Directory containing the baseline libmujoco.so')
    parser.add_argument('candidate', type=Path, help='Directory containing the candidate libmujoco.so')
    parser.add_argument('--single', action='store_true', help='Both builds use mjUSESINGLE')
    parser.add_argument('--cpu', type=int, help='Pin the benchmark to one logical processor')
    parser.add_argument('--case', choices=CASES, action='append')
    parser.add_argument('--size', type=int, action='append')
    parser.add_argument('--check-only', action='store_true', help='Compare traces without timing')
    with tempfile.TemporaryDirectory() as tmp:
        measure(parser.parse_args(), Path(tmp))
