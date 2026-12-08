#!/usr/bin/env python3
"""
Measure open-loop body motion in the current models.

Standalone, no install needed: `python3 -m lekiwi_mujoco.benchmark_mujoco --output /tmp/out.json`,
run from this package's root dir (-m puts the cwd on sys.path). After `pip install -e .`
(or a colcon build), the same tool is also `benchmark_mujoco` on PATH / `ros2 run lekiwi_mujoco
benchmark_mujoco`.
"""

import argparse
import json
from pathlib import Path
from tempfile import TemporaryDirectory

from lekiwi_mujoco.build_mujoco_models import build
from lekiwi_mujoco.simulation import Simulation
import mujoco
import numpy as np


def benchmark(directory):
    rows = []
    commands = [
        ('forward', [0.15, 0, 0]),
        ('reverse', [-0.15, 0, 0]),
        ('left', [0, 0.15, 0]),
        ('right', [0, -0.15, 0]),
        ('ccw', [0, 0, 0.5]),
        ('cw', [0, 0, -0.5]),
    ]
    runtime = Simulation(mujoco.MjModel.from_xml_path(str(directory / 'lekiwi_base.xml')))
    for motion, command in commands:
        runtime.reset()
        start = runtime.pose()
        runtime.command(command)
        runtime.step(round(2 / runtime.model.opt.timestep))
        measured = runtime.pose() - start
        rows.append(
            {
                'motion': motion,
                'command': command,
                'seconds': 2,
                'expected_delta': (np.array(command) * 2).tolist(),
                'measured_delta': measured.tolist(),
                'total_mass_kg': float(runtime.model.body_mass.sum()),
                'max_abs_roll_pitch_qvel': float(np.max(np.abs(runtime.data.qvel[3:5]))),
            }
        )
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--control-package', type=Path)
    parser.add_argument('--description-package', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    with TemporaryDirectory(prefix='lekiwi_benchmark_') as directory:
        build(
            Path(directory) / 'lekiwi_base.xml',
            absolute=True,
            control_dir=args.control_package,
            description_dir=args.description_package,
        )
        result = {'updated': benchmark(Path(directory))}
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, indent=2))
    print(args.output)


if __name__ == '__main__':
    main()
