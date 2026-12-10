# Copyright 2026 Olmer Garcia-Bedoya
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.

import argparse
import time
from pathlib import Path

import mujoco
import mujoco.viewer
from ament_index_python.packages import get_package_share_directory


def default_scene() -> Path:
    package_dir = Path(get_package_share_directory('lesson_urdf'))
    return package_dir / 'mujoco' / 'scenes' / 'arm_scene.xml'


def parse_arguments():
    parser = argparse.ArgumentParser(
        description='Run the planar arm in MuJoCo.'
    )
    parser.add_argument('--model', type=Path, default=default_scene())
    parser.add_argument(
        '--headless',
        action='store_true',
        help='Run without the MuJoCo viewer.',
    )
    parser.add_argument(
        '--duration',
        type=float,
        default=0.0,
        help='Simulation duration in seconds; zero runs until closed.',
    )
    return parser.parse_args()


def run_simulation(model_path: Path, headless: bool, duration: float) -> None:
    model = mujoco.MjModel.from_xml_path(str(model_path.resolve()))
    data = mujoco.MjData(model)
    started_at = time.monotonic()

    if headless:
        while duration <= 0.0 or time.monotonic() - started_at < duration:
            mujoco.mj_step(model, data)
        return

    with mujoco.viewer.launch_passive(model, data) as viewer:
        while viewer.is_running():
            if duration > 0.0 and time.monotonic() - started_at >= duration:
                break

            step_started = time.monotonic()
            mujoco.mj_step(model, data)
            viewer.sync()
            remaining = model.opt.timestep - (
                time.monotonic() - step_started
            )
            if remaining > 0.0:
                time.sleep(remaining)


def main() -> None:
    arguments = parse_arguments()
    if not arguments.model.is_file():
        raise SystemExit(f'MJCF model not found: {arguments.model}')
    if arguments.duration < 0.0:
        raise SystemExit('--duration must be zero or positive')
    run_simulation(arguments.model, arguments.headless, arguments.duration)


if __name__ == '__main__':
    main()
