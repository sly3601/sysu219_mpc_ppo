"""Gazebo diagonal stance test with an overhead tilt stop."""

from pathlib import Path
import runpy


def generate_launch_description():
    gazebo = runpy.run_path(str(Path(__file__).resolve().with_name('gazebo.launch.py')))
    return gazebo['make_launch_description'](suspended_stance_test=True)
