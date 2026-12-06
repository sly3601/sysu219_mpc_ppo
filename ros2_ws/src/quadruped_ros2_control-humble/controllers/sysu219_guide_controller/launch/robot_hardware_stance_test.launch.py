"""Explicit hardware entry for the diagonal stance test."""

from pathlib import Path
import runpy


def generate_launch_description():
    hardware = runpy.run_path(str(Path(__file__).resolve().with_name('robot_hardware.launch.py')))
    return hardware['make_launch_description'](suspended_stance_test=True)
