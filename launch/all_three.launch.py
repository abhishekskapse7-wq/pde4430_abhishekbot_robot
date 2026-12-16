"""Run the jaw and fork missions in one arena, with one navigation client."""

from pathlib import Path
from runpy import run_path


def generate_launch_description():
    """Only this launch reserves the rear of the bay for the two smaller loads."""
    trial = run_path(str(Path(__file__).with_name('pick_place.launch.py')))
    return trial['make_trial'](blue=True, deliver_blue=True, all_three=True)
