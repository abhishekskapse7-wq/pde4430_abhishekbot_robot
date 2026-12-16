"""Launch the blue pickup, delivery and retreat using the assessment spawner and Nav2."""

from pathlib import Path
from runpy import run_path


def generate_launch_description():
    """Enable fork hardware without running the empty check or the smaller-object mission."""
    delivery = Path(__file__).with_name('pick_place.launch.py')
    return run_path(str(delivery))['make_trial'](blue=True, deliver_blue=True)
