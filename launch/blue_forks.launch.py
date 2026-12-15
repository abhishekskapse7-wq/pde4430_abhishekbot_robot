"""Exercise the optional fork slides on the empty start pad. No base motion."""

from pathlib import Path
from runpy import run_path


def generate_launch_description():
    """Share arena startup and enable the separate fork check."""
    arena = Path(__file__).with_name('teleop_demo.launch.py')
    return run_path(str(arena))['make_arena'](fork_test=True)
