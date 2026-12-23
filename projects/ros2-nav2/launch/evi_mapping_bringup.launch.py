"""Compatibility entry point. Use start_mapping_app.sh for device checks."""
from pathlib import Path
import runpy


def generate_launch_description():
    shared = runpy.run_path(str(Path(__file__).with_name("guarded.launch.py")))
    return shared["generate_launch_description"](mapping=True)
