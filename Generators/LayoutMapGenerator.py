"""
Shape of every part of the vehicle, from the CAD. Run it again each time the STEP file changes.

Run: python3 -m Generators.LayoutMapGenerator
"""
from spaceshot import LayoutGenerator

import CONFIGURATION as CONFIG


def generate():
    LayoutGenerator(CONFIG.STEP_FILE, CONFIG.LAYOUT_MAP, containers=CONFIG.CONTAINERS)
    print(f"Wrote {CONFIG.LAYOUT_MAP}")


if __name__ == "__main__":
    generate()
