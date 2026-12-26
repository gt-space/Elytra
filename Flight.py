from fullflow import (
    Transient,
)

import CONFIGURATION as CONFIG

if __name__ == "__main__" and CONFIG.READ_STEP_FILE:
    from spaceshot import LayoutGenerator

    LayoutGenerator(CONFIG.STEP_FILE, CONFIG.LAYOUT_MAP, containers=CONFIG.CONTAINERS)

from Vehicle import Vehicle

import Environment
import Aerodynamics
import Commodities
import Dynamics
import Pressurization
import Tanks
import Engine
import Controls
import Sequences


Solver = Transient(Vehicle)


def initialize():

    return Solver.initialize(
        verbose=CONFIG.VERBOSE,
        statistics=CONFIG.STATISTICS,
    )


def fly(filename=CONFIG.FILENAME):

    return Solver.solve(
        dt=CONFIG.DT,
        t_final=CONFIG.T_FINAL,
        accuracy=CONFIG.ACCURACY,
        filename=filename,
        verbose=CONFIG.VERBOSE,
        statistics=CONFIG.STATISTICS,
        history="tracked",
    )


if __name__ == "__main__":

    initialize()
    fly()
