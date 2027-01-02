from fullflow import (
    Transient,
)
from spaceshot import Timer

import CONFIGURATION as CONFIG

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
        adaptive=CONFIG.ADAPTIVE,
        filename=filename,
        verbose=CONFIG.VERBOSE,
        statistics=CONFIG.STATISTICS,
        history="tracked",
    )


if __name__ == "__main__":

    with Timer():
        initialize()
        fly()
