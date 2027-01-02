from fullflow import MonteCarlo
from spaceshot import ProgressBar

import CONFIGURATION as CONFIG
from Flight import Solver
from Vehicle import (
    Vehicle,
    ETA_CSTAR,
    ETA_CF,
    ATMOSPHERE_REALIZATION,
    WIND_REALIZATION,
)


# ---- What to Change ---- #
# Name: (State, method, NumPy distribution, parameters...)
PERTURBATIONS = {
    "ETA_CSTAR": (ETA_CSTAR, "offset", "uniform", -0.01, 0.01),
    "ETA_CF":    (ETA_CF,    "offset", "uniform", -0.01, 0.01),
    "ATMOSPHERE": (ATMOSPHERE_REALIZATION, "choice", [f"atmosphere_{i:04d}" for i in range(1, 101)]),
    "WIND": (WIND_REALIZATION, "choice", [f"wind_{i:04d}" for i in range(1, 501)]),
}


def fly():

    Solver.initialize()

    return Solver.solve(
        dt=CONFIG.DT,
        t_final=CONFIG.T_FINAL,
        adaptive=CONFIG.ADAPTIVE,
        history="minimal",
        store={
            "Altitude [km]": "max",
            "Downrange [km]": "max",
            "Static Margin [cal]": "trace",
        },
    )


if __name__ == "__main__":

    with ProgressBar(CONFIG.MONTE_CARLO_FILENAME, CONFIG.MONTE_CARLO_SAMPLES):
        Dispersion = MonteCarlo(
            Vehicle,
            PERTURBATIONS,
            run=fly,
            samples=CONFIG.MONTE_CARLO_SAMPLES,
            seed=CONFIG.MONTE_CARLO_SEED,
            workers=CONFIG.MONTE_CARLO_WORKERS,
            filename=CONFIG.MONTE_CARLO_FILENAME,
        )

    print(Dispersion)
