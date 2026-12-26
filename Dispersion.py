from spaceshot import MonteCarlo

import CONFIGURATION as CONFIG
from Flight import Solver
from Vehicle import (
    Vehicle,
    ETA_CSTAR,
    ETA_CF,
    AVIONICS_UNMODELED_MASS,
)


# ---- What to Change ---- #
# Name: (State, method, NumPy distribution, parameters...)
PERTURBATIONS = {
    "ETA_CSTAR": (ETA_CSTAR, "offset", "uniform", -0.01, 0.01),
    "ETA_CF":    (ETA_CF,    "offset", "uniform", -0.01, 0.01),
    "Avionics Unmodeled Mass": (AVIONICS_UNMODELED_MASS, "factor", "normal", 1.0, 0.25),
}


def fly():

    Solver.initialize(verbose=False, statistics=False)

    return Solver.solve(
        dt=CONFIG.DT,
        t_final=CONFIG.T_FINAL,
        accuracy=CONFIG.ACCURACY,
        verbose=False,
        statistics=False,
        history="minimal",
        store={
            "Altitude [km]": "max",
            "Downrange [km]": "max",
            "Static Margin [cal]": "trace",
        },
    )


if __name__ == "__main__":

    Dispersion = MonteCarlo(
        Vehicle,
        PERTURBATIONS,
        fly,
        samples=CONFIG.MONTE_CARLO_SAMPLES,
        seed=CONFIG.MONTE_CARLO_SEED,
        workers=CONFIG.MONTE_CARLO_WORKERS,
        filename=CONFIG.MONTE_CARLO_FILENAME,
    )

    for name, values in Dispersion.outputs.items():
        print(f"{name:20s} nominal {values[0]:.4g}, mean {values[1:].mean():.4g}, spread {values[1:].std():.4g}")
