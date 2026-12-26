"""A small rocket with a solid motor of three grains, which separates into two pieces."""

import numpy as np
import rocketpy
from fullflow import (
    State,
)
from spaceshot import (
    BurningGrain,
    Commodity,
)

from Draining import Draining


NAME                    = "Solid Rocket"
LAYOUT_MAP              = "Resources/SOLID_LAYOUT_MAP.h5"
UPPER_STAGE_LAYOUT_MAP  = "Resources/UPPER_STAGE_LAYOUT_MAP.h5"
BOOSTER_LAYOUT_MAP      = "Resources/BOOSTER_LAYOUT_MAP.h5"
BILL_OF_MATERIALS       = "Resources/SOLID_BILL_OF_MATERIALS.csv"

TIMES                   = [1.0, 2.0, 3.8, 10.0, 15.0, 25.0]     # when to compare [s]


# ---- Shape, Measured From the Nose Tip [m] ---- #
RADIUS                  = 0.0635
LENGTH                  = 2.4
NOSE_LENGTH             = 0.5
FIN_COUNT               = 4
FIN_ROOT                = 0.18
FIN_TIP                 = 0.08
FIN_SPAN                = 0.11
FIN_SWEEP               = 0.10


# ---- Thrust ---- #
THRUST_TIMES            = [0.0, 0.05, 1.0, 3.4, 3.8]            # [s]
THRUST_VALUES           = [0.0, 1900.0, 2100.0, 1700.0, 0.0]    # [N]
TOTAL_IMPULSE           = np.trapezoid(THRUST_VALUES, THRUST_TIMES)


# ---- Grains ---- #
GRAINS                  = ["Booster/Grain 1 Volume", "Booster/Grain 2 Volume", "Booster/Grain 3 Volume"]
GRAIN_DENSITY           = 1750.0        # [kg/m^3]
GRAIN_OUTER_RADIUS      = 0.038         # [m]
GRAIN_INNER_RADIUS      = 0.015
GRAIN_HEIGHT            = 0.180
GRAIN_GAP               = 0.005
GRAINS_CENTER           = -2.055        # from the nose tip

GRAIN_MASS              = GRAIN_DENSITY * np.pi * (GRAIN_OUTER_RADIUS**2 - GRAIN_INNER_RADIUS**2) * GRAIN_HEIGHT
EXHAUST_VELOCITY        = TOTAL_IMPULSE / (len(GRAINS) * GRAIN_MASS)


# ============================================================================
# RocketPy
# ============================================================================

def make_motor(thrust_factor=1.0):

    return rocketpy.SolidMotor(
        thrust_source=[[time, thrust_factor * thrust] for time, thrust in zip(THRUST_TIMES, THRUST_VALUES)],
        burn_time=THRUST_TIMES[-1],
        dry_mass=0.0,                       # it is in the layout
        dry_inertia=(0.0, 0.0, 0.0),
        center_of_dry_mass_position=0.0,
        nozzle_radius=1e-6,                 # the thrust leaves from a point in both
        nozzle_position=0.0,
        grain_number=len(GRAINS),
        grain_density=GRAIN_DENSITY,
        grain_outer_radius=GRAIN_OUTER_RADIUS,
        grain_initial_inner_radius=GRAIN_INNER_RADIUS,
        grain_initial_height=GRAIN_HEIGHT,
        grain_separation=GRAIN_GAP,
        grains_center_of_mass_position=GRAINS_CENTER + LENGTH,
    )


# ============================================================================
# SpaceShot
# ============================================================================

def make_propellant(network, layout, mass_flow):
    """The propellant as Commodities, for the mass flow out of the nozzle."""

    GRAIN_MASS_LEFT = State(GRAIN_MASS)
    Draining("Burning", network, mass=GRAIN_MASS_LEFT, mass_flow=mass_flow / len(GRAINS))

    commodities = []

    for number, path in enumerate(GRAINS, 1):

        grain = BurningGrain(
            f"Grain {number}",
            network,
            container=layout[path],
            mass=GRAIN_MASS_LEFT,
            initial_mass=GRAIN_MASS,
            axis=(1.0, 0.0, 0.0),
        )
        commodities.append(Commodity(f"Propellant {number}", network, motion=grain, container=layout[path]))

    return commodities
