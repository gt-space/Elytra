import numpy as np
from fullflow import (
    Component,
    Network,
    State,
    StateArray,
)
from spaceshot import Inertia

import CONFIGURATION as CONFIG
from Vehicle import (
    Vehicle,
    VehicleLayout,
    COPV_CONTAINER,
    OX_TANK_CONTAINER,
    FUEL_TANK_CONTAINER,
    COPV_GAS_MASS,
    OX_TANK_ULLAGE_MASS,
    FUEL_TANK_ULLAGE_MASS,
    OX_TANK_LIQUID_DENSITY,
    FUEL_TANK_LIQUID_DENSITY,
    OX_TANK_LIQUID_VOLUME,
    FUEL_TANK_LIQUID_VOLUME,
    LIQUID_SETTLING_DIRECTION_BODY,
    OX_TANK_DEPTH,
    FUEL_TANK_DEPTH,
    GUIDE_MASSES,
    GUIDE_POP_TIMES,
    GUIDE_POP_DURATION,
    WET_MASS,
    CG_DRY_BODY,
    CG_WET_BODY,
    INERTIA_ABOUT_WET_CG,
    FIRST_MOMENT_BODY,
    INERTIA_ABOUT_DRY_CG,
)


# ---- Where the Liquid Is ---- #
class FluidDistribution(Component):
    """Which part of a tank the liquid is in, when it rests flat at one end of it.

    The tables are from add_up_slices, which adds up the tank once from the end that the liquid settles
    at. During a run, this only looks up how far the liquid reaches.

    The liquid fills its part of the tank evenly, and the gas fills the rest. The depth is from the
    surface to the lowest point of the tank."""

    def __init__(
        self,
        name: str,
        network: Network,
        volumes: State,
        first_moments: State,
        inertias: State,
        depths: State,
        liquid_volume: State,
        liquid_center_of_gravity: StateArray[3] = None,
        liquid_inertia_per_mass: StateArray[3, 3] = None,
        ullage_center_of_gravity: StateArray[3] = None,
        ullage_inertia_per_mass: StateArray[3, 3] = None,
        depth: State = None,
    ):
        self.setup()

    @property
    def ignored_export_attributes(self):
        return {"volumes", "first_moments", "inertias", "depths"}

    def evaluate_states(self):

        volume = self.liquid_volume.value
        volumes = self.volumes.value
        first_moments = self.first_moments.value
        inertias = self.inertias.value
        depths = self.depths.value

        if not -1e-12 <= volume <= volumes[-1] * (1.0 + 1e-9):
            raise ValueError(f"{self.name}: {volume:.6g} m^3 of liquid does not fit in {volumes[-1]:.6g} m^3")

        i = max(1, min(np.searchsorted(volumes, volume), len(volumes) - 1))
        fraction = (volume - volumes[i - 1]) / (volumes[i] - volumes[i - 1])

        first_moment = first_moments[i - 1] + fraction * (first_moments[i] - first_moments[i - 1])
        inertia = inertias[i - 1] + fraction * (inertias[i] - inertias[i - 1])

        self.liquid_center_of_gravity.value, self.liquid_inertia_per_mass.value = spread_evenly(
            volume, first_moment, inertia
        )
        self.ullage_center_of_gravity.value, self.ullage_inertia_per_mass.value = spread_evenly(
            volumes[-1] - volume, first_moments[-1] - first_moment, inertias[-1] - inertia
        )
        self.depth.value = depths[i - 1] + fraction * (depths[i] - depths[i - 1])


def add_up_slices(container, settling_direction=LIQUID_SETTLING_DIRECTION_BODY):
    """Volume, first moment, inertia and depth of the liquid when it fills 0, 1, 2, ... slices of a tank."""

    position = container.elements.value
    volume = container.element_volume.value
    inertia_per_mass = container.element_inertia_per_mass.value
    direction = settling_direction.value / np.linalg.norm(settling_direction.value)

    squared = (position * position).sum(axis=1)[:, None, None] * np.eye(3)
    first_moment = volume[:, None] * position
    inertia = volume[:, None, None] * (inertia_per_mass + squared - position[:, :, None] * position[:, None, :])

    # Elements at the same height are one slice, and the lowest comes first
    height = -position @ direction
    order = np.argsort(height, kind="stable")
    height = height[order]
    starts = np.r_[0, np.flatnonzero(np.diff(height) > 1e-9 * np.ptp(height)) + 1]

    def total(values):
        slices = np.add.reduceat(values[order], starts, axis=0)
        return np.concatenate((np.zeros_like(slices[:1]), np.cumsum(slices, axis=0)))

    # The surface is halfway to the next slice
    middle = height[starts]
    surface = np.r_[1.5 * middle[0] - 0.5 * middle[1], 0.5 * (middle[1:] + middle[:-1]), 1.5 * middle[-1] - 0.5 * middle[-2]]

    return {
        "volumes": total(volume),
        "first_moments": total(first_moment),
        "inertias": total(inertia),
        "depths": surface - surface[0],
    }


def spread_evenly(volume, first_moment, inertia):
    """Center of gravity and inertia of each kilogram of a fluid, from the volume that it fills.

    The first moment and inertia of the volume are about the body origin. The inertia of the fluid is
    about its own center of gravity."""

    if volume <= 0.0:
        return np.zeros(3), np.zeros((3, 3))

    c = first_moment / volume

    return c, inertia / volume - (c @ c * np.eye(3) - np.outer(c, c))


# ---- Oxidizer Tank ---- #
OxDistribution = FluidDistribution(
    "Ox Fluid Distribution",
    Vehicle,
    **add_up_slices(OX_TANK_CONTAINER),
    liquid_volume=OX_TANK_LIQUID_VOLUME,
    depth=OX_TANK_DEPTH,
)


# ---- Fuel Tank ---- #
FuelDistribution = FluidDistribution(
    "Fuel Fluid Distribution",
    Vehicle,
    **add_up_slices(FUEL_TANK_CONTAINER),
    liquid_volume=FUEL_TANK_LIQUID_VOLUME,
    depth=FUEL_TANK_DEPTH,
)


# ---- COPV ---- #
# It only has gas, so it is all ullage
COPVDistribution = FluidDistribution(
    "COPV Fluid Distribution",
    Vehicle,
    **add_up_slices(COPV_CONTAINER),
    liquid_volume=0.0,
)


# ---- Everything That Has Mass ---- #
# Mass, center of gravity, and inertia of each kilogram. Liquid mass is density times volume here.
# Reading it from the tank Volumes would link it to their flow rates, which depend on acceleration,
# and make a loop that has to be repeated until it settles.
MASSES = [
    VehicleLayout,
    (
        COPV_GAS_MASS,
        COPVDistribution.ullage_center_of_gravity,
        COPVDistribution.ullage_inertia_per_mass,
    ),
    (
        OX_TANK_LIQUID_DENSITY * OX_TANK_LIQUID_VOLUME,
        OxDistribution.liquid_center_of_gravity,
        OxDistribution.liquid_inertia_per_mass,
    ),
    (
        OX_TANK_ULLAGE_MASS,
        OxDistribution.ullage_center_of_gravity,
        OxDistribution.ullage_inertia_per_mass,
    ),
    (
        FUEL_TANK_LIQUID_DENSITY * FUEL_TANK_LIQUID_VOLUME,
        FuelDistribution.liquid_center_of_gravity,
        FuelDistribution.liquid_inertia_per_mass,
    ),
    (
        FUEL_TANK_ULLAGE_MASS,
        FuelDistribution.ullage_center_of_gravity,
        FuelDistribution.ullage_inertia_per_mass,
    ),
]


# ---- Rail Guides, Until They Pop Off ---- #
for guide, position in enumerate(CONFIG.RAIL_GUIDES):
    gone = ((Vehicle.time - GUIDE_POP_TIMES[guide]) / GUIDE_POP_DURATION).clip(0.0, 1.0)
    MASSES.append((GUIDE_MASSES[guide] * (1.0 - gone), position))


# ---- Vehicle Mass Properties ---- #
VehicleInertia = Inertia(
    f"{CONFIG.NAME} Inertia",
    Vehicle,
    masses=MASSES,
    reference_point=CG_DRY_BODY,
    mass=WET_MASS,
    center_of_gravity=CG_WET_BODY,
    inertia=INERTIA_ABOUT_WET_CG,
    first_moment=FIRST_MOMENT_BODY,
    inertia_about_reference=INERTIA_ABOUT_DRY_CG,
)
