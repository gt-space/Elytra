import numpy as np
from fullflow import (
    Component,
    Network,
    State,
    StateArray,
)
from spaceshot import Commodity, Inertia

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

    The slices of the tank are added up once, from the end that the liquid settles at. During a run,
    this only looks up how far the liquid reaches. The direction it settles in is read once.

    The liquid fills its part of the tank evenly, and the gas fills the rest. The depth is from the
    surface to the lowest point of the tank."""

    def __init__(
        self,
        name: str,
        network: Network,
        container: Component,
        liquid_volume: State,
        settling_direction: StateArray[3],
        liquid_center_of_gravity: StateArray[3] = None,
        liquid_inertia_per_mass: StateArray[3, 3] = None,
        ullage_center_of_gravity: StateArray[3] = None,
        ullage_inertia_per_mass: StateArray[3, 3] = None,
        depth: State = None,
    ):
        self.setup()

        self.volumes, self.first_moments, self.inertias, self.depths = add_up_slices(
            container.elements.value,
            container.element_volume.value,
            container.element_inertia_per_mass.value,
            settling_direction.value / np.linalg.norm(settling_direction.value),
        )

    @property
    def ignored_export_attributes(self):
        return {"volumes", "first_moments", "inertias", "depths"}

    def evaluate_states(self):

        volume = self.liquid_volume.value

        if not -1e-12 <= volume <= self.volumes[-1] * (1.0 + 1e-9):
            raise ValueError(f"{self.name}: {volume:.6g} m^3 of liquid does not fit in {self.volumes[-1]:.6g} m^3")

        i = max(1, min(np.searchsorted(self.volumes, volume), len(self.volumes) - 1))
        fraction = (volume - self.volumes[i - 1]) / (self.volumes[i] - self.volumes[i - 1])

        first_moment = self.first_moments[i - 1] + fraction * (self.first_moments[i] - self.first_moments[i - 1])
        inertia = self.inertias[i - 1] + fraction * (self.inertias[i] - self.inertias[i - 1])

        self.liquid_center_of_gravity.value, self.liquid_inertia_per_mass.value = spread_evenly(
            volume, first_moment, inertia
        )
        self.ullage_center_of_gravity.value, self.ullage_inertia_per_mass.value = spread_evenly(
            self.volumes[-1] - volume, self.first_moments[-1] - first_moment, self.inertias[-1] - inertia
        )
        self.depth.value = self.depths[i - 1] + fraction * (self.depths[i] - self.depths[i - 1])


def add_up_slices(position, volume, inertia_per_mass, direction):
    """Volume, first moment, inertia and depth of the liquid when it fills 0, 1, 2, ... slices of a tank."""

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

    return total(volume), total(first_moment), total(inertia), surface - surface[0]


def spread_evenly(volume, first_moment, inertia):
    """Center of gravity and inertia of each kilogram of a fluid, from the volume that it fills.

    The first moment and inertia of the volume are about the body origin. The inertia of the fluid is
    about its own center of gravity."""

    if volume <= 0.0:
        return np.zeros(3), np.zeros((3, 3))

    c = first_moment / volume

    return c, inertia / volume - (c @ c * np.eye(3) - np.outer(c, c))


# ---- Oxidizer Tank ---- #
# Liquid mass is density times volume here. Reading it from the tank Volumes would link it to their
# flow rates, which depend on acceleration, and make a loop that has to be repeated until it settles.
OxDistribution = FluidDistribution(
    "Ox Fluid Distribution",
    Vehicle,
    container=OX_TANK_CONTAINER,
    liquid_volume=OX_TANK_LIQUID_VOLUME,
    settling_direction=LIQUID_SETTLING_DIRECTION_BODY,
    depth=OX_TANK_DEPTH,
)

OxPropellant = Commodity(
    "Ox Propellant",
    Vehicle,
    mass=OX_TANK_LIQUID_DENSITY * OX_TANK_LIQUID_VOLUME,
    center_of_gravity=OxDistribution.liquid_center_of_gravity,
    inertia_per_mass=OxDistribution.liquid_inertia_per_mass,
)

OxPressurant = Commodity(
    "Ox Pressurant",
    Vehicle,
    mass=OX_TANK_ULLAGE_MASS,
    center_of_gravity=OxDistribution.ullage_center_of_gravity,
    inertia_per_mass=OxDistribution.ullage_inertia_per_mass,
)


# ---- Fuel Tank ---- #
FuelDistribution = FluidDistribution(
    "Fuel Fluid Distribution",
    Vehicle,
    container=FUEL_TANK_CONTAINER,
    liquid_volume=FUEL_TANK_LIQUID_VOLUME,
    settling_direction=LIQUID_SETTLING_DIRECTION_BODY,
    depth=FUEL_TANK_DEPTH,
)

FuelPropellant = Commodity(
    "Fuel Propellant",
    Vehicle,
    mass=FUEL_TANK_LIQUID_DENSITY * FUEL_TANK_LIQUID_VOLUME,
    center_of_gravity=FuelDistribution.liquid_center_of_gravity,
    inertia_per_mass=FuelDistribution.liquid_inertia_per_mass,
)

FuelPressurant = Commodity(
    "Fuel Pressurant",
    Vehicle,
    mass=FUEL_TANK_ULLAGE_MASS,
    center_of_gravity=FuelDistribution.ullage_center_of_gravity,
    inertia_per_mass=FuelDistribution.ullage_inertia_per_mass,
)


# ---- COPV ---- #
# It only has gas, so it is all ullage
COPVDistribution = FluidDistribution(
    "COPV Fluid Distribution",
    Vehicle,
    container=COPV_CONTAINER,
    liquid_volume=0.0,
    settling_direction=LIQUID_SETTLING_DIRECTION_BODY,
)

COPVPressurant = Commodity(
    "COPV Pressurant",
    Vehicle,
    mass=COPV_GAS_MASS,
    center_of_gravity=COPVDistribution.ullage_center_of_gravity,
    inertia_per_mass=COPVDistribution.ullage_inertia_per_mass,
)


# ---- Vehicle Mass Properties ---- #
VehicleInertia = Inertia(
    f"{CONFIG.NAME} Inertia",
    Vehicle,
    masses=[
        VehicleLayout,
        COPVPressurant,
        OxPropellant,
        OxPressurant,
        FuelPropellant,
        FuelPressurant,
    ],
    reference_point=CG_DRY_BODY,
    mass=WET_MASS,
    center_of_gravity=CG_WET_BODY,
    inertia=INERTIA_ABOUT_WET_CG,
    first_moment=FIRST_MOMENT_BODY,
    inertia_about_reference=INERTIA_ABOUT_DRY_CG,
)
