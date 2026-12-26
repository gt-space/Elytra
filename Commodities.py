import numpy as np
from fullflow import (
    State,
)
from spaceshot import (
    Commodity,
    Inertia,
    SettledLiquid,
    UllageGas,
)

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
    CG_WET_BODY,
    INERTIA_ABOUT_WET_CG,
)


# ---- Liquids ---- #
# Liquid mass is density times volume here. Reading it from the tank Volumes would link it to their
# flow rates, which depend on acceleration, and make a loop that has to be repeated until it settles.
OxLiquid = SettledLiquid(
    "Ox Liquid",
    Vehicle,
    container=OX_TANK_CONTAINER,
    mass=OX_TANK_LIQUID_DENSITY * OX_TANK_LIQUID_VOLUME,
    density=OX_TANK_LIQUID_DENSITY,
    direction=LIQUID_SETTLING_DIRECTION_BODY,
    depth=OX_TANK_DEPTH,
)

FuelLiquid = SettledLiquid(
    "Fuel Liquid",
    Vehicle,
    container=FUEL_TANK_CONTAINER,
    mass=FUEL_TANK_LIQUID_DENSITY * FUEL_TANK_LIQUID_VOLUME,
    density=FUEL_TANK_LIQUID_DENSITY,
    direction=LIQUID_SETTLING_DIRECTION_BODY,
    depth=FUEL_TANK_DEPTH,
)


# ---- Gases ---- #
COPVGas = UllageGas(
    "COPV Gas",
    Vehicle,
    container=COPV_CONTAINER,
    mass=COPV_GAS_MASS,
    filled=State(np.zeros(len(COPV_CONTAINER.elements.value))),     # no liquid
)

OxUllageGas = UllageGas(
    "Ox Ullage Gas",
    Vehicle,
    container=OX_TANK_CONTAINER,
    mass=OX_TANK_ULLAGE_MASS,
    filled=OxLiquid.filled,
)

FuelUllageGas = UllageGas(
    "Fuel Ullage Gas",
    Vehicle,
    container=FUEL_TANK_CONTAINER,
    mass=FUEL_TANK_ULLAGE_MASS,
    filled=FuelLiquid.filled,
)


# ---- Commodities ---- #
COPVPressurant = Commodity("COPV Pressurant", Vehicle, motion=COPVGas, container=COPV_CONTAINER)
OxPropellant = Commodity("Ox Propellant", Vehicle, motion=OxLiquid, container=OX_TANK_CONTAINER)
OxPressurant = Commodity("Ox Pressurant", Vehicle, motion=OxUllageGas, container=OX_TANK_CONTAINER)
FuelPropellant = Commodity("Fuel Propellant", Vehicle, motion=FuelLiquid, container=FUEL_TANK_CONTAINER)
FuelPressurant = Commodity("Fuel Pressurant", Vehicle, motion=FuelUllageGas, container=FUEL_TANK_CONTAINER)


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
    mass=WET_MASS,
    center_of_gravity=CG_WET_BODY,
    inertia=INERTIA_ABOUT_WET_CG,
)
