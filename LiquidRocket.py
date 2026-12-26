"""A larger rocket with liquid propellants. Gas from a bottle fills the tanks as they drain, and all
three have round ends."""

import numpy as np
import rocketpy
from fullflow import (
    State,
)
from spaceshot import (
    Commodity,
    SettledLiquid,
    UllageGas,
)

from Draining import Draining


NAME                    = "Liquid Rocket"
LAYOUT_MAP              = "Resources/LIQUID_LAYOUT_MAP.h5"
BILL_OF_MATERIALS       = "Resources/LIQUID_BILL_OF_MATERIALS.csv"

TIMES                   = [1.0, 5.0, 10.4, 20.0, 40.0]          # when to compare [s]


# ---- Shape, Measured From the Nose Tip [m] ---- #
RADIUS                  = 0.1
LENGTH                  = 4.0
NOSE_LENGTH             = 0.7
FIN_COUNT               = 4
FIN_ROOT                = 0.30
FIN_TIP                 = 0.14
FIN_SPAN                = 0.18
FIN_SWEEP               = 0.15


# ---- Thrust ---- #
THRUST_TIMES            = [0.0, 0.2, 1.0, 10.0, 10.4]           # [s]
THRUST_VALUES           = [0.0, 6000.0, 6400.0, 5200.0, 0.0]    # [N]
TOTAL_IMPULSE           = np.trapezoid(THRUST_VALUES, THRUST_TIMES)


# ---- Tanks: Path, Radius, Height and Center From the Nose Tip [m] ---- #
BOTTLE                  = ("Tanks/Bottle Volume", 0.075, 0.5, -1.20)
OX_TANK                 = ("Tanks/Oxidizer Tank Volume", 0.09, 0.9, -2.05)
FUEL_TANK               = ("Tanks/Fuel Tank Volume", 0.09, 0.7, -3.00)


def tank_volume(radius, height):
    return np.pi * radius**2 * (height - 2.0 * radius) + 4.0 / 3.0 * np.pi * radius**3


BOTTLE_VOLUME           = tank_volume(*BOTTLE[1:3])
OX_TANK_VOLUME          = tank_volume(*OX_TANK[1:3])
FUEL_TANK_VOLUME        = tank_volume(*FUEL_TANK[1:3])


# ---- Fluids ---- #
OX_DENSITY              = 1140.0        # [kg/m^3]
FUEL_DENSITY            = 810.0
ULLAGE_DENSITY          = 35.0          # of the gas in both tanks
GAS_MASS                = 3.0           # in the bottle at the start [kg]

OX_MASS                 = 0.95 * OX_TANK_VOLUME * OX_DENSITY
FUEL_MASS               = 0.95 * FUEL_TANK_VOLUME * FUEL_DENSITY
USED                    = 0.94          # of both propellants

EXHAUST_VELOCITY        = TOTAL_IMPULSE / (USED * (OX_MASS + FUEL_MASS))
OX_SHARE                = OX_MASS / (OX_MASS + FUEL_MASS)


# ============================================================================
# RocketPy
# ============================================================================

def make_motor(thrust_factor=1.0):

    motor = rocketpy.LiquidMotor(
        thrust_source=[[time, thrust_factor * thrust] for time, thrust in zip(THRUST_TIMES, THRUST_VALUES)],
        burn_time=THRUST_TIMES[-1],
        dry_mass=0.0,                       # it is in the layout
        dry_inertia=(0.0, 0.0, 0.0),
        center_of_dry_mass_position=0.0,
        nozzle_radius=1e-6,                 # the thrust leaves from a point in both
        nozzle_position=0.0,
    )

    # RocketPy needs to know what is in each tank ahead of time, so this adds up the thrust
    times = np.linspace(0.0, THRUST_TIMES[-1], 2001)
    thrust = np.interp(times, THRUST_TIMES, THRUST_VALUES)
    impulse = np.concatenate(([0.0], np.cumsum(0.5 * (thrust[1:] + thrust[:-1]) * np.diff(times))))
    used = impulse / EXHAUST_VELOCITY

    ox_ullage = OX_TANK_VOLUME - (OX_MASS - OX_SHARE * used) / OX_DENSITY
    fuel_ullage = FUEL_TANK_VOLUME - (FUEL_MASS - (1.0 - OX_SHARE) * used) / FUEL_DENSITY
    moved = ULLAGE_DENSITY * (ox_ullage - ox_ullage[0] + fuel_ullage - fuel_ullage[0])

    # The bottle is always full of gas, whose density is given to RocketPy in place of a pressure
    bottle_density = np.column_stack((times, (GAS_MASS - moved) / BOTTLE_VOLUME))

    ox = rocketpy.Fluid("Oxidizer", OX_DENSITY)
    fuel = rocketpy.Fluid("Fuel", FUEL_DENSITY)
    gas = rocketpy.Fluid("Ullage Gas", ULLAGE_DENSITY)
    bottle_gas = rocketpy.Fluid("Bottle Gas", lambda temperature, pressure: pressure)

    for name, (_, radius, height, center), liquid, tank_gas, ullage, pressure in (
        ("Bottle", BOTTLE, ox, bottle_gas, np.full(len(times), BOTTLE_VOLUME), bottle_density.tolist()),
        ("Oxidizer Tank", OX_TANK, ox, gas, ox_ullage, None),
        ("Fuel Tank", FUEL_TANK, fuel, gas, fuel_ullage, None),
    ):
        tank = rocketpy.UllageBasedTank(
            name=name,
            geometry=rocketpy.CylindricalTank(radius, height, spherical_caps=True),
            flux_time=THRUST_TIMES[-1],
            liquid=liquid,
            gas=tank_gas,
            ullage=np.column_stack((times, ullage)).tolist(),
            temperature=300.0 if pressure else None,
            pressure=pressure,
            discretize=None,
        )
        motor.add_tank(tank, position=center + LENGTH)

    return motor


# ============================================================================
# SpaceShot
# ============================================================================

def make_propellant(network, layout, mass_flow):
    """The propellants and gas as Commodities, for the mass flow out of the nozzle."""

    bottle, ox_tank, fuel_tank = (layout[path] for path, *_ in (BOTTLE, OX_TANK, FUEL_TANK))


    # ---- Liquids ---- #
    OX_MASS_LEFT = State(OX_MASS)
    FUEL_MASS_LEFT = State(FUEL_MASS)

    Draining("Oxidizer Draining", network, mass=OX_MASS_LEFT, mass_flow=mass_flow * OX_SHARE)
    Draining("Fuel Draining", network, mass=FUEL_MASS_LEFT, mass_flow=mass_flow * (1.0 - OX_SHARE))

    ox = SettledLiquid("Oxidizer", network, ox_tank, mass=OX_MASS_LEFT, density=OX_DENSITY, direction=(-1.0, 0.0, 0.0))
    fuel = SettledLiquid("Fuel", network, fuel_tank, mass=FUEL_MASS_LEFT, density=FUEL_DENSITY, direction=(-1.0, 0.0, 0.0))


    # ---- Gases ---- #
    OX_GAS_MASS = ULLAGE_DENSITY * (OX_TANK_VOLUME - OX_MASS_LEFT / OX_DENSITY)
    FUEL_GAS_MASS = ULLAGE_DENSITY * (FUEL_TANK_VOLUME - FUEL_MASS_LEFT / FUEL_DENSITY)

    # What is in the tanks came out of the bottle
    BOTTLE_GAS_MASS = GAS_MASS - ULLAGE_DENSITY * (
        (OX_MASS - OX_MASS_LEFT) / OX_DENSITY + (FUEL_MASS - FUEL_MASS_LEFT) / FUEL_DENSITY
    )

    ox_gas = UllageGas("Oxidizer Ullage Gas", network, ox_tank, mass=OX_GAS_MASS, filled=ox.filled)
    fuel_gas = UllageGas("Fuel Ullage Gas", network, fuel_tank, mass=FUEL_GAS_MASS, filled=fuel.filled)
    bottle_gas = UllageGas("Bottle Gas", network, bottle, mass=BOTTLE_GAS_MASS, filled=State(np.zeros(len(bottle.elements.value))))

    return [
        Commodity("Oxidizer Propellant", network, motion=ox, container=ox_tank),
        Commodity("Fuel Propellant", network, motion=fuel, container=fuel_tank),
        Commodity("Oxidizer Pressurant", network, motion=ox_gas, container=ox_tank),
        Commodity("Fuel Pressurant", network, motion=fuel_gas, container=fuel_tank),
        Commodity("Bottle Pressurant", network, motion=bottle_gas, container=bottle),
    ]
