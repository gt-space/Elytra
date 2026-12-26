from spaceshot import (
    Body,
    Coriolis,
    Force,
)

import CONFIGURATION as CONFIG
from Vehicle import (
    Vehicle,
    POSITION,
    CG_POSITION,
    VELOCITY,
    VELOCITY_BODY,
    ACCELERATION,
    ACCELERATION_BODY,
    QUATERNION,
    ROTATION_BODY_TO_LAUNCH,
    ANGULAR_VELOCITY,
    ANGULAR_ACCELERATION,
    EARTH_RATE_LAUNCH,
    GROUND_SUPPORT_ACTIVE,
    WET_MASS,
    CG_WET_BODY,
    GRAVITY,
    WEIGHT_BODY,
    THRUST,
    THRUST_BODY,
    NOZZLE_MASS_FLOW,
    NOZZLE_POSITION_BODY,
    NOZZLE_DIRECTION_BODY,
    AIR_RELATIVE_VELOCITY_BODY,
    AIR_RELATIVE_VELOCITY_LAUNCH,
    AERODYNAMIC_LOAD_DISTRIBUTIONS_BODY,
)
from Aerodynamics import STATIONS_BODY
from Commodities import VehicleInertia


# ---- Body ---- #
VehicleBody = Body(
    CONFIG.NAME,
    Vehicle,
    inertia=VehicleInertia,
    position=POSITION,
    velocity=VELOCITY,
    attitude=QUATERNION,
    angular_velocity=ANGULAR_VELOCITY,
    free=1.0 - GROUND_SUPPORT_ACTIVE,
    velocity_body=VELOCITY_BODY,
    body_to_launch=ROTATION_BODY_TO_LAUNCH,
    center_of_gravity_position=CG_POSITION,
)


# ---- Gravity ---- #
WEIGHT_BODY <<= WET_MASS * (ROTATION_BODY_TO_LAUNCH.T @ GRAVITY)

Weight = Force(
    "Weight",
    Vehicle,
    body=VehicleBody,
    force=WEIGHT_BODY,
    position=CG_WET_BODY,
)


# ---- Coriolis ---- #
VehicleCoriolis = Coriolis(
    "Coriolis",
    Vehicle,
    body=VehicleBody,
    earth_rate=EARTH_RATE_LAUNCH,
)

CoriolisForce = Force(
    "Coriolis Force",
    Vehicle,
    body=VehicleBody,
    force=VehicleCoriolis.force,
    position=CG_WET_BODY,
    moment=VehicleCoriolis.moment,
)


# ---- Thrust ---- #
THRUST_BODY <<= THRUST * NOZZLE_DIRECTION_BODY

ThrustForce = Force(
    "Thrust Force",
    Vehicle,
    body=VehicleBody,
    force=THRUST_BODY,
    position=NOZZLE_POSITION_BODY,
    mass_flow=NOZZLE_MASS_FLOW,
)


# ---- Aerodynamics ---- #
AerodynamicForce = Force(
    "Aerodynamic Force",
    Vehicle,
    body=VehicleBody,
    force=AERODYNAMIC_LOAD_DISTRIBUTIONS_BODY,
    position=STATIONS_BODY,
)


# ---- Acceleration ---- #
ACCELERATION <<= VELOCITY.derivative
ANGULAR_ACCELERATION <<= ANGULAR_VELOCITY.derivative
ACCELERATION_BODY <<= ROTATION_BODY_TO_LAUNCH.T @ ACCELERATION


# ---- Air-Relative Velocity ---- #
AIR_RELATIVE_VELOCITY_BODY <<= ROTATION_BODY_TO_LAUNCH.T @ AIR_RELATIVE_VELOCITY_LAUNCH
