from spaceshot import Body, Coriolis

import CONFIGURATION as CONFIG
from Commodities import VehicleInertia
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
    LINEAR_MOMENTUM_BODY,
    ANGULAR_MOMENTUM_BODY,
    EARTH_RATE_LAUNCH,
    GROUND_SUPPORT_ACTIVE,
    WET_MASS,
    CG_DRY_BODY,
    CG_WET_BODY,
    FIRST_MOMENT_BODY,
    INERTIA_ABOUT_DRY_CG,
    GRAVITY,
    WEIGHT_BODY,
    THRUST,
    THRUST_BODY,
    NOZZLE_MASS_FLOW,
    NOZZLE_POSITION_BODY,
    NOZZLE_DIRECTION_BODY,
    AIR_RELATIVE_VELOCITY_BODY,
    AIR_RELATIVE_VELOCITY_LAUNCH,
    AERODYNAMIC_FORCE_BODY,
    AERODYNAMIC_MOMENT_BODY,
)


# ---- Gravity ---- #
WEIGHT_BODY <<= WET_MASS * (ROTATION_BODY_TO_LAUNCH.T @ GRAVITY)


# ---- Thrust ---- #
THRUST_BODY <<= THRUST * NOZZLE_DIRECTION_BODY


# ---- Coriolis ---- #
VehicleCoriolis = Coriolis(
    f"{CONFIG.NAME} Coriolis",
    Vehicle,
    earth_rate=EARTH_RATE_LAUNCH,
    rotation=ROTATION_BODY_TO_LAUNCH,
    linear_momentum=LINEAR_MOMENTUM_BODY,
    first_moment=FIRST_MOMENT_BODY,
    inertia=INERTIA_ABOUT_DRY_CG,
    velocity=VELOCITY_BODY,
    angular_velocity=ANGULAR_VELOCITY,
)


# ---- Forces and Moments ---- #
# Positions are from the nose tip. The moments of the air and Coriolis are about the dry center of gravity.
FORCES = [
    (THRUST_BODY, NOZZLE_POSITION_BODY),
    (WEIGHT_BODY, CG_WET_BODY),
    (AERODYNAMIC_FORCE_BODY, CG_DRY_BODY),
    (VehicleCoriolis.force, CG_DRY_BODY),
]

MOMENTS = [
    AERODYNAMIC_MOMENT_BODY,
    VehicleCoriolis.moment,
]


# ---- Where Mass Leaves ---- #
PORTS = [
    (NOZZLE_MASS_FLOW, NOZZLE_POSITION_BODY),   # TODO(saaketh, +3m, !low): Eventually add relief valves / RCS.
]


# ---- Motion ---- #
# The pad holds the vehicle still until it lets go
VehicleBody = Body(
    f"{CONFIG.NAME} Body",
    Vehicle,
    inertia=VehicleInertia,
    forces=FORCES,
    moments=MOMENTS,
    ports=PORTS,
    free=1.0 - GROUND_SUPPORT_ACTIVE,
    position=POSITION,
    quaternion=QUATERNION,
    velocity=VELOCITY_BODY,
    angular_velocity=ANGULAR_VELOCITY,
    rotation=ROTATION_BODY_TO_LAUNCH,
    linear_momentum=LINEAR_MOMENTUM_BODY,
    angular_momentum=ANGULAR_MOMENTUM_BODY,
)

CG_POSITION <<= POSITION + ROTATION_BODY_TO_LAUNCH @ (CG_WET_BODY - CG_DRY_BODY)
VELOCITY <<= ROTATION_BODY_TO_LAUNCH @ VELOCITY_BODY


# ---- Acceleration ---- #
ACCELERATION <<= VELOCITY.derivative
ANGULAR_ACCELERATION <<= ANGULAR_VELOCITY.derivative
ACCELERATION_BODY <<= ROTATION_BODY_TO_LAUNCH.T @ ACCELERATION


# ---- Air-Relative Velocity ---- #
AIR_RELATIVE_VELOCITY_BODY <<= ROTATION_BODY_TO_LAUNCH.T @ AIR_RELATIVE_VELOCITY_LAUNCH
