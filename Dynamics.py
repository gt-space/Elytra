from spaceshot import (
    Coriolis,
    Kinematics,
    Kinetics,
    Orientation,
    Velocity,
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
    LINEAR_MOMENTUM_BODY,
    ANGULAR_MOMENTUM_BODY,
    EARTH_RATE_LAUNCH,
    GROUND_SUPPORT_ACTIVE,
    WET_MASS,
    CG_DRY_BODY,
    CG_WET_BODY,
    FIRST_MOMENT_BODY,
    INERTIA_ABOUT_DRY_CG,
    INTERNAL_ANGULAR_MOMENTUM_BODY,
    FORCE_BODY,
    MOMENT_BODY,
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

# Positions on the body are from the nose tip. The dynamics are about the dry center of gravity.
NOZZLE_ARM = NOZZLE_POSITION_BODY - CG_DRY_BODY
CG_ARM = CG_WET_BODY - CG_DRY_BODY


# ---- Where Mass Leaves ---- #
PORTS = [
    (NOZZLE_MASS_FLOW, NOZZLE_ARM),   # TODO(saaketh, +3m, !low): Eventually add relief valves / RCS.
]


# ---- Orientation ---- #
VehicleOrientation = Orientation(
    f"{CONFIG.NAME} Orientation",
    Vehicle,
    quaternion=QUATERNION,
    rotation=ROTATION_BODY_TO_LAUNCH,
)

CG_POSITION <<= POSITION + ROTATION_BODY_TO_LAUNCH @ CG_ARM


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
APPLIED_FORCE_BODY = THRUST_BODY + WEIGHT_BODY + AERODYNAMIC_FORCE_BODY + VehicleCoriolis.force
APPLIED_MOMENT_BODY = (
    NOZZLE_ARM.cross(THRUST_BODY)
    + CG_ARM.cross(WEIGHT_BODY)
    + AERODYNAMIC_MOMENT_BODY
    + VehicleCoriolis.moment
)

# The pad holds the vehicle still until it lets go
FORCE_BODY <<= (1.0 - GROUND_SUPPORT_ACTIVE) * APPLIED_FORCE_BODY
MOMENT_BODY <<= (1.0 - GROUND_SUPPORT_ACTIVE) * APPLIED_MOMENT_BODY


# ---- Momentum ---- #
VehicleVelocity = Velocity(
    f"{CONFIG.NAME} Velocity",
    Vehicle,
    mass=WET_MASS,
    first_moment=FIRST_MOMENT_BODY,
    inertia=INERTIA_ABOUT_DRY_CG,
    linear_momentum=LINEAR_MOMENTUM_BODY,
    angular_momentum=ANGULAR_MOMENTUM_BODY,
    ports=PORTS,
    internal_angular_momentum=INTERNAL_ANGULAR_MOMENTUM_BODY,
    velocity=VELOCITY_BODY,
    angular_velocity=ANGULAR_VELOCITY,
)

VehicleKinetics = Kinetics(
    f"{CONFIG.NAME} Kinetics",
    Vehicle,
    linear_momentum=LINEAR_MOMENTUM_BODY,
    angular_momentum=ANGULAR_MOMENTUM_BODY,
    force=FORCE_BODY,
    moment=MOMENT_BODY,
    velocity=VELOCITY_BODY,
    angular_velocity=ANGULAR_VELOCITY,
    ports=PORTS,
)


# ---- Position and Attitude ---- #
VELOCITY <<= ROTATION_BODY_TO_LAUNCH @ VELOCITY_BODY

VehicleKinematics = Kinematics(
    f"{CONFIG.NAME} Kinematics",
    Vehicle,
    position=POSITION,
    quaternion=QUATERNION,
    velocity_launch=VELOCITY,
    angular_velocity=ANGULAR_VELOCITY,
)


# ---- Acceleration ---- #
ACCELERATION <<= VELOCITY.derivative
ANGULAR_ACCELERATION <<= ANGULAR_VELOCITY.derivative
ACCELERATION_BODY <<= ROTATION_BODY_TO_LAUNCH.T @ ACCELERATION


# ---- Air-Relative Velocity ---- #
AIR_RELATIVE_VELOCITY_BODY <<= ROTATION_BODY_TO_LAUNCH.T @ AIR_RELATIVE_VELOCITY_LAUNCH
