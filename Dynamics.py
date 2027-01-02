import numpy as np
from spaceshot import Body, Coriolis, LaunchRail, RailForces, RailGuides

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
    RAIL_ELEVATION,
    RAIL_AZIMUTH,
    RAIL_LENGTH,
    GUIDES_ON_RAIL,
    GUIDES_POPPING_OFF,
    GUIDE_MASSES,
    GUIDE_POP_IMPULSES,
    GUIDE_POP_DURATION,
    RAIL_FRICTION_FORCE,
    RAIL_LEFT,
    RAIL_GUIDE_FORCES_BODY,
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


# ---- Rail Friction ---- #
RAIL_ENGAGED = sum(GUIDES_ON_RAIL).clip(0.0, 1.0)      # until the last guide is off
RAIL_FRICTION_BODY = -RAIL_FRICTION_FORCE * RAIL_ENGAGED * np.array(CONFIG.BODY_AXIS)


# ---- Forces and Moments ---- #
# Positions are from the nose tip. The moments of the air and Coriolis are about the dry center of gravity.
FORCES = [
    (THRUST_BODY, NOZZLE_POSITION_BODY),
    (WEIGHT_BODY, CG_WET_BODY),
    (AERODYNAMIC_FORCE_BODY, CG_DRY_BODY),
    (VehicleCoriolis.force, CG_DRY_BODY),
    (RAIL_FRICTION_BODY, CG_DRY_BODY),
]

# ---- Rail Guides Popping Off ---- #
for guide, position in enumerate(CONFIG.RAIL_GUIDES):
    FORCES.append((GUIDES_POPPING_OFF[guide] * GUIDE_POP_IMPULSES[guide] / GUIDE_POP_DURATION, position))

MOMENTS = [
    AERODYNAMIC_MOMENT_BODY,
    VehicleCoriolis.moment,
]


# ---- Where Mass Leaves ---- #
PORTS = [
    (NOZZLE_MASS_FLOW, NOZZLE_POSITION_BODY),   # TODO(saaketh, +3m, !low): Eventually add relief valves / RCS.
]


# ---- Launch Rail ---- #
Rail = LaunchRail(
    "Launch Rail",
    Vehicle,
    base=CONFIG.RAIL_BASE,
    elevation=RAIL_ELEVATION,
    azimuth=RAIL_AZIMUTH,
    length=RAIL_LENGTH,
    start=CONFIG.RAIL_START,
    reference_point=CG_DRY_BODY,
    engaged=RAIL_ENGAGED,
)


for guide, position in enumerate(CONFIG.RAIL_GUIDES):
    PORTS.append((GUIDES_POPPING_OFF[guide] * GUIDE_MASSES[guide] / GUIDE_POP_DURATION, position))


# ---- Motion ---- #
# The pad holds the vehicle still until it lets go, and then the rail guides it
VehicleBody = Body(
    f"{CONFIG.NAME} Body",
    Vehicle,
    inertia=VehicleInertia,
    forces=FORCES,
    moments=MOMENTS,
    ports=PORTS,
    free=1.0 - GROUND_SUPPORT_ACTIVE,
    rail=Rail,
    position=POSITION,
    quaternion=QUATERNION,
    velocity=VELOCITY_BODY,
    angular_velocity=ANGULAR_VELOCITY,
    rotation=ROTATION_BODY_TO_LAUNCH,
    linear_momentum=LINEAR_MOMENTUM_BODY,
    angular_momentum=ANGULAR_MOMENTUM_BODY,
)

Guides = RailGuides(
    "Rail Guides",
    Vehicle,
    rail=Rail,
    body=VehicleBody,
    guides=np.array(CONFIG.RAIL_GUIDES),
    rail_left=RAIL_LEFT,
)

GuideForces = RailForces(
    "Rail Forces",
    Vehicle,
    rail=Rail,
    body=VehicleBody,
    guides=np.array(CONFIG.RAIL_GUIDES),
    on_rail=GUIDES_ON_RAIL,
    forces=FORCES,
    moments=MOMENTS,
    guide_forces=RAIL_GUIDE_FORCES_BODY,
)

CG_POSITION <<= POSITION + ROTATION_BODY_TO_LAUNCH @ (CG_WET_BODY - CG_DRY_BODY)
VELOCITY <<= ROTATION_BODY_TO_LAUNCH @ VELOCITY_BODY


# ---- Acceleration ---- #
ACCELERATION <<= VELOCITY.derivative
ANGULAR_ACCELERATION <<= ANGULAR_VELOCITY.derivative
ACCELERATION_BODY <<= ROTATION_BODY_TO_LAUNCH.T @ ACCELERATION


# ---- Air-Relative Velocity ---- #
AIR_RELATIVE_VELOCITY_BODY <<= ROTATION_BODY_TO_LAUNCH.T @ AIR_RELATIVE_VELOCITY_LAUNCH
