import numpy as np
from fullflow import Map
from spaceshot import (
    Freestream,
    StaticMargin,
    StationForce,
    SurfaceForce,
)

import CONFIGURATION as CONFIG
from Vehicle import (
    Vehicle,
    AERODYNAMICS_MAP,
    ANGULAR_VELOCITY,
    CG_DRY_BODY,
    CG_WET_BODY,
    COMBUSTION_STATE,
    AIR_RELATIVE_VELOCITY_BODY,
    AMBIENT_DENSITY,
    AMBIENT_SPEED_OF_SOUND,
    MACH_NUMBER,
    AIRSPEED,
    DYNAMIC_PRESSURE,
    ANGLE_OF_ATTACK,
    SIDESLIP_ANGLE,
    TOTAL_ANGLE_OF_ATTACK,
    AERODYNAMIC_LOAD_DISTRIBUTIONS_BODY,
    AERODYNAMIC_FORCE_BODY,
    AERODYNAMIC_MOMENT_BODY,
    CENTER_OF_PRESSURE_BODY,
    STATIC_MARGIN,
    FINS,
    FIN_FORCE_FACTOR,
)


# ---- Constants ---- #
REFERENCE_AREA = AERODYNAMICS_MAP.read("reference/area")
REFERENCE_DIAMETER = AERODYNAMICS_MAP.read("reference/diameter")

BODY_AXIS = np.array(CONFIG.BODY_AXIS)


# ---- Freestream Conditions ---- #
AIRSPEED <<= AIR_RELATIVE_VELOCITY_BODY.norm()
DYNAMIC_PRESSURE <<= 0.5 * AMBIENT_DENSITY * AIRSPEED**2


# ---- Freestream ---- #
VehicleFreestream = Freestream(
    "Vehicle Freestream",
    Vehicle,
    body_axis=BODY_AXIS,
    velocity_body=AIR_RELATIVE_VELOCITY_BODY,
    airspeed=AIRSPEED,
    speed_of_sound=AMBIENT_SPEED_OF_SOUND,
    mach_number=MACH_NUMBER,
    angle_of_attack=ANGLE_OF_ATTACK,
    sideslip_angle=SIDESLIP_ANGLE,
    total_angle_of_attack=TOTAL_ANGLE_OF_ATTACK,
)


# ---- Base Drag Taken Off by a Firing Engine ---- #
BaseDrag = Map.from_hdf5(
    "Base Drag",
    Vehicle,
    CONFIG.AERODYNAMICS_MAP,
    group="base",
    inputs={"mach": MACH_NUMBER},
)


# ---- Body ---- #
BodyForce = StationForce(
    "Body Force",
    Vehicle,
    map_file=CONFIG.AERODYNAMICS_MAP,
    group="body",
    mach_number=MACH_NUMBER,
    angle_of_attack=TOTAL_ANGLE_OF_ATTACK,
    airspeed=AIRSPEED,
    dynamic_pressure=DYNAMIC_PRESSURE,
    reference_area=REFERENCE_AREA,
    reference_point=CG_DRY_BODY,
    body_axis=BODY_AXIS,
    velocity_body=AIR_RELATIVE_VELOCITY_BODY,
    angular_velocity=ANGULAR_VELOCITY,
    base_credit=COMBUSTION_STATE * BaseDrag.power_on_credit,
    force=AERODYNAMIC_LOAD_DISTRIBUTIONS_BODY,
)


# ---- Fins ---- #
FinForces = [
    SurfaceForce(
        f"Fin {number} Force",
        Vehicle,
        surface=fin,
        map_file=CONFIG.AERODYNAMICS_MAP,
        group="fin",
        mach_number=MACH_NUMBER,
        dynamic_pressure=DYNAMIC_PRESSURE,
        reference_area=REFERENCE_AREA,
        reference_point=CG_DRY_BODY,
        body_axis=BODY_AXIS,
        velocity_body=AIR_RELATIVE_VELOCITY_BODY,
        angular_velocity=ANGULAR_VELOCITY,
        strength=FIN_FORCE_FACTOR,
    )
    for number, fin in enumerate(FINS, start=1)
]

for number, fin in enumerate(FinForces, start=1):
    Vehicle.track(f"Fin {number} Force Body [N]", fin.force)


# ---- Total Force and Moment About the Dry Center of Gravity ---- #
AERODYNAMIC_FORCE_BODY <<= BodyForce.force.sum(axis=0) + sum(fin.force for fin in FinForces)
AERODYNAMIC_MOMENT_BODY <<= BodyForce.moment + sum(fin.moment for fin in FinForces)


# ---- Static Stability ---- #
VehicleStaticMargin = StaticMargin(
    "Static Margin",
    Vehicle,
    map_file=CONFIG.AERODYNAMICS_MAP,
    body_group="body",
    surface_group="fin",
    surfaces=len(FINS),
    mach_number=MACH_NUMBER,
    center_of_gravity=CG_WET_BODY,
    body_axis=BODY_AXIS,
    reference_length=REFERENCE_DIAMETER,
    surface_strength=FIN_FORCE_FACTOR,
    center_of_pressure=CENTER_OF_PRESSURE_BODY,
    static_margin=STATIC_MARGIN,
)
