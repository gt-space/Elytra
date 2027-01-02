import numpy as np
from fullflow import (
    Map,
    State,
)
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
    FIN_FORCES_BODY,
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
    mach_table=AERODYNAMICS_MAP.read("body/axes/mach"),
    angle_table=AERODYNAMICS_MAP.read("body/axes/angle_of_attack"),
    station_table=AERODYNAMICS_MAP.read("body/axes/station"),
    normal_table=AERODYNAMICS_MAP.read("body/outputs/normal"),
    axial_table=AERODYNAMICS_MAP.read("body/outputs/axial"),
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
# They share one table, which has all four outputs of the map side by side
FIN_TABLE = State(np.stack(
    [AERODYNAMICS_MAP.read(f"fin/outputs/{output}") for output in ("normal", "axial", "station", "radius")],
    axis=-1,
))

FinForces = [
    SurfaceForce(
        f"Fin {number} Force",
        Vehicle,
        surface=fin,
        mach_table=AERODYNAMICS_MAP.read("fin/axes/mach"),
        angle_table=AERODYNAMICS_MAP.read("fin/axes/angle_of_attack"),
        wind_table=AERODYNAMICS_MAP.read("fin/axes/wind_angle"),
        deflection_table=AERODYNAMICS_MAP.read("fin/axes/deflection"),
        table=FIN_TABLE,
        mach_number=MACH_NUMBER,
        dynamic_pressure=DYNAMIC_PRESSURE,
        reference_area=REFERENCE_AREA,
        reference_point=CG_DRY_BODY,
        body_axis=BODY_AXIS,
        velocity_body=AIR_RELATIVE_VELOCITY_BODY,
        angular_velocity=ANGULAR_VELOCITY,
        strength=FIN_FORCE_FACTOR,
        force=force,
    )
    for number, (fin, force) in enumerate(zip(FINS, FIN_FORCES_BODY), start=1)
]


# ---- Total Force and Moment About the Dry Center of Gravity ---- #
AERODYNAMIC_FORCE_BODY <<= BodyForce.force.sum(axis=0) + sum(FIN_FORCES_BODY)
AERODYNAMIC_MOMENT_BODY <<= BodyForce.moment + sum(fin.moment for fin in FinForces)


# ---- Static Stability ---- #
VehicleStaticMargin = StaticMargin(
    "Static Margin",
    Vehicle,
    body=BodyForce,
    surface=FinForces[0],
    surfaces=len(FINS),
    center_of_gravity=CG_WET_BODY,
    body_axis=BODY_AXIS,
    reference_length=REFERENCE_DIAMETER,
    center_of_pressure=CENTER_OF_PRESSURE_BODY,
    static_margin=STATIC_MARGIN,
)
