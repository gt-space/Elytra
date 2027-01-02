import numpy as np
from fullflow import (
    Map,
    StateArray,
)
from spaceshot import (
    Freestream,
    StationForce,
    SurfaceAngles,
    SurfaceCoefficients,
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
    SURFACES,
    SURFACE_FORCES_BODY,
    DRAG_FACTOR,
    BODY_FORCE_FACTOR,
    FIN_FORCE_FACTOR,
    FIN_DEFLECTION_FACTOR,
    BODY_SHIELDING_FACTOR,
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
)

# Drag is along the body, and makes almost no moment
AERODYNAMIC_LOAD_DISTRIBUTIONS_BODY <<= BodyForce.force * StateArray([DRAG_FACTOR, BODY_FORCE_FACTOR, BODY_FORCE_FACTOR])


# ---- Movable Surfaces: How the Air Meets Each One ---- #
SurfaceAirflow = {
    name: SurfaceAngles(
        f"{name} Angles",
        Vehicle,
        surface=surface,
        reference_point=CG_DRY_BODY,
        body_axis=BODY_AXIS,
        velocity_body=AIR_RELATIVE_VELOCITY_BODY,
        angular_velocity=ANGULAR_VELOCITY,
    )
    for name, surface in SURFACES.items()
}

DEFLECTIONS = {name: airflow.deflection for name, airflow in SurfaceAirflow.items()}


# ---- Movable Surfaces: Coefficients From the Map ---- #
SurfaceTables = {
    name: SurfaceCoefficients(
        f"{name} Coefficients",
        Vehicle,
        map_file=CONFIG.AERODYNAMICS_MAP,
        map_group=f"surfaces/{name}",
        inputs={
            "mach": MACH_NUMBER,
            "angle_of_attack": airflow.angle_of_attack,
            "wind_angle": airflow.wind_angle,
            **DEFLECTIONS,
        },
        factors={
            "drag": DRAG_FACTOR,
            "fin force": FIN_FORCE_FACTOR,
            "fin deflection": FIN_DEFLECTION_FACTOR,
            "body shielding": BODY_SHIELDING_FACTOR,
        },
    )
    for name, airflow in SurfaceAirflow.items()
}


# ---- Movable Surfaces: Force and Moment ---- #
SurfaceForces = [
    SurfaceForce(
        f"{name} Force",
        Vehicle,
        surface=surface,
        directions=SurfaceAirflow[name].directions,
        force_coefficients=SurfaceTables[name].force_coefficients,
        moment_coefficients=SurfaceTables[name].moment_coefficients,
        dynamic_pressure=DYNAMIC_PRESSURE,
        reference_area=REFERENCE_AREA,
        reference_length=REFERENCE_DIAMETER,
        reference_point=CG_DRY_BODY,
        body_axis=BODY_AXIS,
        force=SURFACE_FORCES_BODY[name],
    )
    for name, surface in SURFACES.items()
]


# ---- Total Force and Moment About the Dry Center of Gravity ---- #
AERODYNAMIC_FORCE_BODY <<= AERODYNAMIC_LOAD_DISTRIBUTIONS_BODY.sum(axis=0) + sum(SURFACE_FORCES_BODY.values())
AERODYNAMIC_MOMENT_BODY <<= BODY_FORCE_FACTOR * BodyForce.moment + sum(surface.moment for surface in SurfaceForces)


# ---- Static Stability ---- #
Stability = Map.from_hdf5(
    "Stability",
    Vehicle,
    CONFIG.AERODYNAMICS_MAP,
    group="stability",
    inputs={"mach": MACH_NUMBER},
)

CENTER_OF_PRESSURE_BODY <<= StateArray([-Stability.center_of_pressure, 0.0, 0.0])
STATIC_MARGIN <<= (CG_WET_BODY[0] + Stability.center_of_pressure) / REFERENCE_DIAMETER
