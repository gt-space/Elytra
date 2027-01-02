import h5py
import numpy as np
from fullflow import (
    Map,
    StateArray,
)
from spaceshot import (
    Freestream,
    StationForce,
    SurfaceAngles,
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


# ---- How the Air Meets Each Movable Surface ---- #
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


# ---- Movable Surfaces ---- #
# A table of the map that is not here is used as it is
TABLE_FACTORS = {
    "drag": DRAG_FACTOR,
    "fin force": FIN_FORCE_FACTOR,
    "fin deflection": FIN_DEFLECTION_FACTOR,
    "body shielding": BODY_SHIELDING_FACTOR,
}


def add_up_tables(name):
    """The force and moment coefficients of a surface, from all of its tables in the map.

    The axes of a table say what it depends on. One with the name of a surface is the deflection of that one."""

    airflow = SurfaceAirflow[name]
    conditions = {
        "angle_of_attack": airflow.angle_of_attack,
        "wind_angle": airflow.wind_angle,
        **{other: SurfaceAirflow[other].deflection for other in SURFACES},
    }
    totals = {f"{kind}_{direction}": 0.0 for kind in ("force", "moment") for direction in ("forward", "outward", "around")}

    with h5py.File(CONFIG.AERODYNAMICS_MAP) as file:
        tables = {
            table: {axis: (float(points[0]), float(points[-1])) for axis, points in group["axes"].items()}
            for table, group in file[f"surfaces/{name}"].items()
        }

    for table, axes in tables.items():
        # An angle past the end of a table uses the last one
        inputs = {axis: conditions[axis].clip(*ends) for axis, ends in axes.items() if axis != "mach"}
        if "mach" in axes:
            inputs["mach"] = MACH_NUMBER

        coefficients = Map.from_hdf5(
            f"{name} {table}",
            Vehicle,
            CONFIG.AERODYNAMICS_MAP,
            group=f"surfaces/{name}/{table}",
            inputs=inputs,
        )
        for output in coefficients.output_maps:
            totals[output] = totals[output] + TABLE_FACTORS.get(table, 1.0) * getattr(coefficients, output)

    return list(totals.values())


SurfaceForces = []

for name, surface in SURFACES.items():
    coefficients = add_up_tables(name)

    SurfaceForces.append(SurfaceForce(
        f"{name} Force",
        Vehicle,
        surface=surface,
        directions=SurfaceAirflow[name].directions,
        force_coefficients=coefficients[:3],
        moment_coefficients=coefficients[3:],
        dynamic_pressure=DYNAMIC_PRESSURE,
        reference_area=REFERENCE_AREA,
        reference_length=REFERENCE_DIAMETER,
        reference_point=CG_DRY_BODY,
        body_axis=BODY_AXIS,
        force=SURFACE_FORCES_BODY[name],
    ))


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
