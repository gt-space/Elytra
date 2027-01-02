import numpy as np
from fullflow import (
    Map,
    State,
)
from scipy.interpolate import interp1d
from spaceshot import (
    Freestream,
    StationAirflow,
    StationForce,
    SurfaceAirflow,
    SurfaceForce,
)

import CONFIGURATION as CONFIG
from StationTable import StationTable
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

# Position of each station, which are measured back from the nose tip, shape (stations, 3) [m]
STATIONS = AERODYNAMICS_MAP.read("body/axes/station")
STATIONS_BODY = -np.outer(STATIONS, BODY_AXIS)

# The same from the dry center of gravity, which is what the velocity and the moment are for
STATION_ARMS = State(STATIONS_BODY - CG_DRY_BODY.value)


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


# ---- Airflow at Each Station of the Body ---- #
AirframeAirflow = StationAirflow(
    "Airframe Airflow",
    Vehicle,
    station_position=STATION_ARMS,
    body_axis=BODY_AXIS,
    velocity_body=AIR_RELATIVE_VELOCITY_BODY,
    angular_velocity=ANGULAR_VELOCITY,
)


# ---- Body: Force at Each Station ---- #
BodyCoefficients = StationTable(
    "Body Coefficients",
    Vehicle,
    map_file=CONFIG.AERODYNAMICS_MAP,
    group="body",
    mach_number=MACH_NUMBER,
    station_angle_of_attack=AirframeAirflow.angle_of_attack,
    angle_of_attack=TOTAL_ANGLE_OF_ATTACK,
)

BaseDrag = Map.from_hdf5(
    "Base Drag",
    Vehicle,
    CONFIG.AERODYNAMICS_MAP,
    group="base",
    inputs={"mach": MACH_NUMBER},
)

# A firing engine fills in the low pressure behind the base, which is at the last station
AT_BASE = np.zeros(len(STATIONS))
AT_BASE[-1] = 1.0

BodyForce = StationForce(
    "Body Force",
    Vehicle,
    normal_coefficient=BodyCoefficients.normal,
    axial_coefficient=BodyCoefficients.axial - COMBUSTION_STATE * BaseDrag.power_on_credit * AT_BASE,
    normal_direction=AirframeAirflow.normal_direction,
    body_axis=BODY_AXIS,
    dynamic_pressure=DYNAMIC_PRESSURE,
    reference_area=REFERENCE_AREA,
)

AERODYNAMIC_LOAD_DISTRIBUTIONS_BODY <<= BodyForce.force


# ---- Fins: One Force Each ---- #
# The fins share one table. Each looks it up with the angles where it is, and as it has been turned.
FIN_ANGLES = AERODYNAMICS_MAP.read("fin/axes/angle_of_attack")
FIN_DEFLECTIONS = AERODYNAMICS_MAP.read("fin/axes/deflection")

FIN_FORCES = []
FIN_MOMENTS = []

for number, fin in enumerate(FINS, start=1):

    drawn = fin.center.value
    outward = drawn - (drawn @ BODY_AXIS) * BODY_AXIS
    outward = outward / np.linalg.norm(outward)

    airflow = SurfaceAirflow(
        f"Fin {number} Airflow",
        Vehicle,
        position=fin.center_of_gravity,
        orientation=fin.orientation,
        outward=outward,
        body_axis=BODY_AXIS,
        reference_point=CG_DRY_BODY,
        velocity_body=AIR_RELATIVE_VELOCITY_BODY,
        angular_velocity=ANGULAR_VELOCITY,
    )

    coefficients = Map.from_hdf5(
        f"Fin {number} Coefficients",
        Vehicle,
        CONFIG.AERODYNAMICS_MAP,
        group="fin",
        inputs={
            "mach": MACH_NUMBER,
            "angle_of_attack": airflow.angle_of_attack.clip(FIN_ANGLES[0], FIN_ANGLES[-1]),
            "wind_angle": airflow.wind_angle,
            "deflection": airflow.deflection.clip(FIN_DEFLECTIONS[0], FIN_DEFLECTIONS[-1]),
        },
    )

    force = SurfaceForce(
        f"Fin {number} Force",
        Vehicle,
        normal_coefficient=coefficients.normal * FIN_FORCE_FACTOR,
        axial_coefficient=coefficients.axial,
        center_of_pressure_aft=coefficients.station,
        center_of_pressure_out=coefficients.radius,
        center=fin.center,
        position=fin.center_of_gravity,
        orientation=fin.orientation,
        normal_direction=airflow.normal_direction,
        outward=outward,
        body_axis=BODY_AXIS,
        reference_point=CG_DRY_BODY,
        dynamic_pressure=DYNAMIC_PRESSURE,
        reference_area=REFERENCE_AREA,
    )

    FIN_FORCES.append(force.force)
    FIN_MOMENTS.append(force.moment)

    Vehicle.track(f"Fin {number} Force Body [N]", force.force)


# ---- Total Force and Moment About the Dry Center of Gravity ---- #
AERODYNAMIC_FORCE_BODY <<= BodyForce.force.sum(axis=0) + sum(FIN_FORCES)
AERODYNAMIC_MOMENT_BODY <<= STATION_ARMS.cross(BodyForce.force).sum(axis=0) + sum(FIN_MOMENTS)


# ---- Static Stability (small angle of attack) ---- #
def slope(coefficient, angles):
    """Slope at zero angle of attack, from the first two angles above it. Angles are along axis 1."""
    a, b = angles[1:3]
    return (coefficient[:, 1] * b**2 - coefficient[:, 2] * a**2) / (a * b * (b - a))


def square_to_wind(output):
    """Values for a straight fin that is square to the wind."""
    table = AERODYNAMICS_MAP.read(f"fin/outputs/{output}")
    straight = interp1d(FIN_DEFLECTIONS, table, axis=3)(0.0)
    return interp1d(AERODYNAMICS_MAP.read("fin/axes/wind_angle"), straight, axis=2)(-np.pi / 2)


BODY_SLOPE = slope(AERODYNAMICS_MAP.read("body/outputs/normal"), AERODYNAMICS_MAP.read("body/axes/angle_of_attack"))
FIN_SLOPE = len(FINS) / 2 * slope(square_to_wind("normal"), FIN_ANGLES)

Stability = Map(
    "Static Stability",
    Vehicle,
    inputs={"mach": MACH_NUMBER},
    axes={"mach": AERODYNAMICS_MAP.read("body/axes/mach")},
    outputs={
        "body_slope": BODY_SLOPE.sum(axis=1),
        "body_moment": BODY_SLOPE @ STATIONS,
        "fin_slope": FIN_SLOPE,
        "fin_moment": FIN_SLOPE * square_to_wind("station")[:, 0],
    },
)

CENTER_OF_PRESSURE_BODY <<= -BODY_AXIS * (
    (Stability.body_moment + FIN_FORCE_FACTOR * Stability.fin_moment)
    / (Stability.body_slope + FIN_FORCE_FACTOR * Stability.fin_slope)
)
STATIC_MARGIN <<= (CG_WET_BODY - CENTER_OF_PRESSURE_BODY).dot(BODY_AXIS) / REFERENCE_DIAMETER
