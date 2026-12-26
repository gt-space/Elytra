import numpy as np
from fullflow import (
    Lookup,
    Sequence,
    State,
    StateArray,
    Transient,
)
from spaceshot import (
    AxialForce,
    Body,
    Coriolis,
    Earth,
    Force,
    Freestream,
    Gravity,
    Location,
    MachTable,
    NormalForce,
    StationAirflow,
)

import CONFIGURATION as CONFIG
from Coefficients import (
    DRAG_COEFFICIENTS,
    MACHS,
    MAXIMUM_ANGLE,
    POWER_ON_CREDITS,
    lift_tables,
)
from Frames import (
    ATTITUDE,
    rotation_matrix,
)


BODY_AXIS = np.array([1.0, 0.0, 0.0])


# ============================================================================
# Things That the Whole Network Has
# ============================================================================

def make_earth(network):

    return Earth(
        "Earth",
        network,
        latitude=CONFIG.LATITUDE,
        longitude=CONFIG.LONGITUDE,
        height=CONFIG.ELEVATION,
    )


def make_thrust(network, design, thrust_factor=1.0):
    """Thrust, the mass flow that goes with it, and whether the engine is firing."""

    CURVE = State(0.0)
    Sequence(
        "Thrust Curve",
        network,
        target=CURVE,
        times=design.THRUST_TIMES + [1000.0],
        values=design.THRUST_VALUES + [0.0],
    )

    THRUST = State()
    THRUST <<= CURVE * thrust_factor

    MASS_FLOW = State()
    MASS_FLOW <<= CURVE / design.EXHAUST_VELOCITY

    POWER_ON = State(1.0)
    Sequence(
        "Power On",
        network,
        target=POWER_ON,
        function=lambda time: 1.0 if time < design.THRUST_TIMES[-1] else 0.0,
        event=True,
    )

    return THRUST, MASS_FLOW, POWER_ON


# ============================================================================
# Body
# ============================================================================

def make_body(name, network, earth, inertia):
    """A body with its weight and what it feels from the Earth turning."""

    body = Body(
        name,
        network,
        inertia=inertia,
        position=(0.0, 0.0, CONFIG.HEIGHT),
        velocity=CONFIG.SPEED * rotation_matrix(ATTITUDE)[:, 0],
        attitude=ATTITUDE,
        angular_velocity=CONFIG.ANGULAR_VELOCITY,
    )

    gravity = Gravity(f"{name} Gravity", network, earth=earth, position=place(body))
    coriolis = Coriolis(f"{name} Coriolis", network, body=body, earth_rate=earth.angular_velocity)

    WEIGHT = State()
    WEIGHT <<= inertia.mass * (body.body_to_launch.T @ gravity.gravity)

    Force(f"{name} Weight", network, body=body, force=WEIGHT, position=inertia.center_of_gravity)
    Force(
        f"{name} Coriolis Force",
        network,
        body=body,
        force=coriolis.force,
        position=inertia.center_of_gravity,
        moment=coriolis.moment,
    )

    return body


def place(body):
    """Where to read gravity and the air. Over a flat Earth, that is always straight above the pad."""

    position = body.center_of_gravity_position

    return StateArray([0.0, 0.0, position[2]]) if CONFIG.FLAT_EARTH else position


def add_thrust(name, network, body, design, thrust, mass_flow):

    Force(
        f"{name} Thrust",
        network,
        body=body,
        force=StateArray([thrust, 0.0, 0.0]),
        position=(-design.LENGTH, 0.0, 0.0),
        mass_flow=mass_flow,
    )


# ============================================================================
# Aerodynamics
# ============================================================================

def add_aerodynamics(name, network, earth, body, design, environment, power_on=0.0, wind=(0.0, 0.0, 0.0), drag_factor=1.0, rocket=None):
    """Drag, and lift as well when a RocketPy rocket is given to take it from."""

    reference_area = np.pi * design.RADIUS**2


    # ---- Air ---- #
    def air_at(altitude):
        return {
            "density": environment.density.get_value_opt(altitude),
            "speed_of_sound": environment.speed_of_sound.get_value_opt(altitude),
        }

    location = Location(f"{name} Location", network, earth=earth, position=place(body))
    air = Lookup(f"{name} Air", network, air_at, altitude=location.altitude, outputs=("density", "speed_of_sound"))

    # Of the nose tip and of the center of gravity, through the air
    NOSE_VELOCITY = StateArray([State() for _ in range(3)])
    NOSE_VELOCITY <<= body.body_to_launch.T @ (body.velocity - StateArray(list(wind)))

    VELOCITY = StateArray([State() for _ in range(3)])
    VELOCITY <<= NOSE_VELOCITY + body.angular_velocity.cross(body.inertia.center_of_gravity)

    AIRSPEED = State()
    AIRSPEED <<= VELOCITY.norm()

    DYNAMIC_PRESSURE = State()
    DYNAMIC_PRESSURE <<= 0.5 * air.density * AIRSPEED**2

    freestream = Freestream(
        f"{name} Freestream",
        network,
        body_axis=BODY_AXIS,
        velocity_body=VELOCITY,
        airspeed=AIRSPEED,
        speed_of_sound=air.speed_of_sound,
    )


    # ---- Drag ---- #
    coefficient = MachTable(
        f"{name} Drag Coefficient",
        network,
        mach_table=MACHS,
        table=DRAG_COEFFICIENTS[:, None],
        mach_number=freestream.mach_number,
    )
    credit = MachTable(
        f"{name} Power On Credit",
        network,
        mach_table=MACHS,
        table=POWER_ON_CREDITS,
        mach_number=freestream.mach_number,
    )

    AXIAL_COEFFICIENT = State()
    AXIAL_COEFFICIENT <<= drag_factor * coefficient.output

    CREDIT = State()
    CREDIT <<= drag_factor * credit.output

    axial_force = AxialForce(
        f"{name} Axial Force",
        network,
        coefficient=AXIAL_COEFFICIENT,
        power_on_credit=CREDIT,
        power_on=power_on,
        maximum_angle=MAXIMUM_ANGLE,
        dynamic_pressure=DYNAMIC_PRESSURE,
        reference_area=reference_area,
        body_axis=BODY_AXIS,
        angle_of_attack=freestream.total_angle_of_attack,
    )

    Force(f"{name} Drag", network, body=body, force=axial_force.force, position=[[0.0, 0.0, 0.0]])

    if rocket is None:
        return


    # ---- Lift ---- #
    stations, slopes = lift_tables(rocket)
    STATIONS = State(np.outer(stations, BODY_AXIS))

    airflow = StationAirflow(
        f"{name} Station Airflow",
        network,
        station_position=STATIONS,
        body_axis=BODY_AXIS,
        velocity_body=NOSE_VELOCITY,
        angular_velocity=body.angular_velocity,
    )

    slope = MachTable(
        f"{name} Normal Force Slope",
        network,
        mach_table=MACHS,
        table=slopes,
        mach_number=freestream.mach_number,
    )

    normal_force = NormalForce(
        f"{name} Normal Force",
        network,
        slope=slope.output,
        crossflow_share=np.zeros(len(stations)),        # RocketPy leaves this part out
        crossflow_mach_table=np.array([0.0, 10.0]),
        crossflow_coefficient_table=np.array([0.0, 0.0]),
        maximum_angle=np.pi,
        mach_number=freestream.mach_number,
        dynamic_pressure=DYNAMIC_PRESSURE,
        reference_area=reference_area,
        crossflow_velocity=airflow.crossflow_velocity,
        angle_of_attack=airflow.angle_of_attack,
    )

    Force(f"{name} Lift", network, body=body, force=normal_force.force, position=STATIONS)


# ============================================================================
# Flight
# ============================================================================

def fly(network, times, read_now):
    """Fly from one time to the next, and read something at each of them."""

    solver = Transient(network)
    results = {}

    for time in times:
        solver.solve(dt=CONFIG.DT, t_final=time, accuracy=CONFIG.SPACESHOT_ACCURACY)
        results[time] = read_now()

    return results


def read(body):
    """The motion of the nose tip, and the mass properties."""

    inertia = body.inertia

    return {
        "Position [m]": body.position.value,
        "Velocity [m/s]": body.velocity.value,
        "Nose Direction": rotation_matrix(body.attitude.value)[:, 0],
        "Angular Velocity [rad/s]": body.angular_velocity.value,
        "Mass [kg]": inertia.mass.value,
        "Center of Gravity [m]": inertia.center_of_gravity[0].value,
        "Pitch Inertia [kg m2]": inertia.inertia[1, 1].value,
    }


def dry_mass_properties(layout):

    return {
        "Mass": layout.mass.value,
        "Center of Gravity": layout.center_of_gravity[0].value,
        "Inertia": np.diag(layout.inertia.value),
    }
