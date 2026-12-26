import numpy as np
import rocketpy

import CONFIGURATION as CONFIG
from Coefficients import drag_coefficient
from Frames import (
    ATTITUDE,
    from_rocketpy,
    quaternion_from_rocketpy,
    quaternion_to_rocketpy,
    rotation_matrix,
    to_rocketpy,
)


def make_environment(wind=(0.0, 0.0, 0.0)):

    environment = rocketpy.Environment(
        latitude=CONFIG.LATITUDE,
        longitude=CONFIG.LONGITUDE,
        elevation=CONFIG.ELEVATION,
    )
    environment.set_atmospheric_model(type="custom_atmosphere", wind_u=float(wind[0]), wind_v=float(wind[1]))

    return environment


def make_rocket(design, dry, motor=None, drag=False, lift=False, drag_factor=1.0):
    """The design is SolidRocket or LiquidRocket. The dry mass properties come from a layout."""

    def drag_curve(power_on):

        def curve(alpha, beta, mach, reynolds, pitch_rate, yaw_rate, roll_rate):
            angle = np.arctan(np.hypot(np.tan(alpha), np.tan(beta)))
            behind = max(abs(alpha), abs(beta)) > np.pi / 2.0
            return drag_factor * drag_coefficient(mach, np.pi - angle if behind else angle, power_on)

        return curve if drag else 0.0

    rocket = rocketpy.Rocket(
        radius=design.RADIUS,
        mass=dry["Mass"],
        inertia=(dry["Inertia"][1], dry["Inertia"][2], dry["Inertia"][0]),      # its Z axis is along the rocket
        center_of_mass_without_motor=dry["Center of Gravity"],
        power_off_drag=drag_curve(0.0),
        power_on_drag=drag_curve(1.0),
        coordinate_system_orientation="tail_to_nose",
    )

    if motor is not None:
        rocket.add_motor(motor, position=-design.LENGTH)

        # RocketPy flies a liquid rocket as if everything in the tanks burns, so what is left over
        # makes its mass flow too high. The motor also has the flow that its tanks add up to.
        if CONFIG.FIX_ROCKETPY_MASS_FLOW and isinstance(motor, rocketpy.LiquidMotor):
            rocket.total_mass_flow_rate = motor.mass_flow_rate

    if lift:
        rocket.add_nose(length=design.NOSE_LENGTH, kind="conical", position=0.0)
        rocket.add_trapezoidal_fins(
            n=design.FIN_COUNT,
            root_chord=design.FIN_ROOT,
            tip_chord=design.FIN_TIP,
            span=design.FIN_SPAN,
            sweep_length=design.FIN_SWEEP,
            position=-(design.LENGTH - design.FIN_ROOT),
        )

    return rocket


def fly(environment, rocket, time_end, start=None):
    """The start has the time, and the motion of the nose tip as spaceshot gives it."""

    if start is None:
        start = {
            "Time": 0.0,
            "Position": np.array([0.0, 0.0, CONFIG.HEIGHT]),
            "Velocity": CONFIG.SPEED * rotation_matrix(ATTITUDE)[:, 0],
            "Attitude": ATTITUDE,
            "Angular Velocity": np.array(CONFIG.ANGULAR_VELOCITY),
        }

    # RocketPy follows the center of gravity of the dry rocket
    R = rotation_matrix(start["Attitude"])
    center = np.array([rocket.center_of_dry_mass_position, 0.0, 0.0])
    position = start["Position"] + R @ center
    velocity = start["Velocity"] + R @ np.cross(start["Angular Velocity"], center)

    return rocketpy.Flight(
        rocket=rocket,
        environment=environment,
        rail_length=1.0,        # not used, because the start is given
        initial_solution=[
            start["Time"],
            *(position + [0.0, 0.0, CONFIG.ELEVATION]),
            *velocity,
            *quaternion_to_rocketpy(start["Attitude"]),
            *to_rocketpy(start["Angular Velocity"]),
        ],
        max_time=time_end,
        max_time_step=0.01,
        rtol=CONFIG.ROCKETPY_TOLERANCE,
        atol=CONFIG.ROCKETPY_TOLERANCE,
    )


def read_start(flight, time):
    """What another flight needs to go on from here."""

    results = read(flight, time)

    return {
        "Time": time,
        "Position": results["Position [m]"],
        "Velocity": results["Velocity [m/s]"],
        "Attitude": quaternion_from_rocketpy([flight.e0(time), flight.e1(time), flight.e2(time), flight.e3(time)]),
        "Angular Velocity": results["Angular Velocity [rad/s]"],
    }


def read(flight, time):
    """The motion of the nose tip, and the mass properties."""

    rocket = flight.rocket
    R = rotation_matrix([flight.e0(time), flight.e1(time), flight.e2(time), flight.e3(time)])
    omega = np.array([flight.w1(time), flight.w2(time), flight.w3(time)])
    center = np.array([0.0, 0.0, rocket.center_of_dry_mass_position])

    position = np.array([flight.x(time), flight.y(time), flight.z(time) - CONFIG.ELEVATION])
    velocity = np.array([flight.vx(time), flight.vy(time), flight.vz(time)])
    mass = rocket.total_mass(time)

    return {
        "Position [m]": position - R @ center,
        "Velocity [m/s]": velocity - R @ np.cross(omega, center),
        "Nose Direction": R[:, 2],
        "Angular Velocity [rad/s]": from_rocketpy(omega),
        "Mass [kg]": mass,
        "Center of Gravity [m]": rocket.center_of_mass(time),
        "Pitch Inertia [kg m2]": rocket.get_inertia_tensor_at_time(time)[0, 0] - mass * rocket.com_to_cdm_function(time)**2,
    }
