"""The same solid rocket flown by FullDOF and by RocketPy, to compare the two.

It is flown three times, and each flight has more in it than the one before:

    No air          weight, thrust, burning propellant, and a rocket that starts off turning
    Drag            the same with drag
    Full            the same with drag, lift on the nose and fins, and wind

Both get the same dry mass properties, thrust, air and aerodynamic coefficients. Each one works out
everything else by itself: the propellant as it burns, gravity, the turning Earth and the motion."""

import numpy as np
import rocketpy
from rich.console import Console
from rich.markup import escape
from rich.table import Table
from fullflow import (
    Component,
    Lookup,
    Network,
    Sequence,
    State,
    StateArray,
    Transient,
)
from fulldof import (
    Body,
    BurningGrain,
    Commodity,
    Coriolis,
    Earth,
    Force,
    Freestream,
    Gravity,
    Inertia,
    Layout,
    LayoutGenerator,
    Location,
    MachTable,
    NormalForce,
    StationAirflow,
)


# ============================================================================
# The Rocket
# ============================================================================

# ---- Layout ---- #
STEP_FILE           = "ROCKET.step"
LAYOUT_MAP          = "LAYOUT_MAP.h5"
BILL_OF_MATERIALS   = "BILL_OF_MATERIALS.csv"
READ_STEP_FILE      = False     # makes the layout map again. This needs build123d.

GRAINS              = ["Motor/Grain 1 Volume", "Motor/Grain 2 Volume", "Motor/Grain 3 Volume"]


# ---- Shape, Measured From the Nose Tip [m] ---- #
RADIUS              = 0.0635
LENGTH              = 2.4
NOSE_LENGTH         = 0.5
FIN_COUNT           = 4
FIN_ROOT            = 0.18
FIN_TIP             = 0.08
FIN_SPAN            = 0.11
FIN_SWEEP           = 0.10

GRAIN_OUTER_RADIUS  = 0.038
GRAIN_INNER_RADIUS  = 0.015
GRAIN_HEIGHT        = 0.180
GRAIN_GAP           = 0.005
GRAIN_CENTER        = -2.055


# ---- Motor ---- #
THRUST_TIMES        = [0.0, 0.05, 1.0, 3.4, 3.8]            # [s]
THRUST_VALUES       = [0.0, 1900.0, 2100.0, 1700.0, 0.0]    # [N]
PROPELLANT_DENSITY  = 1750.0                                # [kg/m^3]
TOTAL_IMPULSE       = np.trapezoid(THRUST_VALUES, THRUST_TIMES)


# ---- Drag Coefficient ---- #
MACHS               = np.linspace(0.0, 3.0, 301)
DRAG_COEFFICIENTS   = 0.45 + 0.25 * np.exp(-((MACHS - 1.1) / 0.25) ** 2)


# ============================================================================
# The Flight
# ============================================================================

LATITUDE            = 40.87     # [deg]
LONGITUDE           = -119.11   # [deg]
ELEVATION           = 1200.0    # [m]
WIND                = (6.0, -3.0, 0.0)              # toward the east, north and up [m/s]

# There is no launch rail in either one, so the rocket is already flying at the start
HEIGHT              = 10.0                          # of the nose tip above the ground [m]
SPEED               = 40.0                          # along the rocket [m/s]
INCLINATION         = 85.0                          # above the horizon, toward the east [deg]
ANGULAR_VELOCITY    = (0.0, 0.05, -0.03)            # about the body axes [rad/s]

ACCURACY            = 1e-7
TIMES               = (1.0, 2.0, 3.8, 10.0, 15.0, 25.0)     # when to compare [s]


# ---- Attitude at the Start ---- #
# Turning the nose up from the east is a turn about -Y, which points south
HALF_ANGLE = np.radians(INCLINATION) / 2.0
ATTITUDE = np.array([np.cos(HALF_ANGLE), 0.0, -np.sin(HALF_ANGLE), 0.0])


def rotation_matrix(quaternion):
    """From body axes to launch axes, for a quaternion with its scalar first."""

    w, x, y, z = quaternion

    return np.array([
        [1 - 2*(y*y + z*z), 2*(x*y - w*z), 2*(x*z + w*y)],
        [2*(x*y + w*z), 1 - 2*(x*x + z*z), 2*(y*z - w*x)],
        [2*(x*z - w*y), 2*(y*z + w*x), 1 - 2*(x*x + y*y)],
    ])


# ============================================================================
# RocketPy
# ============================================================================

# RocketPy has its Z axis along the rocket and FullDOF has its X axis there, so the numbers of a
# vector move over by one place.
def to_rocketpy(vector):
    return np.array([vector[1], vector[2], vector[0]])


def from_rocketpy(vector):
    return np.array([vector[2], vector[0], vector[1]])


# The same change of axes as a quaternion
AXES = np.array([0.5, 0.5, 0.5, 0.5])


def multiply(p, q):
    """One quaternion after another."""

    return np.array([
        p[0]*q[0] - p[1]*q[1] - p[2]*q[2] - p[3]*q[3],
        p[0]*q[1] + p[1]*q[0] + p[2]*q[3] - p[3]*q[2],
        p[0]*q[2] - p[1]*q[3] + p[2]*q[0] + p[3]*q[1],
        p[0]*q[3] + p[1]*q[2] - p[2]*q[1] + p[3]*q[0],
    ])


def make_rocketpy(layout, drag, lift, wind):
    """The environment and rocket, with the dry mass properties of the layout."""

    environment = rocketpy.Environment(latitude=LATITUDE, longitude=LONGITUDE, elevation=ELEVATION)
    environment.set_atmospheric_model(
        type="custom_atmosphere",
        wind_u=WIND[0] if wind else 0.0,
        wind_v=WIND[1] if wind else 0.0,
    )

    motor = rocketpy.SolidMotor(
        thrust_source=[list(point) for point in zip(THRUST_TIMES, THRUST_VALUES)],
        dry_mass=0.0,                       # it is in the layout
        dry_inertia=(0.0, 0.0, 0.0),
        center_of_dry_mass_position=0.0,
        nozzle_radius=1e-6,                 # the thrust leaves from a point in both
        nozzle_position=0.0,
        burn_time=THRUST_TIMES[-1],
        grain_number=len(GRAINS),
        grain_density=PROPELLANT_DENSITY,
        grain_outer_radius=GRAIN_OUTER_RADIUS,
        grain_initial_inner_radius=GRAIN_INNER_RADIUS,
        grain_initial_height=GRAIN_HEIGHT,
        grain_separation=GRAIN_GAP,
        grains_center_of_mass_position=GRAIN_CENTER + LENGTH,
    )

    drag_curve = np.column_stack((MACHS, DRAG_COEFFICIENTS if drag else 0.0 * MACHS)).tolist()
    roll, pitch, yaw = np.diag(layout.inertia.value)

    rocket = rocketpy.Rocket(
        radius=RADIUS,
        mass=layout.mass.value,
        inertia=(pitch, yaw, roll),
        center_of_mass_without_motor=layout.center_of_gravity[0].value,
        power_off_drag=drag_curve,
        power_on_drag=drag_curve,
        coordinate_system_orientation="tail_to_nose",
    )
    rocket.add_motor(motor, position=-LENGTH)

    if lift:
        rocket.add_nose(length=NOSE_LENGTH, kind="conical", position=0.0)
        rocket.add_trapezoidal_fins(
            n=FIN_COUNT,
            root_chord=FIN_ROOT,
            tip_chord=FIN_TIP,
            span=FIN_SPAN,
            sweep_length=FIN_SWEEP,
            position=-(LENGTH - FIN_ROOT),
        )

    return environment, rocket


def fly_rocketpy(environment, rocket, layout):

    R = rotation_matrix(ATTITUDE)
    center = np.array([layout.center_of_gravity[0].value, 0.0, 0.0])     # what RocketPy follows

    position = R @ center + [0.0, 0.0, ELEVATION + HEIGHT]
    velocity = R @ ([SPEED, 0.0, 0.0] + np.cross(ANGULAR_VELOCITY, center))

    return rocketpy.Flight(
        rocket=rocket,
        environment=environment,
        rail_length=1.0,        # not used, because the start is given
        initial_solution=[
            0.0,
            *position,
            *velocity,
            *multiply(ATTITUDE, AXES),
            *to_rocketpy(ANGULAR_VELOCITY),
        ],
        terminate_on_apogee=True,
        max_time_step=0.01,
        rtol=1e-9,
        atol=1e-9,
    )


def read_rocketpy(flight, rocket, time):

    e = np.array([flight.e0(time), flight.e1(time), flight.e2(time), flight.e3(time)])

    return {
        "Position [m]": np.array([flight.x(time), flight.y(time), flight.z(time) - ELEVATION]),
        "Velocity [m/s]": np.array([flight.vx(time), flight.vy(time), flight.vz(time)]),
        "Nose Direction": rotation_matrix(e / np.linalg.norm(e))[:, 2],
        "Angular Velocity [rad/s]": from_rocketpy([flight.w1(time), flight.w2(time), flight.w3(time)]),
        "Mass [kg]": rocket.total_mass(time),
        "Center of Gravity [m]": rocket.center_of_mass(time),
        "Pitch Inertia [kg m2]": rocket.get_inertia_tensor_at_time(time)[0, 0]
            - rocket.total_mass(time) * rocket.com_to_cdm_function(time) ** 2,
    }


# ============================================================================
# FullDOF
# ============================================================================

class Burning(Component):
    """Propellant that is left, as it goes out of the nozzle."""

    def __init__(
        self,
        name: str,
        network: Network,
        mass: State,
        mass_flow: State,
    ):
        self.setup()

    @property
    def dynamics(self):
        return [(self.mass, -1.0 * self.mass_flow.value)]


def lift_tables(rocket):
    """Where the nose and the fins push, and how hard at each Mach number. These are RocketPy's own
    numbers, so that the two rockets have the same aerodynamics."""

    stations = []
    slopes = []

    for surface, _ in rocket.aerodynamic_surfaces:
        stations.append(rocket.center_of_dry_mass_position + rocket.surfaces_cp_to_cdm[surface].z)
        slopes.append([surface.clalpha(mach) for mach in MACHS])

    return np.array(stations), np.array(slopes).T


def fly_fulldof(environment, rocket, drag, lift, wind):

    network = Network("Rocket")


    # ---- Shared States ---- #
    POSITION = StateArray([0.0, 0.0, HEIGHT])
    VELOCITY = StateArray((rotation_matrix(ATTITUDE)[:, 0] * SPEED).tolist())
    QUATERNION = StateArray(ATTITUDE.tolist())
    OMEGA = StateArray(list(ANGULAR_VELOCITY))
    BODY_TO_LAUNCH = StateArray([[State() for _ in range(3)] for _ in range(3)])
    CG_POSITION = StateArray([State() for _ in range(3)])

    THRUST = State(0.0)
    MASS_FLOW = State()


    # ---- Motor ---- #
    layout = Layout("Layout", network, LAYOUT_MAP, BILL_OF_MATERIALS)
    containers = [layout[path] for path in GRAINS]

    grain_mass = PROPELLANT_DENSITY * containers[0].volume.value
    GRAIN_MASS = State(grain_mass)

    Sequence("Thrust", network, target=THRUST, times=THRUST_TIMES + [1000.0], values=THRUST_VALUES + [0.0])
    MASS_FLOW <<= THRUST * (len(GRAINS) * grain_mass / TOTAL_IMPULSE)
    Burning("Burning", network, mass=GRAIN_MASS, mass_flow=MASS_FLOW / len(GRAINS))

    propellant = []

    for number, container in enumerate(containers, 1):
        grain = BurningGrain(
            f"Grain {number}",
            network,
            container=container,
            mass=GRAIN_MASS,
            initial_mass=grain_mass,
            axis=(1.0, 0.0, 0.0),
        )
        propellant.append(Commodity(f"Propellant {number}", network, motion=grain, container=container))


    # ---- Body ---- #
    inertia = Inertia("Inertia", network, masses=[layout, *propellant])

    body = Body(
        "Body",
        network,
        inertia=inertia,
        position=POSITION,
        velocity=VELOCITY,
        attitude=QUATERNION,
        angular_velocity=OMEGA,
        body_to_launch=BODY_TO_LAUNCH,
        center_of_gravity_position=CG_POSITION,
    )

    Force(
        "Thrust Force",
        network,
        body=body,
        force=StateArray([THRUST, 0.0, 0.0]),
        position=(-LENGTH, 0.0, 0.0),
        mass_flow=MASS_FLOW,
    )


    # ---- Earth ---- #
    earth = Earth("Earth", network, latitude=LATITUDE, longitude=LONGITUDE, height=ELEVATION)
    location = Location("Location", network, earth=earth, position=CG_POSITION)
    gravity = Gravity("Gravity", network, earth=earth, position=CG_POSITION)
    coriolis = Coriolis("Coriolis", network, body=body, earth_rate=earth.angular_velocity)

    WEIGHT = State()
    WEIGHT <<= inertia.mass * (BODY_TO_LAUNCH.T @ gravity.gravity)

    Force("Weight", network, body=body, force=WEIGHT, position=inertia.center_of_gravity)
    Force("Coriolis Force", network, body=body, force=coriolis.force, position=inertia.center_of_gravity, moment=coriolis.moment)


    # ---- Air ---- #
    def air_at(altitude):
        return {
            "density": environment.density.get_value_opt(altitude),
            "speed_of_sound": environment.speed_of_sound.get_value_opt(altitude),
        }

    air = Lookup("Air", network, air_at, altitude=location.altitude, outputs=("density", "speed_of_sound"))

    AIR_VELOCITY = StateArray([State() for _ in range(3)])      # of the body through the air
    AIR_VELOCITY <<= BODY_TO_LAUNCH.T @ (VELOCITY - StateArray(list(WIND if wind else (0.0, 0.0, 0.0))))

    AIRSPEED = State()
    AIRSPEED <<= AIR_VELOCITY.norm()

    DYNAMIC_PRESSURE = State()
    DYNAMIC_PRESSURE <<= 0.5 * air.density * AIRSPEED**2

    AXIS = np.array([1.0, 0.0, 0.0])
    AREA = np.pi * RADIUS**2

    freestream = Freestream(
        "Freestream",
        network,
        body_axis=AXIS,
        velocity_body=AIR_VELOCITY,
        airspeed=AIRSPEED,
        speed_of_sound=air.speed_of_sound,
    )


    # ---- Drag ---- #
    # RocketPy has drag straight back along the rocket, whichever way the air comes from
    if drag:
        drag_coefficient = MachTable(
            "Drag Coefficient",
            network,
            mach_table=MACHS,
            table=DRAG_COEFFICIENTS[:, None],
            mach_number=freestream.mach_number,
        )

        DRAG = State()
        DRAG <<= -1.0 * DYNAMIC_PRESSURE * AREA * drag_coefficient.output * AXIS

        Force("Drag Force", network, body=body, force=DRAG)


    # ---- Lift ---- #
    if lift:
        stations, slopes = lift_tables(rocket)
        STATIONS = State(np.outer(stations, AXIS))

        airflow = StationAirflow(
            "Station Airflow",
            network,
            station_position=STATIONS,
            body_axis=AXIS,
            velocity_body=AIR_VELOCITY,
            angular_velocity=OMEGA,
        )

        slope = MachTable(
            "Normal Force Slope",
            network,
            mach_table=MACHS,
            table=slopes,
            mach_number=freestream.mach_number,
        )

        normal_force = NormalForce(
            "Normal Force",
            network,
            slope=slope.output,
            crossflow_share=np.zeros(len(stations)),        # RocketPy leaves this part out
            crossflow_mach_table=np.array([0.0, 10.0]),
            crossflow_coefficient_table=np.array([0.0, 0.0]),
            maximum_angle=np.pi,
            mach_number=freestream.mach_number,
            dynamic_pressure=DYNAMIC_PRESSURE,
            reference_area=AREA,
            crossflow_velocity=airflow.crossflow_velocity,
            angle_of_attack=airflow.angle_of_attack,
        )

        Force("Lift Force", network, body=body, force=normal_force.force, position=STATIONS)


    # ---- Fly ---- #
    network.track("Position", POSITION)
    network.track("Velocity", VELOCITY)
    network.track("Quaternion", QUATERNION)
    network.track("Angular Velocity", OMEGA)
    network.track("Mass", inertia.mass)
    network.track("Center of Gravity", inertia.center_of_gravity[0])
    network.track("Pitch Inertia", inertia.inertia[1, 1])

    solver = Transient(network)
    results = {}

    # Stopping at each time puts a point exactly there
    for time in TIMES:
        solver.solve(dt=0.02, t_final=time, accuracy=ACCURACY, history="tracked")
        results[time] = read_fulldof(layout, body, inertia)

    return results


def read_fulldof(layout, body, inertia):

    # RocketPy follows the center of gravity of the dry rocket, and FullDOF follows the nose tip
    R = rotation_matrix(body.attitude.value / np.linalg.norm(body.attitude.value))
    center = np.array([layout.center_of_gravity[0].value, 0.0, 0.0])

    return {
        "Position [m]": body.position.value + R @ center,
        "Velocity [m/s]": body.velocity.value + R @ np.cross(body.angular_velocity.value, center),
        "Nose Direction": R[:, 0],
        "Angular Velocity [rad/s]": body.angular_velocity.value,
        "Mass [kg]": inertia.mass.value,
        "Center of Gravity [m]": inertia.center_of_gravity[0].value,
        "Pitch Inertia [kg m2]": inertia.inertia[1, 1].value,
    }


# ============================================================================
# Comparison
# ============================================================================

def compare(name, drag, lift, wind):

    layout = Layout("Layout", Network("Dry Rocket"), LAYOUT_MAP, BILL_OF_MATERIALS)

    environment, rocket = make_rocketpy(layout, drag, lift, wind)
    flight = fly_rocketpy(environment, rocket, layout)
    results = fly_fulldof(environment, rocket, drag, lift, wind)

    table = Table(title=name, header_style="bold")
    table.add_column(escape("Time [s]"), justify="right")
    table.add_column("")
    table.add_column("RocketPy", justify="right")
    table.add_column("FullDOF", justify="right")
    table.add_column("Difference", justify="right")

    for time in TIMES:

        theirs = read_rocketpy(flight, rocket, time)
        ours = results[time]

        for i, label in enumerate(theirs):
            a, b = np.atleast_1d(theirs[label]), np.atleast_1d(ours[label])
            table.add_row(
                f"{time:g}" if i == 0 else "",
                escape(label),
                "  ".join(f"{value:.5f}" for value in a),
                "  ".join(f"{value:.5f}" for value in b),
                f"{np.linalg.norm(a - b):.1e}",
                end_section=i == len(theirs) - 1,
            )

    console = Console()
    console.width = max(console.width, 140)
    console.print(table)


if __name__ == "__main__":

    if READ_STEP_FILE:
        LayoutGenerator(STEP_FILE, LAYOUT_MAP, containers=[path.split("/")[-1] for path in GRAINS])

    compare("No Air", drag=False, lift=False, wind=False)
    compare("Drag", drag=True, lift=False, wind=False)
    compare("Full", drag=True, lift=True, wind=True)
