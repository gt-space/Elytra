import h5py
import numpy as np
from scipy.interpolate import interpn
from fullflow import (
    Map,
    State,
    StateArray,
)
from spaceshot import (
    Earth,
    Gravity,
    Location,
)

import CONFIGURATION as CONFIG
from Vehicle import (
    Vehicle,
    TERRAIN_MAP,
    CG_POSITION,
    POSITION_ECEF,
    POSITION_ECI,
    VELOCITY,
    EARTH_RATE_LAUNCH,
    LATITUDE,
    LONGITUDE,
    ALTITUDE,
    ALTITUDE_RATE,
    TERRAIN_HEIGHT,
    HEIGHT_ABOVE_TERRAIN,
    AMBIENT_PRESSURE,
    AMBIENT_TEMPERATURE,
    AMBIENT_DENSITY,
    AMBIENT_SPEED_OF_SOUND,
    ATMOSPHERE_REALIZATION,
    GRAVITY,
    WIND_VELOCITY,
    WIND_REALIZATION,
)


# ---- Launch Site ---- #
PAD_HEIGHT = float(interpn(
    (
        TERRAIN_MAP.read(f"{CONFIG.TERRAIN_GROUP}/axes/latitude"),
        TERRAIN_MAP.read(f"{CONFIG.TERRAIN_GROUP}/axes/longitude"),
    ),
    TERRAIN_MAP.read(f"{CONFIG.TERRAIN_GROUP}/outputs/height"),
    [[CONFIG.LATITUDE, CONFIG.LONGITUDE]],
)[0])

VehicleEarth = Earth(
    "Earth",
    Vehicle,
    latitude=CONFIG.LATITUDE,
    longitude=CONFIG.LONGITUDE,
    height=PAD_HEIGHT,
    rotation_rate=7.292115e-5 if CONFIG.EARTH_ROTATION else 0.0,
    angular_velocity=EARTH_RATE_LAUNCH,
)


# ---- Location ---- #
# East, north and up at the vehicle, in launch axes. The two are the same on the pad.
LOCAL_TO_LAUNCH = StateArray([[State(float(i == j)) for j in range(3)] for i in range(3)])

VehicleLocation = Location(
    "Location",
    Vehicle,
    earth=VehicleEarth,
    position=CG_POSITION,
    latitude=LATITUDE,
    longitude=LONGITUDE,
    altitude=ALTITUDE,
    local_to_launch=LOCAL_TO_LAUNCH,
)

UP_X, UP_Y, UP_Z = LOCAL_TO_LAUNCH[:, 2]
ALTITUDE_RATE <<= UP_X * VELOCITY[0] + UP_Y * VELOCITY[1] + UP_Z * VELOCITY[2]


# ---- Inertial Position ---- #
# ECI shares ECEF's origin and +Z axis, and lines up with it at launch (t = 0).
def ecef_to_eci_matrix(time, earth_rate):
    """Rotation from ECEF to ECI, with time in seconds since launch."""
    sine, cosine = np.sin(earth_rate * time), np.cos(earth_rate * time)

    return np.array([
        [cosine, -sine, 0.0],
        [  sine, cosine, 0.0],
        [   0.0,   0.0, 1.0],
    ])


ROTATION_ECEF_TO_ECI = State()
ROTATION_ECEF_TO_ECI <<= lambda: ecef_to_eci_matrix(Vehicle.time.value, VehicleEarth.rotation_rate.value)

POSITION_ECEF <<= VehicleEarth.site + VehicleEarth.launch_to_earth @ CG_POSITION
POSITION_ECI <<= ROTATION_ECEF_TO_ECI @ POSITION_ECEF


# ---- Gravity ---- #
VehicleGravity = Gravity(
    "Gravity",
    Vehicle,
    earth=VehicleEarth,
    position=CG_POSITION,
    gravity=GRAVITY,
)


# ---- Where to Look in a Map ---- #
def place_in(filename, group):
    """The latitude and longitude of the vehicle. Past the edge of the map, this is the nearest place that it has."""

    with h5py.File(filename) as file:
        axes = file[group]["axes"]

        return {
            name: place.clip(float(axes[name][0]), float(axes[name][-1]))
            for name, place in (("latitude", LATITUDE), ("longitude", LONGITUDE))
        }


# ---- Atmosphere ---- #
Atmosphere = Map.from_hdf5(
    "Atmosphere",
    Vehicle,
    CONFIG.ATMOSPHERE_MAP,
    group=ATMOSPHERE_REALIZATION,
    inputs={
        "altitude": ALTITUDE,
        **place_in(CONFIG.ATMOSPHERE_MAP, CONFIG.ATMOSPHERE_GROUP),
    },
    extrapolate=False,
)

AMBIENT_PRESSURE <<= Atmosphere.pressure
AMBIENT_TEMPERATURE <<= Atmosphere.temperature
AMBIENT_DENSITY <<= Atmosphere.density
AMBIENT_SPEED_OF_SOUND <<= Atmosphere.speed_of_sound


# ---- Wind ---- #
Wind = Map.from_hdf5(
    "Wind",
    Vehicle,
    CONFIG.WIND_MAP,
    group=WIND_REALIZATION,
    inputs={
        "altitude": ALTITUDE,
        **place_in(CONFIG.WIND_MAP, CONFIG.WIND_GROUP),
    },
    extrapolate=False,
)

# The map gives the wind toward east, north and up, at the vehicle
WIND_VELOCITY <<= LOCAL_TO_LAUNCH @ StateArray([Wind.wind_east, Wind.wind_north, Wind.wind_up])


# ---- Terrain ---- #
Terrain = Map.from_hdf5(
    "Terrain",
    Vehicle,
    CONFIG.TERRAIN_MAP,
    group=CONFIG.TERRAIN_GROUP,
    inputs=place_in(CONFIG.TERRAIN_MAP, CONFIG.TERRAIN_GROUP),
    extrapolate=False,
)

TERRAIN_HEIGHT <<= Terrain.height
HEIGHT_ABOVE_TERRAIN <<= ALTITUDE - TERRAIN_HEIGHT
