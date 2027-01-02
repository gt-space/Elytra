"""
Atmosphere and wind around the pad, from openatm: the mean, and random versions of each.

Run: python3 -m Generators.AtmosphereMapGenerator

It needs the terrain map, for the height of the pad. The first run downloads 327 MB of climatology.
"""

from datetime import datetime, timedelta, timezone
from pathlib import Path
from zoneinfo import ZoneInfo

import h5py
import numpy as np
from scipy.interpolate import interpn

import CONFIGURATION as CONFIG
from .MapData import write_maps
from .TerrainMapGenerator import HALF_WIDTH, geoid_height, map_box


# ---- Launch Time ---- #
TIMEZONE = "America/Los_Angeles"
LAUNCH_TIME = (2027, 5, 27, 8, 0, 0)    # year, month, day, hour, minute, second

# ---- Random Versions ---- #
ATMOSPHERE_REALIZATIONS = 100
WIND_REALIZATIONS = 500
SEED = 0

# ---- Map Settings ---- #
# GitHub takes files of up to 100 MB, and the wind map is the largest
ALTITUDE = np.r_[0.0:50000.0:100.0, 50000.0:150001.0:500.0]     # [m]
RESOLUTION = 1.0            # largest step of latitude and longitude [deg]
MODEL_TOP = 200000.0        # [m]. Changing it changes every random version.

# ---- Space Weather ---- #
SPACE_WEATHER = "auto"  # "auto" or "assumed"
F107 = 150.0
F107A = 150.0
AP = 4.0
HISTORICAL_DATA_DELAY = timedelta(days=45)

ATMOSPHERE_OUTPUTS = ("pressure", "temperature", "density", "speed_of_sound", "dynamic_viscosity")
WIND_OUTPUTS = ("wind_east", "wind_north", "wind_up")
WIND_PRECISION = 1.0 / 128.0  # m/s; rounding nearly halves the file



def launch_time_utc():
    return datetime(*LAUNCH_TIME, tzinfo=ZoneInfo(TIMEZONE)).astimezone(timezone.utc)



def space_weather(utc_time, SpaceWeather):
    if SPACE_WEATHER not in ("auto", "assumed"):
        raise ValueError('SPACE_WEATHER must be "auto" or "assumed".')

    if SPACE_WEATHER == "auto" and utc_time < datetime.now(timezone.utc) - HISTORICAL_DATA_DELAY:
        try:
            weather = SpaceWeather.from_date(utc_time)
        except Exception as error:
            raise RuntimeError(
                "Historical solar indices were unavailable. Check your internet "
                'connection and pymsis cache, or set SPACE_WEATHER = "assumed".'
            ) from error
        source = "historical observations"
    else:
        # Future (and recent) launches cannot have a complete observed
        # centered 81-day solar-flux average; use the configured scenario.
        weather = SpaceWeather(float(F107), float(F107A), float(AP))
        source = "configured assumptions"

    indices = np.array([weather.f107, weather.f107a, *weather.ap_array()], dtype=float)
    if not np.isfinite(indices).all() or indices.min() < 0:
        raise ValueError("Invalid F10.7 or Ap space-weather indices.")
    return weather, source



def pad_height_above_ellipsoid():
    root = Path(__file__).resolve().parents[1]
    with h5py.File(root / CONFIG.TERRAIN_MAP, "r") as file:
        terrain = file[CONFIG.TERRAIN_GROUP]
        return float(interpn(
            (terrain["axes/latitude"][:], terrain["axes/longitude"][:]),
            terrain["outputs/height"][:],
            [[CONFIG.LATITUDE, CONFIG.LONGITUDE]],
        )[0])



def horizontal_axis(lower, pad, upper):
    """From one edge of the map to the other, with the pad exactly on a point."""
    def span(start, stop):
        return np.linspace(start, stop, max(2, int(np.ceil((stop - start) / RESOLUTION)) + 1))

    return np.concatenate([span(lower, pad), span(pad, upper)[1:]])



def map_outputs(atmosphere, names):
    outputs = {}
    for name in names:
        values = getattr(atmosphere, name)
        if not np.isfinite(values).all() or (name in ATMOSPHERE_OUTPUTS and np.any(values <= 0.0)):
            raise ValueError(f"openatm produced invalid {name} values.")
        if name in WIND_OUTPUTS:
            values = np.round(values / WIND_PRECISION) * WIND_PRECISION
        outputs[name] = values.astype(np.float32)  # single precision compresses to half the size
    return outputs



def generate():
    try:
        import openatm
        from openatm import Atmosphere, Site, SpaceWeather
    except ImportError as error:
        raise RuntimeError(
            "Atmosphere map generation requires openatm (python -m pip install openatm), "
            "or use the ATMOSPHERE_MAP.h5 and WIND_MAP.h5 that are already there."
        ) from error

    # filename, group, outputs, realizations
    products = [
        (CONFIG.ATMOSPHERE_MAP, "atmosphere", ATMOSPHERE_OUTPUTS, ATMOSPHERE_REALIZATIONS),
        (CONFIG.WIND_MAP, "wind", WIND_OUTPUTS, WIND_REALIZATIONS),
    ]

    utc_time = launch_time_utc()
    weather, solar_source = space_weather(utc_time, SpaceWeather)

    south, north, west, east = map_box(CONFIG.LATITUDE, CONFIG.LONGITUDE, HALF_WIDTH)
    pad_height = pad_height_above_ellipsoid()
    geoid = float(geoid_height([CONFIG.LATITUDE], [CONFIG.LONGITUDE])[0, 0])

    latitude = horizontal_axis(south, CONFIG.LATITUDE, north)
    longitude = horizontal_axis(west, CONFIG.LONGITUDE, east)

    pad = Site(
        "launch pad",
        float(CONFIG.LATITUDE),
        float(CONFIG.LONGITUDE),
        pad_height - geoid,  # height above mean sea level
    )

    # openatm uses the climatology of the launch site closest to the pad
    def atmosphere(realization=None):
        return Atmosphere(
            ALTITUDE - geoid,
            latitude,
            longitude,
            utc_time,
            realization,
            space_weather=weather,
            site=pad,
            top_km=(MODEL_TOP - geoid) / 1000.0,
        )

    mean = atmosphere()

    print(f"Launch time (UTC): {utc_time.isoformat()}")
    print(f"Space weather: {solar_source} (F107={weather.f107:g}, F107A={weather.f107a:g}, Ap={weather.ap_array()[0]:g})")
    print(f"Atmosphere: openatm {openatm.__version__}, climatology {mean.climatology}")
    print(f"Pad: {pad_height:.1f} m ellipsoidal, geoid {geoid:+.2f} m")
    print(f"Grid: {len(ALTITUDE)} x {len(latitude)} x {len(longitude)}, mean, {ATMOSPHERE_REALIZATIONS} atmospheres and {WIND_REALIZATIONS} winds")

    metadata = {
        "model": f"openatm {openatm.__version__}",
        "climatology": mean.climatology,
        "launch_utc": utc_time.isoformat(),
        "latitude_geodetic_deg": float(CONFIG.LATITUDE),
        "longitude_geodetic_deg": float(CONFIG.LONGITUDE),
        "altitude_reference": "WGS84 ellipsoid",
        "pad_height_m": pad_height,
        "geoid_height_m": geoid,
        "below_pad": "surface values held",
        "wind_frame": "east, north, up (launch frame X, Y, Z)",
        "solar_source": solar_source,
        "pressure_units": "Pa",
        "temperature_units": "K",
        "density_units": "kg/m^3",
        "speed_of_sound_units": "m/s",
        "dynamic_viscosity_units": "Pa*s",
        "wind_units": "m/s",
    }

    def space_weather_metadata(sw):
        return {
            "f107_previous_day": float(sw.f107),
            "f107a_centered_81_day": float(sw.f107a),
            "ap_indices": [float(ap) for ap in sw.ap_array()],
        }

    axes = [
        ("altitude", ALTITUDE, "m"),
        ("latitude", latitude, "deg"),
        ("longitude", longitude, "deg"),
    ]
    # Atmosphere i and wind i share a seed, so together they are one consistent day
    seeds = np.random.SeedSequence(SEED).generate_state(max(count for *_, count in products))

    maps = {filename: {} for filename, *_ in products}
    for number, seed in enumerate([None, *(int(seed) for seed in seeds)]):
        result = mean if number == 0 else atmosphere(seed)
        for filename, group, names, realizations in products:
            if number > realizations:
                continue
            maps[filename][group if number == 0 else f"{group}_{number:04d}"] = (axes, map_outputs(result, names), {
                **metadata,
                **space_weather_metadata(result.space_weather),
                "realization": number,
                "realizations": realizations,
                "realization_seed": seed,
                "master_seed": SEED,
            })

    root = Path(__file__).resolve().parents[1]
    for filename, *_ in products:
        write_maps(root / filename, maps[filename], drop=lambda name: True)
        print(f"Wrote {root / filename}")
    return [root / filename for filename, *_ in products]


if __name__ == "__main__":
    generate()
