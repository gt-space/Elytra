"""The aerodynamic coefficients that both simulations use."""

import numpy as np


MACHS                   = np.linspace(0.0, 8.0, 801)
DRAG_COEFFICIENTS       = 0.45 + 0.25 * np.exp(-((MACHS - 1.1) / 0.25) ** 2)
POWER_ON_CREDITS        = 0.05 + 0.04 * np.exp(-((MACHS - 1.1) / 0.30) ** 2)   # less drag while the engine fires
MAXIMUM_ANGLE           = np.radians(15.0)


def drag_coefficient(mach, total_angle_of_attack, power_on):
    """Along the rocket, and on its cross section. It is what AxialForce has, for RocketPy to use."""

    coefficient = np.interp(mach, MACHS, DRAG_COEFFICIENTS) - power_on * np.interp(mach, MACHS, POWER_ON_CREDITS)
    cosine = np.cos(total_angle_of_attack)
    limit = np.cos(MAXIMUM_ANGLE)

    return coefficient * (1.0 / cosine**2 if cosine >= limit else cosine / limit**3)


def lift_tables(rocket):
    """Where the nose and the fins of a RocketPy rocket push, and how hard at each Mach number."""

    stations = []
    slopes = []

    for surface, _ in rocket.aerodynamic_surfaces:
        stations.append(rocket.center_of_dry_mass_position + rocket.surfaces_cp_to_cdm[surface].z)
        slopes.append([surface.clalpha(mach) for mach in MACHS])

    return np.array(stations), np.array(slopes).T
