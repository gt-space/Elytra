from fullflow import (
    Sequence,
    State,
)

import CONFIGURATION as CONFIG
from Vehicle import (
    Vehicle,
    OMV_STATE,
    FMV_STATE,
    GROUND_SUPPORT_ACTIVE,
    OX_TANK_LIQUID_VOLUME,
    FUEL_TANK_LIQUID_VOLUME,
    ALTITUDE_RATE,
)


# ============================================================================
# Main Valves
# ============================================================================

if not 0.0 < CONFIG.MAIN_VALVE_OPEN_TIME < CONFIG.T_FINAL:
    raise ValueError("MAIN_VALVE_OPEN_TIME must be inside the transient interval")


def MainValve(t, ox_volume, fuel_volume, valve_state):
    """Opens at startup, and closes when either propellant is low."""
    if ox_volume <= CONFIG.OX_SHUTDOWN_VOLUME or fuel_volume <= CONFIG.FUEL_SHUTDOWN_VOLUME: return 0.0
    if t >= CONFIG.MAIN_VALVE_OPEN_TIME: return 1.0
    return valve_state


OxMainValve = Sequence(
    "Ox Main Valve",
    Vehicle,
    target=OMV_STATE,
    function=MainValve,
    inputs=[OX_TANK_LIQUID_VOLUME, FUEL_TANK_LIQUID_VOLUME, OMV_STATE],
    event=True,
)

FuelMainValve = Sequence(
    "Fuel Main Valve",
    Vehicle,
    target=FMV_STATE,
    function=MainValve,
    inputs=[OX_TANK_LIQUID_VOLUME, FUEL_TANK_LIQUID_VOLUME, FMV_STATE],
    event=True,
)


# ============================================================================
# Ground Support
# ============================================================================

def GroundSupport(t, support_state):
    """Lets go when the main valves open."""
    if t >= CONFIG.MAIN_VALVE_OPEN_TIME: return 0.0
    return support_state


GroundSupportRelease = Sequence(
    "Ground Support Release",
    Vehicle,
    target=GROUND_SUPPORT_ACTIVE,
    function=GroundSupport,
    inputs=[GROUND_SUPPORT_ACTIVE],
    event=True,
)


# ============================================================================
# Apogee
# ============================================================================

APOGEE_STATE = State(0.0)


def DetectApogee(t, altitude_rate, state):
    """0 on the pad, 0.5 on the way up, and 1 at apogee."""
    if state == 0.0 and altitude_rate > 0.1: return 0.5
    if state == 0.5 and altitude_rate <= 0.0: return 1.0
    return state


if CONFIG.APOGEE:
    ApogeeSequence = Sequence(
        "Apogee Sequence",
        Vehicle,
        target=APOGEE_STATE,
        function=DetectApogee,
        inputs=[ALTITUDE_RATE, APOGEE_STATE],
        event=True,
    )

    ApogeeSequence.abort(APOGEE_STATE, message="Apogee reached")
