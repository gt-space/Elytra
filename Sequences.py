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
    GUIDES_ON_RAIL,
    GUIDE_POP_DURATION,
    GUIDE_POP_TIMES,
    GUIDES_POPPING_OFF,
    RAIL_LEFT,
    RAIL_FRICTION_FORCE,
    THRUST,
    WET_MASS,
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

def GroundSupport(t, thrust, mass, friction, support_state):
    """Lets go when the thrust can lift the vehicle."""
    if t >= CONFIG.MAIN_VALVE_OPEN_TIME and thrust > 9.81 * mass + friction: return 0.0
    return support_state


GroundSupportRelease = Sequence(
    "Ground Support Release",
    Vehicle,
    target=GROUND_SUPPORT_ACTIVE,
    function=GroundSupport,
    inputs=[THRUST, WET_MASS, RAIL_FRICTION_FORCE, GROUND_SUPPORT_ACTIVE],
    event=True,
)


# ============================================================================
# Launch Rail
# ============================================================================

def OnRail(t, rail_left, pop_time, on_rail):
    """A guide is on the rail until it reaches the end, or pops off."""
    if rail_left <= 0.0 or t >= pop_time: return 0.0
    return on_rail


def PopOff(t, pop_time):
    """1 for the instant that a guide pops off, and 0 otherwise."""
    if pop_time <= t < pop_time + GUIDE_POP_DURATION: return 1.0
    return 0.0


for guide in range(len(CONFIG.RAIL_GUIDES)):

    Sequence(
        f"Rail Guide {guide + 1}",
        Vehicle,
        target=GUIDES_ON_RAIL[guide],
        function=OnRail,
        inputs=[RAIL_LEFT[guide], GUIDE_POP_TIMES[guide], GUIDES_ON_RAIL[guide]],
        event=True,
    )

    Sequence(
        f"Rail Guide {guide + 1} Pop Off",
        Vehicle,
        target=GUIDES_POPPING_OFF[guide],
        function=PopOff,
        inputs=[GUIDE_POP_TIMES[guide]],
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
