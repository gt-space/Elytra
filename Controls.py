from fullflow import (
    Sequence,
)

import CONFIGURATION as CONFIG
from Vehicle import (
    Vehicle,
    COPV_PRESSURE,
    OX_ULLAGE_PRESSURE,
    FUEL_ULLAGE_PRESSURE,
    OX_BANG_BANG_STATE,
    FUEL_BANG_BANG_STATE,
    OX_SWITCH_STATE,
    FUEL_SWITCH_STATE,
)


# ============================================================================
# Bang Bang
# ============================================================================

def BangBang(t, pressure, bang_bang_state,
             set_pressure, upper_limit, lower_limit):
    if pressure > set_pressure + upper_limit: return 0.0
    if pressure < set_pressure - lower_limit: return 1.0
    return bang_bang_state


OxBangBang = Sequence(
    "Ox Bang Bang",
    Vehicle,
    target=OX_BANG_BANG_STATE,
    function=BangBang,
    inputs=[OX_ULLAGE_PRESSURE,
            OX_BANG_BANG_STATE,
            CONFIG.OX_TANK_PRESSURE_SETPOINT,
            CONFIG.BANG_BANG_UPPER_LIMIT,
            CONFIG.BANG_BANG_LOWER_LIMIT],
    event=True
)

FuelBangBang = Sequence(
    "Fuel Bang Bang",
    Vehicle,
    target=FUEL_BANG_BANG_STATE,
    function=BangBang,
    inputs=[FUEL_ULLAGE_PRESSURE,
            FUEL_BANG_BANG_STATE,
            CONFIG.FUEL_TANK_PRESSURE_SETPOINT,
            CONFIG.BANG_BANG_UPPER_LIMIT,
            CONFIG.BANG_BANG_LOWER_LIMIT],
    event=True
)


# ============================================================================
# Switch Valves
# ============================================================================

def SwitchValves(t, pressure, switch_pressure):
    if pressure < switch_pressure: return 1.0
    return 0.0

OxSwitchCondition = Sequence(
    "Ox Switch Valve Condition",
    Vehicle,
    target=OX_SWITCH_STATE,
    function=SwitchValves,
    inputs=[COPV_PRESSURE,
            CONFIG.OX_SWITCH_PRESSURE],
    event=True
)

FuelSwitchCondition = Sequence(
    "Fuel Switch Valve Condition",
    Vehicle,
    target=FUEL_SWITCH_STATE,
    function=SwitchValves,
    inputs=[COPV_PRESSURE,
            CONFIG.FUEL_SWITCH_PRESSURE],
    event=True
)
