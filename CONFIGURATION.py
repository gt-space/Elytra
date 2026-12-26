from scipy.constants import (
    atmosphere,
    inch,
    liter,
    psi,
)


# ============================================================================
# Simulation
# ============================================================================

NAME                    = "Elytra"
DT                      = 0.02
T_FINAL                 = 200
ACCURACY                = None      # such as 1e-5, which is slower and closer
FILENAME                = "Flight"
VERBOSE                 = True
STATISTICS              = True
APOGEE                  = True      # stop there


# ============================================================================
# Files
# ============================================================================

STEP_FILE               = "Resources/ELYTRA.step"
CONTAINERS              = ["COPV Volume", "Oxidizer Tank Volume", "Fuel Tank Volume"]     # empty space in the CAD, and not parts

LAYOUT_MAP              = "Resources/LAYOUT_MAP.h5"
BILL_OF_MATERIALS       = "Resources/BILL_OF_MATERIALS.csv"

AERODYNAMICS_MAP        = "Resources/AERODYNAMICS_MAP.h5"

FLUIDS_MAP              = "Resources/FLUIDS_MAP.h5"
OXIDIZER_GROUP          = "oxygen"
FUEL_GROUP              = "fuel"
PRESSURANT_GROUP        = "pressurant"

ENGINE_MAP              = "Resources/ENGINE_MAP.h5"
ENGINE_GROUP            = "engine"

ATMOSPHERE_MAP          = "Resources/ATMOSPHERE_MAP.h5"
ATMOSPHERE_GROUP        = "atmosphere"

TERRAIN_MAP             = "Resources/TERRAIN_MAP.h5"
TERRAIN_GROUP           = "terrain"


# ============================================================================
# Unmodeled Mass
# ============================================================================

# Extra wiring, harnesses, adhesives and fasteners in the avionics bay. This is a guess.
AVIONICS_UNMODELED_MASS     = 2.0
AVIONICS_UNMODELED_POSITION = [-1.73, 0.0, 0.0]     # the middle of the avionics bay


# ============================================================================
# Launch
# ============================================================================

# ---- Location ---- #
LATITUDE                = 40.869075
LONGITUDE               = -119.113158
EARTH_ROTATION          = True


# ---- Body Frame ---- #
# The origin is the tip of the nose, and +X goes out of it
BODY_AXIS               = [1.0, 0.0, 0.0]


# ---- Dry Center of Gravity at the Start ---- #
POSITION                = [0.0, 0.0, 0.0]
QUATERNION              = [0.5**0.5, 0.0, -0.5**0.5, 0.0]   # straight up
GROUND_SUPPORT_ACTIVE   = 1.0


# ============================================================================
# Fluids
# ============================================================================

# ---- Pressurization ---- #
COPV_PRESSURE           = 3136.8638151333735 * psi
COPV_TEMPERATURE        = 298.15

OX_TANK_PRESSURE        = 343.77369702414484 * psi
FUEL_TANK_PRESSURE      = 361.69760468420475 * psi

OX_COLLAPSE_FACTOR      = 1.4
FUEL_COLLAPSE_FACTOR    = 1.1

OX_LO_FLOW_AREA         = 0.010647 * inch**2
FUEL_LO_FLOW_AREA       = 0.005271 * inch**2

OX_HI_FLOW_AREA         = 0.019545 * inch**2
FUEL_HI_FLOW_AREA       = 0.009375 * inch**2

OX_RELIEF_CDA           = 0.08942 * inch**2
FUEL_RELIEF_CDA         = 0.07690 * inch**2

OX_RELIEF_PRESSURE      = 450.0 * psi
FUEL_RELIEF_PRESSURE    = 650.0 * psi


# ---- Feed System ---- #
OX_PROPELLANT_MASS      = 215.7980907391658
FUEL_PROPELLANT_MASS    = 93.1249687554799

OX_REFERENCE_DENSITY    = 1096.8270100753948
FUEL_REFERENCE_DENSITY  = 808.1818074827916

OX_TANK_LIQUID_VOLUME   = OX_PROPELLANT_MASS / OX_REFERENCE_DENSITY
FUEL_TANK_LIQUID_VOLUME = FUEL_PROPELLANT_MASS / FUEL_REFERENCE_DENSITY

OX_TANK_TEMPERATURE     = 100.0
FUEL_TANK_TEMPERATURE   = 298.15

OX_ULLAGE_TEMPERATURE   = 293.0
FUEL_ULLAGE_TEMPERATURE = 298.15

OX_SYSTEM_CDA           = 0.664744509 * inch**2
FUEL_SYSTEM_CDA         = 0.276636949 * inch**2


# ============================================================================
# Engine
# ============================================================================

# ---- Injector ---- #
OX_INJECTOR_CDA         = 0.44347826996038603 * inch**2
FUEL_INJECTOR_CDA       = 0.23759267960333802 * inch**2

OX_INJECTOR_MANIFOLD_PRESSURE   = atmosphere
FUEL_INJECTOR_MANIFOLD_PRESSURE = atmosphere


# ---- Chamber ---- #
CHAMBER_PRESSURE        = atmosphere


# ---- Nozzle ---- #
THROAT_AREA             = 17.848175390806922 * inch**2
EXPANSION_RATIO         = 5.011522413650699
NFZ                     = 2     # 0: equilibrium, 1: frozen from the chamber, 2: frozen from the throat
NOZZLE_POSITION_BODY    = [-9.504864549237215, 0.0, 0.0]
NOZZLE_DIRECTION_BODY   = [1.0, 0.0, 0.0]


# ---- Efficiencies ---- #
ETA_CSTAR               = 0.90
ETA_CF                  = 0.95


# ============================================================================
# Controls
# ============================================================================

# ---- Startup ---- #
MAIN_VALVE_OPEN_TIME    = 0.1
OMV_STATE               = 0.0
FMV_STATE               = 0.0


# ---- Shutdown ---- #
OX_SHUTDOWN_VOLUME      = 0.5 * liter
FUEL_SHUTDOWN_VOLUME    = 0.5 * liter


# ---- Bang Bang ---- #
OX_TANK_PRESSURE_SETPOINT   = OX_TANK_PRESSURE
FUEL_TANK_PRESSURE_SETPOINT = FUEL_TANK_PRESSURE

OX_BANG_BANG_STATE      = 0.0
FUEL_BANG_BANG_STATE    = 0.0
BANG_BANG_UPPER_LIMIT   = 2.0 * psi
BANG_BANG_LOWER_LIMIT   = 3.0 * psi


# ---- Switch Valves ---- #
FUEL_SWITCH_PRESSURE    = 2500.0 * psi
OX_SWITCH_PRESSURE      = 2500.0 * psi


# ============================================================================
# Monte Carlo
# ============================================================================

MONTE_CARLO_SAMPLES     = 20
MONTE_CARLO_WORKERS     = 4     # Use 1 to run in the current process
MONTE_CARLO_SEED        = 42
MONTE_CARLO_FILENAME    = "Dispersion.h5"
