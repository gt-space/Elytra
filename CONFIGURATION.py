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
ADAPTIVE                = None  #TODO(saaketh) Set to 1e-4 later
FILENAME                = "Flight"
VERBOSE                 = False
STATISTICS              = False
APOGEE                  = True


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

WIND_MAP                = "Resources/WIND_MAP.h5"
WIND_GROUP              = "wind_0336"

TERRAIN_MAP             = "Resources/TERRAIN_MAP.h5"
TERRAIN_GROUP           = "terrain"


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


# ---- Ground Support ---- #
GROUND_SUPPORT_ACTIVE   = 1.0


# ---- Launch Rail ---- #
# It sets where the vehicle starts and points. The launch frame is east, north and up, and the ground is at zero.
RAIL_BASE               = [0.0, 0.0, 0.0]
RAIL_ELEVATION          = 90.0      # above the horizon [deg]
RAIL_AZIMUTH            = 90.0      # heading that it tilts toward, clockwise from north [deg]
RAIL_LENGTH             = 15.0
RAIL_START              = 9.5       # from the base to the nose tip, at the start
RAIL_GUIDES             = [[-9.0, -0.16, 0.0], [-5.0, -0.16, 0.0]]      # any number of them, from the nose tip. TODO: placeholders
RAIL_FRICTION_FORCE     = 0.0       # [N]

# Each guide pops off at its own time. It gives the vehicle an instant kick, and its mass is gone.
GUIDE_MASSES            = [0.0, 0.0]                            # on top of the bill of materials [kg]
GUIDE_POP_TIMES         = [1.5, 1.5]                            # in the flight [s]. TODO: placeholders
GUIDE_POP_IMPULSES      = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]    # body frame [N*s]


# ---- Fins ---- #
# Fin 1 points along +y, fin 2 along +z, fin 3 along -y and fin 4 along -z
FIN_PIVOTS              = [[-9.261, 0.147, 0.0], [-9.261, 0.0, 0.147], [-9.261, -0.147, 0.0], [-9.261, 0.0, -0.147]]     # middle of the root
FIN_ROTATIONS           = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]   # about x, y and z [deg]
FIN_DISPLACEMENTS       = [[0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0], [0.0, 0.0, 0.0]]


# ============================================================================
# Fluids
# ============================================================================

# ---- Pressurization ---- #
COPV_PRESSURE           = 3136.8638151333735 * psi
COPV_TEMPERATURE        = 298.15

OX_TANK_PRESSURE        = 339.97454722140264 * psi
FUEL_TANK_PRESSURE      = 358.5550089417706 * psi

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
OX_INJECTOR_CDA         = 0.4113111131656191 * inch**2
FUEL_INJECTOR_CDA       = 0.22914951333600578 * inch**2

OX_INJECTOR_MANIFOLD_PRESSURE   = atmosphere
FUEL_INJECTOR_MANIFOLD_PRESSURE = atmosphere


# ---- Chamber ---- #
CHAMBER_PRESSURE        = atmosphere


# ---- Nozzle ---- #
THROAT_AREA             = 16.724788659038847 * inch**2
EXPANSION_RATIO         = 4.54165334074429
NFZ                     = 2     # 0: equilibrium, 1: frozen from the chamber, 2: frozen from the throat
NOZZLE_POSITION_BODY    = [-9.424937408985205, 0.0, 0.0]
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
OX_SHUTDOWN_VOLUME      = 0.01 * liter
FUEL_SHUTDOWN_VOLUME    = 0.01 * liter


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
