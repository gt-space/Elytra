# ============================================================================
# Launch
# ============================================================================

# ---- Location ---- #
LATITUDE                = 40.87     # [deg]
LONGITUDE               = -119.11   # [deg]
ELEVATION               = 1200.0    # [m]

# The Earth is flat in RocketPy, so gravity always pulls the same way. With this, it does in spaceshot
# too. Turn it off to see what a round Earth changes.
FLAT_EARTH              = True


# ---- Wind ---- #
WIND                    = [6.0, -3.0, 0.0]      # toward the east, north and up [m/s]


# ---- Start ---- #
# There is no launch rail in either one, so the rocket is already flying
HEIGHT                  = 10.0                  # of the nose tip above the ground [m]
SPEED                   = 40.0                  # along the rocket [m/s]
INCLINATION             = 85.0                  # above the horizon, toward the east [deg]
ANGULAR_VELOCITY        = [0.0, 0.05, -0.03]    # about the body axes [rad/s]


# ============================================================================
# Staging
# ============================================================================

SEPARATION_TIME         = 5.0                   # [s]
STAGING_TIMES           = [3.8, 5.0, 6.0, 10.0, 15.0]


# ============================================================================
# Random Flights
# ============================================================================

SAMPLES                 = 10
SEED                    = 42
WORKERS                 = 2
FILENAME                = "Dispersion.h5"


# ============================================================================
# Solvers
# ============================================================================

DT                      = 0.1       # the largest step of spaceshot [s]. It takes smaller ones where it has to.
SPACESHOT_ACCURACY      = 1e-6
ROCKETPY_TOLERANCE      = 1e-9

# RocketPy has the wrong mass flow for a liquid rocket with propellant left over. Turn this off to
# see what that does.
FIX_ROCKETPY_MASS_FLOW  = True


# ============================================================================
# Files
# ============================================================================

# Makes every layout map again from its STEP file. This needs build123d.
READ_STEP_FILES         = False
