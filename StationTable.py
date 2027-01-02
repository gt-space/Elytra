import h5py
import numpy as np
from fullflow import (
    Component,
    Network,
    State,
)


class StationTable(Component):
    """Coefficients at every station of the body, from one group of the aerodynamics map.

    The group has normal and axial, over Mach number, angle of attack and station. The normal one is at
    the angle of attack of each station, and the axial one at that of the whole vehicle. An angle past
    the end of the table uses the last one."""

    def __init__(
        self,
        name: str,
        network: Network,
        map_file: str,
        group: str,
        mach_number: State,
        station_angle_of_attack: State,
        angle_of_attack: State,
        normal: State = None,
        axial: State = None,
    ):
        self.setup()

        with h5py.File(map_file, "r") as file:
            self._machs = file[f"{group}/axes/mach"][()]
            self._angles = file[f"{group}/axes/angle_of_attack"][()]
            normal_table = file[f"{group}/outputs/normal"][()]
            axial_table = file[f"{group}/outputs/axial"][()]

        # Every station at every Mach number is laid end to end, each with its angles moved along by the
        # ones before it. One interpolation then finds all the stations, which is much faster.
        machs, _, stations = normal_table.shape
        last = self._angles[-1]
        self._station_start = 2.0 * last * np.arange(stations)
        self._mach_start = 2.0 * last * stations * np.arange(machs)
        self._all_angles = (self._mach_start[:, None, None] + self._station_start[:, None] + self._angles).ravel()
        self._all_normal = normal_table.transpose(0, 2, 1).ravel()

        # One row for each Mach number and angle
        self._axial = axial_table.reshape(-1, stations)

    def evaluate_states(self):

        mach = self.mach_number.value
        machs = self._machs

        if not machs[0] <= mach <= machs[-1]:
            raise ValueError(f"{self.name}: Mach {mach:.3f} is outside the map ({machs[0]:g} to {machs[-1]:g})")

        i = min(np.searchsorted(machs, mach, side="right"), len(machs) - 1)
        u = (mach - machs[i - 1]) / (machs[i] - machs[i - 1])

        angles = self._angles
        station_angle = self._station_start + np.minimum(self.station_angle_of_attack.value, angles[-1])

        self.normal.value = (
            (1.0 - u) * np.interp(self._mach_start[i - 1] + station_angle, self._all_angles, self._all_normal)
            + u * np.interp(self._mach_start[i] + station_angle, self._all_angles, self._all_normal)
        )

        angle = min(self.angle_of_attack.value, angles[-1])
        j = min(np.searchsorted(angles, angle, side="right"), len(angles) - 1)
        v = (angle - angles[j - 1]) / (angles[j] - angles[j - 1])
        below = (i - 1) * len(angles) + j
        above = i * len(angles) + j

        self.axial.value = (
            (1.0 - u) * ((1.0 - v) * self._axial[below - 1] + v * self._axial[below])
            + u * ((1.0 - v) * self._axial[above - 1] + v * self._axial[above])
        )
