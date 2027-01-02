# Map Generators

Each one makes a map in `Resources`, which the flight reads. Run them from the main folder:

```sh
python3 -m pip install -r Generators/requirements.txt
python3 -m Generators.TerrainMapGenerator
```

| Generator | Makes | Run it again when | Needs |
| --- | --- | --- | --- |
| `LayoutMapGenerator` | `LAYOUT_MAP.h5` | The CAD changes | `ELYTRA.step` |
| `TerrainMapGenerator` | `TERRAIN_MAP.h5` | The pad or the width changes | Internet |
| `AtmosphereMapGenerator` | `ATMOSPHERE_MAP.h5` and `WIND_MAP.h5` | The pad, the date or the width changes | The terrain map, and internet the first time |
| `AerodynamicsMapGenerator` | `AERODYNAMICS_MAP.h5` | The outer shape changes | `References/dragmodel.h5`, which is too large for this repository |
| `FluidsMapGenerator` | `FLUIDS_MAP.h5` | The fluids change | |
| `EngineMapGenerator` | `ENGINE_MAP.h5` | The propellants change. Takes a while | |

The settings are at the top of each file.

**Width.** `HALF_WIDTH` in `TerrainMapGenerator.py` is how far the terrain, atmosphere and wind go from the pad. A
flight that goes past the edge stops. After a change, run the terrain first and then the atmosphere.

**File size.** GitHub does not take files over 100 MB. The wind map is the largest.
