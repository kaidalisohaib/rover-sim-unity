# Scenarios and the referee

A scenario is one JSON file in `Assets/StreamingAssets/Scenarios/`. It sets the world, lighting, rover spawn, GNSS mode, task objects, random clutter and referee tolerances. Load one with `-scenario <name|path>`, the SIM tab in the sim window (or `N` next, `R` reset), or ROS: `ros2 topic pub --once /sim/reset std_msgs/String "data: compound_demolition_2027"`.

Keys are snake_case. Anything left out takes the default shown here. Positions are local ENU metres from the datum (`e` east, `n` north). `lat`/`lon` can be given instead and win over `e`/`n`. Bearings are true, in degrees, clockwise from north.

## Included scenarios

| Name | World | What it tests |
|---|---|---|
| `flat_primitives` | flat 2000 m, dry clay | drive N m, rotate, face bearing, one waypoint, ArUco #3 tower, 5-marker row. Fastest to load. |
| `compound_demolition_2027` | Drumheller compound lidar, 512 m crop | the full 2027 Automated Demolition and Clearing sequence on real terrain (see `tasks`). |
| `night_light_trail` | flat, night preset | headlights, red lamp trail following. |
| `gps_denied` | flat, gravel, overcast | `gnss.mode = off`: wheel odometry + IMU only. |
| `rtk_dual_antenna` | flat, golden hour | `rtk_fixed` + dual-antenna heading on `/gps/heading`. |

## Schema

```jsonc
{
  "name": "my_scenario",            // defaults to the file name
  "description": "",
  "seed": 1,                        // optional. -seed on the CLI or {"seed":N} on /sim/reset overrides it
  "world": {
    "type": "flat",                 // flat | terrain
    "site": "compound",             // terrain only: compound | first_st | rosedale | circ_central (StreamingAssets/Terrain/<site>)
    "lod": "full",                  // full (1 m) | low (4 m)
    "size_m": 600,                  // flat only
    "crop_m": 0,                    // terrain only: metres around the tile centre to build (0 = whole 2 km tile, slow)
    "surface": "dry_clay"           // dry_clay | gravel | wet_clay | sand (tire friction)
  },
  "datum": { "lat": 51.4705, "lon": -112.7522, "alt": 672.635 },
                                    // WGS84 of the Unity origin. Terrain worlds ignore this and use the tile centre.
  "environment": {
    "preset": "midday",             // midday | golden_hour | night | overcast | wet | custom
    "date": "2027-08-07",
    "time": "",                     // local HH:MM, empty = preset time. Sun position is computed for the datum.
    "utc_offset_h": -6,             // MDT
    "wetness": -1,                  // 0..1, -1 = from preset. > 0.3 also lowers ground friction.
    "haze": -1,                     // 0..1 fog density, -1 = from preset
    "sun_from_clock": true
  },
  "gnss": {                         // optional, overrides sim_config.json for this scenario
    "mode": "standalone",           // off | standalone | sbas | rtk_float | rtk_fixed
    "heading": "none",              // none | dual_antenna
    "rate_hz": 10,
    "sky_mask": true,
    "publish_legacy": true,         // roverGPSData Float32MultiArray like the 2026 rover
    "base_station_linked": false,
    "dual_antenna_baseline_m": 1.0
  },
  "rover": {
    "spawn": { "e": 0, "n": 0, "bearing_deg": 0, "drop_m": 0.05 },
    "steering_mode": "skid",        // optional: skid | 4ws
    "extra_mass_kg": 0              // optional payload
  },
  "objects": [ ... ],               // see below
  "scatter": {                      // random rocks and shrubs, seeded, kept off the spawn and the objects
    "rocks_per_ha": 350, "boulders_per_ha": 8, "shrubs_per_ha": 220,
    "clear_radius_m": 4, "area_m": 160, "seed": 1
  },
  "referee": {
    "distance_tol_frac": 0.10, "distance_tol_m": 0.25,   // drive N m passes within max(frac*N, m)
    "bearing_tol_deg": 5, "rotate_tol_deg": 5,
    "waypoint_radius_m": 3, "marker_radius_m": 1
  },
  "tasks": [ { "cmd": "drive_forward", "arg": 5, "target": null, "note": "" } ]
                                    // informational: shown in /sim/scenario/info so test scripts can run the list
}
```

## Objects

Every object has `type`, an optional `name` (used as the referee target), a position (`e`/`n` or `lat`/`lon`) and `facing_deg` (true bearing the front faces, default 180 = facing south). Objects are snapped to the ground.

| Type | Fields | Notes |
|---|---|---|
| `aruco_tower` | `id`, `marker_size_m` (0.2), `height_m` (1.0) | DICT_4X4_100 ArUco on all four faces of a post. Target of `drive_to_marker`. |
| `aruco_board` | `id`, `marker_size_m`, `height_m` | One marker on a board. |
| `marker_row` | `ids` (left to right as seen from the front), `marker_size_m`, `height_m` | Target of `read_markers`. |
| `button_panel` | `ids`, `width_m`, `height_m` | Push buttons with trigger volumes. The arm (or any rover part) presses them. Target of `press_button`. |
| `gate` | `width_m`, `height_m` | Two posts and a bar. |
| `crate`, `box` | `size_m` | Dynamic rigid bodies (debris to clear). |
| `tnt` | | Dynamic bundle for `place_object`. |
| `light_trail` | `points` `[[e,n],...]`, `spacing_m` (3), `color` (red, blue, ir, white) | Lamps with point lights along a polyline. |
| `waypoint` | `radius_m` | Ghost marker, only on the `SimDebug` layer: visible in the viewer, never in rover cameras. |
| `post`, `rock` | `size_m`, `height_m` | Static obstacles. |

## Referee

The referee measures what judges would measure, from ground truth. A test (or the operator) brackets each operation:

```bash
ros2 topic pub --once /sim/referee/mark std_msgs/String '{data: "{\"op\":\"begin\",\"cmd\":\"drive_forward\",\"arg\":3}"}'
# ... autonomy drives ...
ros2 topic pub --once /sim/referee/mark std_msgs/String '{data: "{\"op\":\"end\"}"}'
```

`op` is `begin`, `end` (with optional `"answer"`), or `reset`. The result arrives on `/sim/referee/result` as JSON. Every result has `cmd`, `arg`, `duration_s`, `odometer_m` (path length over terrain), `displacement_m`, `forward_m`, `yaw_change_deg` (+ = CCW), `start_bearing_deg`, `final_bearing_deg`, `final_lat`, `final_lon`, and `pass` where the command is judged.

| `cmd` | `arg` | Pass rule |
|---|---|---|
| `drive_forward`, `drive_backward` | metres (negative flips direction) | odometer and progress along the start heading both within tolerance. Adds `error_m`, `progress_m`, `tolerance_m`. |
| `rotate` | degrees, + = CCW (left) | `\|yaw_change - arg\| <= rotate_tol_deg`. |
| `face_bearing` | true bearing, degrees | wrapped error <= `bearing_tol_deg`. |
| `drive_to_waypoint`, `drive_to_gnss` | object name, or `{"lat":..,"lon":..}` | horizontal distance to target <= radius (object `radius_m` or `waypoint_radius_m`). No arg = nearest waypoint. |
| `drive_to_marker`, `drive_to_aruco` | marker id or object name | closest rover collider within `marker_radius_m` of the tower. Adds `center_distance_m`. |
| `read_markers` | object name (optional) | end message must carry `"answer": [ids]` in left-to-right order; all must match. |
| `press_button` | button index | that button pressed and no other. |
| `place_object` | `{"object":"tnt","zone":"drop_zone"}` or `{"object":..,"e":..,"n":..,"radius":..}` | object within the zone radius. |
| anything else | | measurements only, no `pass`. |

An explicit target that matches nothing gives `"error"` and no pass, so typos fail loudly. `/sim/referee/state` (2 Hz) shows the live odometer, yaw change, bearing and autonomy timer.

`ros2 run rover_sim_tools primitive_demo drive_forward 3 face_bearing 90 ...` runs a list of judged primitives with a simple ground-truth controller. It is a referee smoke test, not an autonomy stack.

## Writing a new scenario

1. Copy `flat_primitives.json`, rename it, edit. No Unity rebuild needed in the Editor; a built player reads `RoverSim_Data/StreamingAssets/Scenarios/`, so you can drop files there too.
2. Load it: `-scenario my_scenario`, or `/sim/reset` with its name.
3. Check `/sim/scenario/info` for the objects' resolved lat/lon and ENU positions.
