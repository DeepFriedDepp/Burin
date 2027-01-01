# burin-cli: command line and job files

`burin-cli` turns a job file into Z1 G-code. Every file goes through the safety check ([guard.md](guard.md)) before it is written.
To build it, see the [README](../README.md); it ends up in `cam\build\Release\`.

## Run

```powershell
cam\build\Release\burin-cli.exe jobs\pebble_cutout.json --out out\pebble
```

Create the output folder first.

| Exit | Result | Files |
|---|---|---|
| 0 | PASS | `PREFIX.nc`, `PREFIX.setup.md`, `PREFIX.guard.txt`, `.json`, `_map.bmp` |
| 2 | UNCHECKED: written, but something could not be verified. **Not cleared to run until you have dealt with each item** | same |
| 1 | REFUSED: the check failed, or a toolpath could not be done safely. No `.nc` to run is written | `PREFIX.refused.nc` when there is something to inspect |
| 3 | input error | none |

`burin-cli --help` lists every option. The main ones:

| Option | Does |
|---|---|
| `--recommend` (`--owned ID,ID`, `--quality draft\|normal\|fine`, `--material NAME`, `--fine-first`) | Prints the top three bits per toolpath |
| `--user-library FILE` | Your own tool library (owned bits and edits) |
| `--speed off\|fast\|turbo` | Speed Mode; also writes `PREFIX.normal.nc` for comparison |
| `--gcode plain\|compact\|smaller` | G-code text form. `compact` is the default; `smaller` is unverified on the machine |
| `--stock-at X,Y`, `--snap-bracket`, `--bracket on\|off` | Where the stock sits on the bed |
| `--calibration FILE` | A Calibrate-reach result, as the app saves it |
| `--fit`, `--fit-alt`, `--reach-refuse` | What to do with a board placed by eye that is short of the machine's reach (the default writes the file with a REACH WARNING) |
| `--no-per-bit` | Do not also write one file per bit |
| `--passes A-B` | Also write only toolpaths A to B; the earlier ones are assumed done |
| `--resume-line N`, `--resume-percent P`, `--resume-move M` | A file that restarts a stopped pass (with `--resume-file`, `--resume-ops`, `--back N`, `--no-later`) |
| `--machine-origin FILE --rescue A-B` | Passes A to B with only the moves the machine can reach. `FILE` is the answer to `$#`, as text |
| `--rescue-file RAN.nc --machine-origin FILE --machine data\machine_z1.json` | The same for a file that already ran (with `--after`, `--model`, `--tools`) |
| `--rotary-test PREFIX` | (4th axis) also write the small test file for scrap |
| `--air-test PREFIX` | Write the two air-assist test files (unverified) |

## Sample jobs

| Job | Type |
|---|---|
| `jobs\pebble_cutout.json` | 3D relief, cut out with tabs |
| `jobs\knob_two_sided.json` | two sides |
| `jobs\rotary_leg.json` | 4th axis |
| `jobs\plate_2d.json`, `jobs\plate_2d_dxf.json` | 2D from SVG and from DXF |
| `jobs\sign_2d.json` | V-carve and chamfer |
| `jobs\thread_plate.json` | M3 and M5 threads |

Their speeds and feeds are starting values: check them for your bits and material.

## Job file

Paths are relative to the job file. Feeds, speeds and stepover come from the job.

```json
{
  "name": "my_relief",
  "job_type": "relief3d",
  "stock": {"length": 74, "width": 60, "height": 6},
  "model": "../data/samples/pebble.stl",
  "tool_library": "../data/tool_library.json",
  "machine": "../data/machine_z1.json",
  "stock_on_bed": {"x": 60, "y": 60},
  "operations": [
    {"type": "roughing", "tool": "flat_3175_12_metal", "tool_number": 1, "rpm": 12000, "feed": 900,
     "plunge_feed": 300, "stepdown": 1, "stepover": 1.2, "stock_to_leave": 0.3},
    {"type": "finishing", "tool": "ball_2mm", "tool_number": 2, "rpm": 12000, "feed": 900,
     "plunge_feed": 300, "scallop": 0.01}
  ]
}
```

| Key | Default | Meaning |
|---|---|---|
| `job_type` | `relief3d` | `relief3d`, `cnc3d`, `cnc2d` or `rotary4` |
| `stock` | required | `length`, `width`, `height` in mm |
| `model` | | STL (relief, two sides, 4th axis) |
| `design` | | SVG or DXF (2D jobs; in a relief job, for 2D toolpaths on the carving) |
| `design_placement` | `centre` | `centre`, or `origin` for the drawing's own origin |
| `placement` | `top` | `top`: centred in X and Y, model top at the stock top. `floor`: lowest point on the stock floor. `makera`: centred in X, Y and Z. `none`: STL coordinates. `"dx,dy,dz"`: model's minimum corner |
| `model_transform` | none | `unit`, `rotate`, `scale`, `scale_z`, `mirror`, `x`, `y`, `orient` |
| `outside` | `stock_top` | Outside the model the stock top is left uncut; `floor` cuts down to the model's bottom |
| `tool_library` | required | Bit list |
| `user_library`, `makera_library` | none | Your own bits and ticks; an imported Makera library (more bits, materials and presets for `preset_material`) |
| `material` | | `name1`, `name2` |
| `machine` | none | Bed and keep-outs. Without it those checks cannot run |
| `stock_on_bed` | 0, 0 | The stock's front-left corner on the bed plate |
| `bracket` | off | `{"on": true}`: the L-bracket is on the bed |
| `origin` | front-left, top | `corner`: `front_left`, `front_right`, `back_left`, `back_right`, `centre`; `z`: `top` or `bed` |
| `clamps` | none | `{"name", "x_min", "x_max", "y_min", "y_max", "z_top"}` in bed coordinates |
| `routines` | not written | Machine routines in the file (unverified): `embed`, `xy_probe`, `z_probe`, `level`, `trace` and their settings |
| `gcode` | compact | `merge`, `short_markers`, `crlf`, `modal_motion`, `no_spaces`, `no_leading_zero` |
| `max_feed` | 1200 | Faster feeds are refused |

### Operations

Each has `type`, `name`, `tool` (a bit id), `tool_number`, `rpm`, `feed`, `plunge_feed`.

| `type` | Own keys |
|---|---|
| `roughing` | `stepdown`, `stepover`, `stock_to_leave` |
| `finishing`, `detail` | `scallop` or `stepover`; `ridge`, `slope_aware`, `angle` (0 or 90), `on_reach` (`refuse` or `limit`), `rest_tol` |
| `cutout` | relief and two-sided jobs, last in the list: `tabs`, `tab_width`, `tab_height` (0 = automatic), `frame`, `clear_edge`, `stepdown`, `ramp_angle` |
| `contour`, `pocket`, `drill`, `engrave`, `chamfer`, `vcarve` | `shapes`, `depth`, `stepdown`, `side`, `ramp_angle`, `tabs`, `peck`, `chamfer_width`, `follow_surface` (engrave on a relief). See [cam2d.md](cam2d.md) |
| `thread` | 2D jobs: `shapes`, `depth`, `passes` (2), `fit` (mm added to the diameter) |

### Two sides and the 4th axis

- `cnc3d`: `"two_sided": {"turn": "front_to_back" or "left_to_right", "line_up": "corner" or "dowels", "web", "top", "dowel",
  "dowel_depth"}`, and `"face": "first"` or `"second"` on each operation. Output: `PREFIX_1_top.nc`, `PREFIX_2_bottom.nc`, with
  dowels `PREFIX_0_pins.nc`, and `PREFIX.setup.md` with the order of work.
- `rotary4`: `stock.length` is between chuck and tailstock, `width` the bar's diameter. `"rotary": {"square", "core", "trench",
  "stub", "chuck_diameter", "tailstock_diameter", "reversed", "direction_tested"}` (0 = automatic, or not measured). Roughing and
  finishing only. The file's X0 is the chuck's face and Y0 Z0 the rotation axis. **The turning direction is unverified.**

## How the relief toolpaths stay safe

- The target surface is the model plus the uncut stock top around it, and the check uses the same surface.
- Finishing drops the whole tool body (tip, cone or ball, shank) onto it, computes Z at the exact XY written to the file, and rounds
  Z up, so rounding can only leave material.
- Where the cutting part cannot reach, the toolpath is refused with the places (or, with `"on_reach": "limit"`, material is left and
  reported).
- Roughing levels are nested, so the tool only rapids down into space a level above has cleared.

The G-code follows the dialect seen in Makera's files: `;@MKR|` header records, `G90 G21`, `T M6`, no arcs.
