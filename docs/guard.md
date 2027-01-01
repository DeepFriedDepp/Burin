# What the safety check looks at

The check runs on every file Burin writes, and `burin-guard` runs it on any Z1 G-code file, Makera Studio's included. It never edits
a file: it reports and refuses.

**It is a help, not a guarantee.** It only knows what it has been told about your bits, stock and machine, and the shipped machine
numbers were measured on one Z1.

## Verdicts

| Exit | Verdict | Meaning |
|---|---|---|
| 0 | **PASS** | Every check ran and none failed |
| 1 | **FAIL** | A problem was found; the report gives line, X Y Z and depth |
| 2 | **UNCHECKED** | Nothing failed, but something could not be verified. **Treat it as not safe to run** |
| 3 | error | Bad input |

## Run it

```powershell
cam\build\Release\burin-guard.exe part.nc --model part.stl --tools data\tool_library.json --machine data\machine_z1.json --stock-at 60,60 --out part_check
```

`--stock-at X,Y` is where the stock's front-left corner sits on the bed plate. Without `--machine` the bed checks do not run and the
verdict is at best UNCHECKED. `burin-guard --help` lists the other options. `--out` writes `PREFIX.txt`, `PREFIX.json` (every
violation) and `PREFIX_map.bmp` (final stock heights, contact marked).

## Checks

| Check | Fails when |
|---|---|
| Model surface (exact drop of the cutting profile onto the STL) | The tool cuts more than 0.02 mm below the model |
| Stock top outside the model | It cuts into the stock top around the model (`--outside floor` turns this off) |
| Design areas (2D jobs, in Burin) | A cut leaves the allowed area or depth by more than 0.02 mm |
| Material rectangle and stock bottom | The tool centre goes outside the stock below its top, or the tip below its bottom |
| Shank, collar, holder (stock simulated move by move, 0.1 mm grid) | A part that cannot cut goes more than 0.05 mm into material |
| Rapids and spindle | A rapid touches material, or material is removed with the spindle off |
| Reach of the tool | The cut is deeper than the bit can reach |
| Model on the stock | The model reaches past a side of the stock |
| Tool-length sensor, clamps, work area | Any part of the tool comes within 2 mm of a keep-out or leaves the bed area, or the stock sits on a keep-out |
| Machine reach | A move, Makera's margin scan or its Auto Z point is outside the machine's travel |
| G-code dialect | A code not seen in Makera's files, a missing header record, no tool change or spindle start before cutting, a wrong ending, or a feed above the file's maximum |

Routines written into a file (probing, leveling, tool measurement) are modelled from the firmware's behaviour and checked for
contact. Using them is unverified on the machine.

## UNCHECKED

Reported when, for example, a stick-out is unknown, a collar or collet nut outline is unknown, a keep-out is marked as not measured,
there is no machine file, or the file has routines. Measuring your bits (*Measure this bit...*) removes the items about bits.

## Reach

The limits are the machine's soft limits, mapped to the bed plate from the inside corner of the L-bracket. A stock placed by the
plate's edges keeps 1 mm more (`--free-placement`, `--against-bracket`, `--reach-tol`). `--reach-warn` lists reach problems as
warnings for a stock placed by eye, as the app does. `--calibration FILE` applies your own Calibrate-reach result.

## Special jobs

- **Cut-outs:** every piece of the part must still be joined to a frame of stock, or the file is refused.
- **Threads:** each thread mill move must go down a hole that an earlier toolpath opened, climb one pitch per turn the right way and
  leave over the top. How tight the thread is cannot be checked.
- **Two sides:** checked by Burin and `burin-cli`: each side, then both carved faces together against the model. How the turned
  board lines up cannot be checked. `burin-guard` checks one side's file alone.
- **4th axis:** checked by Burin and `burin-cli` on a turning bar, including that the part stays held. `burin-guard` refuses files
  with A moves. The bed and bracket under the bar are not checked.

## Limits

- The stock simulation keeps one height per cell: no overhangs.
- Holders are modelled as cylinders, and the spindle body is not modelled.
- The check is exact to the STL, which is itself an approximation of the shape.
