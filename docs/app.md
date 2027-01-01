# Burin: the desktop app

Burin makes the toolpaths and the G-code. Makera's own app sends the file and runs the machine: it sets the origin, probes (Auto Z),
scans the margin and blows the chips. Nothing in Burin can command the machine.

To build it, see the [README](../README.md). Start it with `Burin.cmd` in the top folder, which runs `Burin.exe`. Only 3D relief
carving has been tried on a real machine; see the table in the README.

## Finding your way

- **Job types** on the start screen: **3D Relief** (carve an STL from the top), **3D CNC** (two sides), **2D CNC** (SVG or DXF) and
  **4-Axis Rotary**. Recent jobs and *Open job* are there too.
- **Four steps:** 1 Stock & Model, 2 Toolpaths, 3 Simulate & Check, 4 Export. The panel on the left shows the current step, the 3D
  view is on the right. Less common settings are in folded *More...* and *Advanced* sections.
- **Ctrl+K** searches for any control and takes you to it. **?** lists the keyboard shortcuts.
- A line at the top of each step says what is next and has the button for it. A job checklist sits under the step panel.
- **Help > Guided first job** walks through a first relief with a sample model.
- Every disabled button says why when you point at it.
- *View* has the theme (Dark, Light, Follow Windows), the look (New or Classic), *Reduce motion*, the UI size (100 to 200 %) and
  *Appearance...*.

## Step 1: stock and model

- **Model:** load an STL. If its size looks odd, a prompt asks whether it is in mm, cm or inches (*Units...* asks again).
- **Stock:** length, width, height and material. *Fit to model* sizes it as the model plus a border on each side, with 1 mm under
  the model. The border is never cut, so a hand-cut board may be a little off; after calculating, step 3 says whether the file is
  still safe on a stock 2 mm shorter or longer.
- **Placement:** top flush, centred, STL coordinates or dropped to the stock floor. *Lay flat*, *Place on face...*, quarter turns
  and free tilts.
- **In the 3D view:** click the model to select it, then **M** move, **R** rotate, **S** scale, **F** place on face, Shift+M mirror.
  Right-click for a menu. Every edit can be undone (Ctrl+Z).
- **Origin:** X0 Y0 at any corner of the stock or at its centre; Z0 on the stock top or on the bed. The view shows it and says in
  words where to probe. Only the front-left corner with Z0 on top appears in Makera's own files; treat the others as unverified.

### The bed, the L-bracket and clamps

Open the *Bed* section. The map shows the 200 x 200 mm bed plate, the machine's reach, the L-bracket in the front-left corner, the
tool-length sensor, clamps and the stock. Drag the stock, or use *Against the L-bracket* and the other snaps on its right-click
menu. New jobs have the bracket on with the stock against it: the corner of the bracket is then an exact reference.

*+ Add clamp* adds a keep-out rectangle with a height; leave the height unknown and it counts as full height.

The *Advanced* sections hold the machine measurements with their sources, the L-bracket and the tool-length sensor. **These were
measured on one Z1. Check them on yours**, change what differs and use *Save to machine file* (`data/machine_z1.json`).

### The machine's reach

The Z1's soft limits are tied to the inside corner of the L-bracket ("anchor 1"). With the shipped values the tool centre reaches
X -2.45 to 203.55 and Y 2.83 to 207.83 on the plate, so **the front 2.83 mm of the plate is out of reach**.

- **Machine > Calibrate reach...** measures it on your machine, from anchor 1's machine position or from a finished test piece.
- A stock placed by the plate's edges is only an estimate, so 1 mm of reach is kept in hand: keep the board at least 4 mm back from
  the plate's front edge.
- If such a board is out of reach, step 4 shows a warning with **Fit it in** (move the carving on the board, or the board on the
  plate, and recalculate) and **Export anyway** (the warning goes into the file and the sheet). Against the bracket, out of reach is
  refused.

## Step 2: toolpaths

One line per toolpath, in run order: bit, estimated time and status. Click a line for its settings; right-click to turn it off,
duplicate, move or delete it. *+ Add toolpath* lists the types for this job. **Calculate all + safety check** runs everything and
can be cancelled. Only toolpaths whose inputs changed are calculated again.

- **3D relief:** roughing, finishing, **Detail pass** (a small ball where finishing left detail), engraving that can follow the
  carved surface, and **cut the part out** along the model's outline with tabs to saw through. It is always the last toolpath.
- **Finishing** plans its rows for a target ridge height, set by the quality (Draft, Normal, Fine).
- Each pass is planned on the stock the passes above it leave.
- **Speed Mode:** Off, Fast or Turbo. It trades a stated amount of accuracy for time and shows the time saved. It never changes
  spindle speed, bit or any safety check. Try Turbo on scrap first.
- **Stick-out:** the tool-length sensor sets each bit's Z, so the stick-out only matters for the collar on deep cuts. Where it is
  not measured, the bit's shoulder length is assumed, if it has one. A warning appears when a cut comes within 3 mm of it.

### Bits

**Tools > Tool library...** (or **T**, or click a toolpath's bit).

- Burin ships a small list of its own (`data/tool_library.json`): a 3.175 mm end mill, a 30 degree engraving bit, a 2 mm ball, a 90
  degree chamfer bit, a 2.5 mm drill and M3 and M5 thread mills. Their numbers are nominal or were measured on one bit. **Check them
  against your bits.**
- The shipped list has conservative feed presets for hardwood and Delrin only, not tried on a machine: check the
  speeds and feeds of every toolpath. To use Makera's bit list and presets, run
  `python tools/import_makera_library.py` on a PC with Makera Studio installed (see the README).
- Tick **Owned** on the bits you have. Recommendations then come from those; with nothing ticked they come from the whole list.
- **Measure this bit...** walks through eight caliper measurements, and marks the bit as measured and owned.
- Your edits and your ticks are kept in `%APPDATA%\Burin\user_tool_library.json` (`BURIN_USER_LIBRARY` sets another path).
- The Z1 has no tool changer: you swap bits by hand when asked.

## Step 3: simulate and check

The verdict is **PASS**, **UNCHECKED** or **FAIL**. Read every item. **Treat UNCHECKED as not safe** until you have dealt with each
one. [guard.md](guard.md) lists what is checked.

- The view shows the carved stock; collisions are coloured (shank red, collar purple, holder orange, rapid pink).
- The player replays the job over time; you can jump to a toolpath and see the stock after it. 4th-axis jobs have no playback.
- Click a problem to jump to it.
- *Measure* (**D**) gives the distance between two points.
- **File > Check a G-code file (Makera's or ours)...** runs the check on any Z1 file.

## Step 4: export

**Export G-code + setup sheet...** is on when the check did not refuse the job and nothing changed since calculating. After a FAIL,
*Override the guard and save anyway...* asks for a written reason and lists every problem on the sheet.

The setup sheet says what to clamp, which bits to fit and what to choose in Makera's app; there is an optional printable page
(`.setup.html`) too. Files can also be saved one per bit, each complete on its own.

### Send to your phone

**Send to phone (QR code)** saves you copying the file by hand. It serves the checked G-code from this PC on your home network,
under a random address, for up to 15 minutes, and serves nothing else. Scan the code with a phone on the same Wi-Fi to download the
file, then switch the phone to the Z1's Wi-Fi and open it in Makera's app. Windows may ask to allow Burin on private networks. It
only talks to your phone, not to the machine.

### Resume a pass

If a pass stopped partway, *Resume a pass...* writes a file that starts shortly before the failure. Keep Z0 (Auto Z off) unless the
machine was power-cycled or the stock moved. *From the machine's origin* is for a job that halted on a soft limit: paste the answer
to `$#` from Makera's MDI, and the file leaves out the moves the machine cannot reach.

### Machine routines (off by default)

Burin's files start at the first bit's `T1 M6`; Makera's app does the probing. *Machine setup* can write probing and other routines
into the file instead. **This is unverified on the machine.** If you use it, leave the same options off in Makera's app.

## Job types

### 2D CNC

See [cam2d.md](cam2d.md). Load an SVG or DXF, pick shapes from a list or by clicking them, and add contour, pocket, drill, engrave,
chamfer, V-carve or thread toolpaths.

**Threads** are right-hand internal M3 and M5. Draw the circle at the hole size (2.5 or 4.2 mm) or the screw size, and make the hole
higher in the list (drill for M3, inside contour for M5). *Fit* starts at 0: cut one in scrap, try a screw, and add 0.05 mm if it
is tight. **Not run on the machine.**

### 3D CNC: two sides

The top is carved first; you turn the board over and the bottom is carved. **Measure the board and type its real size**, because the
second side is placed from it.

- *Turn over* front to back or left to right; line up by the same corner or by two dowels (an extra first file drills them, into a
  scrap board under the stock).
- A thin web holds the part; the cut-out leaves tabs in it.
- One file and sheet per side, plus a sheet with the order of work.
- **Not run on the machine:** how well the sides line up, and whether the board bends.

### 4-Axis Rotary

**Not run on the machine.** The model's long axis lies along X. The stock is the free length between chuck and tailstock and the
bar's diameter. The part stays held by a core at each end.

- Measure the chuck and the tailstock. While they are 0, nothing of the bit passes over them, which needs a longer bar.
- **Save the rotary test file...** and run it on scrap first: it shows which way the part turns and whether Z0 is on the axis.
- Z0 is the rotation axis, never the top of the bar.

## Files

- Jobs are JSON files, the same ones the command line reads ([cam.md](cam.md)).
- Settings, recent jobs, calibration and your tool library are in `%APPDATA%\Burin`. Unsaved work is written to
  `%APPDATA%\Burin\recovery` every 2 minutes, and offered back after a crash.
