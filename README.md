![Burin: free, open-source CAM for the Makera Z1](docs/img/banner.png)

**Unofficial.** Burin is not affiliated with, endorsed by or supported by Makera. "Makera" and "Z1" are used only to say which machine it is for.

Burin turns a 3D model or a 2D drawing into G-code, simulates the cut, checks it, and saves a file that you send to the machine with Makera's own app.

![A relief carved in the simulation, with its holding tabs and the safety check](docs/img/simulate.png)

| Stock and model | Toolpaths |
|---|---|
| ![Step 1: stock size and placement](docs/img/stock.png) | ![Step 2: toolpaths with recommended bits](docs/img/toolpaths.png) |

## Read this before you cut anything

Burin is a hobby project and it is still early.

- **A CNC can break bits, damage the machine and hurt you.** You use Burin at your own risk. There is no warranty.
- **Stay beside the machine**, try new kinds of job on scrap first, and know where the stop button is.
- **The safety check is a help, not a guarantee.** It only knows what it has been told about your bits, stock and machine.
- **The machine data was measured on one Z1.** Yours may differ. Use *Machine > Calibrate reach* before relying on the edges of the bed.

### What has been tried on a real machine

| Feature | Tried on a Z1 |
|---|---|
| 3D relief carving (G-code sent with Makera's phone app) | Yes, on one machine |
| Holding tabs | No, simulation only |
| Internal threads | No, simulation only |
| Two-sided parts | No, simulation only |
| 4th axis (rotary) | No, simulation only. Even the turning direction is unconfirmed |
| 2D jobs | Not confirmed |

If you try one of these, please open an issue and say how it went.

## What it does

- **3D relief:** roughing, finishing and a detail pass, with bit recommendations and an estimated time
- **Holding tabs:** cuts the part out along the model's outline and leaves tabs to saw off
- **2D:** contour, pocket, drill, engrave, chamfer and V-carve from SVG or DXF
- **Threads:** internal M3 and M5 with a thread mill
- **Two-sided parts:** lined up by a corner or by two dowels
- **4th axis:** roughing and finishing all the way round a bar
- **Measuring:** part width, height and thickness, and point-to-point distance
- **Simulate and check:** see the carved result and get a verdict before you save
- **Setup sheet:** what to clamp, which bits, and what to choose in Makera's app
- **Reach help:** warns when a job is outside the machine's travel and can move it into reach
- **Recovery:** resume a pass that stopped partway

There is also a command-line tool and a stand-alone G-code checker.

### The check's three answers

| Verdict | Meaning |
|---|---|
| **PASS** | Every check ran and none failed |
| **UNCHECKED** | Nothing failed, but something could not be verified. Treat it as not safe until you have dealt with each item it lists |
| **FAIL** | A problem was found. Fix it before running |

## Install

Burin runs on 64-bit Windows 10 or 11.

1. Download `BurinSetup-0.1.0.exe` from the [Releases page](https://github.com/DeepFriedDepp/Burin/releases).
2. Run it. It installs for your own account, so it needs no administrator password.
3. Start Burin from the Start menu.

The installer is not code-signed, so Windows may say **Windows protected your PC**. Choose **More info**, then **Run anyway**. Only do that for a file you downloaded from this project's Releases page.

To remove Burin, use *Settings > Apps* in Windows. Your own bit list and settings stay in `%APPDATA%\Burin`.

## Build from source

Install these first:

1. **Visual Studio 2022**, any edition (the free Community edition or the Build Tools will do), with the **Desktop development with C++** workload. In the installer, make sure **C++ CMake tools for Windows** and **vcpkg package manager** are ticked.
2. **Git**.

Then open a terminal in a folder with a short path, such as `C:\src`, and run:

```
git clone https://github.com/DeepFriedDepp/Burin.git
cd Burin
.\cam\build.cmd
.\Burin.cmd
```

The first build needs an internet connection: it downloads and compiles Boost.Geometry, GLFW and GLEW, so it takes a while. It ends by running the tests. `Burin.cmd` starts the app. The command-line tool `burin-cli.exe` and the checker `burin-guard.exe` are in `cam\build\Release`.

To make the installer yourself, also install [Inno Setup 6](https://jrsoftware.org/isinfo.php) and run `.\installer\build-installer.cmd`. The installer appears in `dist`.

## First job

1. Start Burin and choose **3D Relief**.
2. Load `data/samples/pebble.stl`. If Burin asks about units, keep millimetres. In an installed copy, paste `%LOCALAPPDATA%\Programs\Burin\data\samples` into the file window's address bar to find it.
3. Set your stock size, then check the recommended bits.
4. Press **Calculate all + safety check** and read every item.
5. Save the G-code and setup sheet.
6. Send the file with Makera's app and follow the setup sheet.

## Bits

Burin ships with a short list of seven bits, enough for the sample jobs. Their numbers are nominal or were measured on one bit, and the one stick-out given is only an example. Their feeds for hardwood and Delrin are conservative starting values that have not been tried on a machine. Check them against your own bits, and tick the ones you own in the tool library.

To use a fuller bit list, install Makera Studio and Python 3, then run `python tools\import_makera_library.py`. Run it from the Burin folder (your clone, or `%LOCALAPPDATA%\Programs\Burin`). It reads the library on your own computer. Makera's data is not part of this project.

## More

- [Using the app](docs/app.md)
- [2D jobs](docs/cam2d.md)
- [Command line and job files](docs/cam.md)
- [What the safety check looks at](docs/guard.md)

## License

Burin is released under the [GNU General Public License, version 3](LICENSE). It comes with no warranty. Bundled third-party code and fonts keep their own licenses: see [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md).
