# TubeCam

TubeCam is a Grasshopper plug-in for Rhino 8 that turns a straight Tube with Cuts into 5-axis Toolpaths
for a robot. Terms are defined in [GLOSSARY.md](GLOSSARY.md).

## Install

Run `tools/install-package.ps1` (builds the Yak package and installs it for the current user; use `-NoInstall`
to only build), then restart Rhino.

## Components

- Setup: Tube, Cut, Tool
- Operations: Clearing, Swarf Contour, Join Toolpaths
- Checks: Stock Simulation, Diagnostic Probe
- Output: Robot Output

## Robot setup

TubeCam emits dense Toolpaths. On a KUKA controller, set `$ADVANCE = 5` and `C_DIS` to at most 0.5 mm so
approximate positioning can blend consecutive points. Keep I/O and variable writes out of the dense path, since
they stop the advance run. Background and sources: [research/kuka-point-density.md](research/kuka-point-density.md).

## License

TubeCam is licensed under the GNU General Public License v3.0 or later. See [LICENSE](LICENSE).
