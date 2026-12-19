# CAD

| Folder | Contents |
|---|---|
| `step/` | Full assemblies. Open these in Fusion, FreeCAD, SolidWorks or Onshape |
| `stl/first-robot/` | Everything to print for the robot we built, by material |
| `stl/desert-version/` | Prints for the desert version |
| `stl/fit-test-pieces/` | Small test prints to check your printer's fits first |
| `drawings/` | Drawing set (PDF), and the machined parts for the desert version |
| `src/` | The model itself, written in Python |

STL files are in their assembled position, so lay each part flat in your slicer.

**Watch the roller collars.** Use the `proto` ones (40.0 mm bore) for the first robot. The desert version's collars have a
41.2 mm bore.

## Changing the model

Dimensions are in `src/datums.py`. From the repository root:

```bash
python -m venv .venv && .venv/bin/pip install -r requirements.txt       # Windows: .venv\Scripts\pip
.venv/bin/python -m hardware.cad.src.master_assembly --config proto     # first robot
.venv/bin/python -m hardware.cad.src.master_assembly                    # desert version
```

It builds the robot, checks it (parts overlapping, parts not attached, screws a hex key can't reach, mass, balance) and
writes STEP and STL files to `exports/`. The first run takes several minutes. `--no-export` only runs the checks, and
`pytest hardware/cad/tests` runs the tests (about an hour).

The checks only cover the model. They can't tell you whether a print shrank or a bought part is the wrong size.

Axes: X across the panel, Y along the rails, Z up from the glass. Zero is the centre of the roller's line on the glass.
