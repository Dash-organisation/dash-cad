# dash-cad

CAD of the **DASH-01** biped and everything needed to turn it into a MuJoCo model that can be
simulated and trained on: the Fusion 360 design, the MuJoCo exports, and the scripts of the
Fusion → MJCF pipeline (loop closure, real masses and inertias, init pose, checks).

Training and the robot stack live in [`dash-sim2real`](https://github.com/Dash-organisation/dash-sim2real);
reports and videos in [`dash-reports`](https://github.com/Dash-organisation/dash-reports).

> **Next designer: read [`TIPS.md`](TIPS.md) before you touch Fusion.** It lists what cost us days.

## Repository layout

| Folder | Contents |
| --- | --- |
| [`fusion/`](fusion/) | **The CAD**: full export of the Fusion project, every part and assembly as `.f3d` + `.step`, `.f3z` for the main assemblies. Current design in `fusion/xshape/`, older work in `fusion/archive/`. Start here. |
| [`models/`](models/) | MuJoCo models exported from Fusion, one folder per design × pose. Name table in [`models/README.md`](models/README.md). |
| [`pipeline/`](pipeline/) | Fusion → MJCF scripts, in order, with the full procedure in [`pipeline/README.md`](pipeline/README.md). |
| [`properties/`](properties/) | Fusion mass properties (PDF + extracted JSON) and the body ↔ part mappings. |
| [`print/`](print/) | Printed parts to keep as spares (pushrod joint, achilles tube ends, thigh screw adapter), with their print settings. |
| [`TIPS.md`](TIPS.md) | Tips & tricks for the next designer. |
| [`CHANGELOG.md`](CHANGELOG.md) | Design history: what changed between versions and why. |

## The current robot in one table

| | |
| --- | --- |
| Design | **xshape**, second X-shape version: the achilles crosses the leg and ends at the middle of the foot (the first version, `v2`, ended at the heel and did not stand). Fusion file version 8, November 2026 |
| Mass | about 14.4 kg weighed on 30 November 2026, without ankle springs (low-precision scale); 14.54 kg in the model (Fusion properties + 1 kg allowance) |
| Actuated DOF | 6: per leg hip roll (AK60-39), cam and thigh (AKE90-8) |
| Passive mechanism | per leg, two closed four-bar loops: knee (cam → pushrod → tibia) and ankle (thigh → achilles → foot) |
| Model with real masses, standing | [`models/xshape-standing-f8/EXPORT_assembly-v8_closed_mass.xml`](models/xshape-standing-f8/) |
| Model with real masses, init pose | [`models/xshape-init-f8/dash01_homing_v8_mass.xml`](models/xshape-init-f8/) |
| Used by | the xshape standing plants in `dash-sim2real/BalanceRL/model/` (`stand_xshape.xml`, then `stand_xshape_measured*.xml` with the measured centre of mass, used for STAND-06 to STAND-08) and the web UI twin (`dash01_homing_v8.xml`) |

## From Fusion to a usable model (summary)

> **Install ACDC4Robot v1.1.1 from its GitHub release, not the App Store package**, which is an old version and
> crashes: [`pipeline/README.md`](pipeline/README.md) §0.

```
Fusion 360 (Hybrid, no timeline, flat, Revolute joints, loop closures removed)
   │  ACDC4Robot v1.1.1 → MJCF                        (manual, see pipeline/README.md §1–3)
   ▼
<export>.xml + meshes/ + acdc4robot-export-report.json        tree, 14 joints, CAD masses (~5.3 kg)
   │  1. pipeline/close_loops.py
   ▼
<export>_closed.xml                                           4 loops closed, 6 DOF
   │  2. pipeline/apply_mass_properties.py --mapping properties/body_mapping_<design>.json
   ▼
<export>_closed_mass.xml                                      real masses / inertias (~14.5 kg)
   │  3. pipeline/repose_init.py   (qpos 0 = init pose, for the controller and the twin)
   ▼
dash01_homing_<v>_mass.xml
   │  4. pipeline/checks/   static_stand · stability · sim_stand
   ▼
dash-sim2real builds the training plant from it (free base, actuators, sole contacts, PD)
```

Setup, once:

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
python -m pytest pipeline/tests -q      # the pipeline reproduces the committed models
```

Tested with MuJoCo 4.0.1 (the exports were first validated with 3.15–3.17; results are identical).

## What is where on the original computer

For the record, the files in this repo come from these folders. **Everything in the `CAD/` folder is
an old version** (previous teams' SolidWorks and Inventor files, early STEP exports): the current
design is only the Fusion file in `fusion/`.

| Original folder | Went to | Note |
| --- | --- | --- |
| `Dash-01/CAD/Full_robot_cad/` | not published | **old versions** |
| `Dash-01/CAD/Export/` (STEP per part) | not published | **old versions** (v2 parts) |
| Fusion Hub project `Dash-01` (export of 2026-11-24, local copy `Dash-01/Fusion_export_2026-11-24/`) | `fusion/` (same tree) | see [`fusion/README.md`](fusion/README.md) |
| `Dash-01/MuJoCo/EXPORT_*` | `models/` (renamed) | see the name table |
| `Dash-01/MuJoCo/loop_closure/` | `pipeline/close_loops.py`, `loops.json` | translated to English |
| `Dash-01/MuJoCo/EXPORT_assembly-xshape/*.py` | `pipeline/checks/` | read the masses from the model instead of a hard-coded table |
| `dash-sim2real` / `DASH-01_leo`: `prepare_cad_v2.py`, `audit_standing03_models.py` | `pipeline/apply_mass_properties.py` | one script, mapping in JSON |
| `dash-sim2real/dash-01CAD/homing/dash01_homing_v8/tools/derive_init.py` | `pipeline/repose_init.py` | joints found by part name |
| `Dash_2print/` | `print/` (spare parts only) | the other print files are regenerated from Fusion |

## License

[MPL-2.0](LICENSE), like the other Dash-organisation repos.
