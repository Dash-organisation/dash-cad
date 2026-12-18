# Calibration jig and alignment shims

After a 48 V power cycle, the cam and thigh motors can come back wrong by whole sectors of 45°. The jig holds them close
to a known pose, and the web UI then restores the exact zero with the **Set ref** button.

| Tool | Files | Size | Use |
| --- | --- | --- | --- |
| **Jig plate** (current method) | [`../v2-full/Xshape_calibration_v5.f3d`](../v2-full/Xshape_calibration_v5.f3d), [`.step`](../v2-full/Xshape_calibration_v5.step). Drawing: [`Xshape_calibration_drawing.dxf`](Xshape_calibration_drawing.dxf), **at scale 1:2** | 295 × 65 mm | holds the cam and thigh motors of one leg in the standing pose of the xshape |
| Alignment shim | [`calibrateur_robot_v5.f3d`](calibrateur_robot_v5.f3d), [`.step`](calibrateur_robot_v5.step) | 130 × 45 × 30 mm | first calibration method, robot suspended. No longer used: it did not fix the joint angles |
| Alignment shim, abduction (hip roll) | [`DASH_01_calib_abduc_v3.f3d`](DASH_01_calib_abduc_v3.f3d), [`.step`](DASH_01_calib_abduc_v3.step) | 81 × 60 × 19 mm | use not documented; the name says abduction |

The jig plate stays in `v2-full/` because `fusion/` keeps the folders of the Fusion Hub.
The 3D of the calibration is [`../v2-full/EXPORT2_calibration_v2.step`](../v2-full/EXPORT2_calibration_v2.step): the whole
xshape robot in the pose that the jig holds, the same standing pose as `../xshape/EXPORT_assembly_v8`. Its `.f3d` only has
links to the parts, so open the `.step`.

## Making the jig plate

- **Scale the DXF by 2 before cutting.** It is an A3 drawing sheet at scale 1:2. After scaling, the plate must measure
  295 × 65 mm, with 230 mm between the centres of the two hole patterns.
- Keep only the layer `Visible` (outline, holes and arrow). The other layers hold the frame, the title block and the
  dimensions.
- Laser-cut it in **6 mm MDF**. The CAD model is 12 mm thick, but only its outline and holes matter for the cut.
- The plate has one hole pattern per motor: six holes of 4.8 mm and six holes of 3.8 mm. The second pattern is turned
  by 12.19° relative to the first, and this angle sets the pose.
- Put three pins of **5 mm diameter** per motor, in every second 4.8 mm hole. The holes are drawn 0.2 mm smaller than the
  pins. The pin length is not documented.
- The arrow points up when the plate is on the robot.

For a new standing pose, redraw the holes and cut a new plate ([`TIPS.md`](../../TIPS.md) §6).

## Using it with Set ref

1. **Once**, and again after any change of motor, board, firmware or jig: put the robot on the jig, set the angles with a
   protractor, do the full calibration wizard, then press *Capture zero reference*.
2. **At every power-up**: put the robot back on the jig with the motors limp and still, press **Set ref**, check the
   values, then press *Apply*. Remove the jig before any motion.

Set ref refuses a cam or thigh motor that is more than 15° from the reference, and a hip roll motor that is more than 4°
from it. The plate does not hold the hip roll, so check this joint separately. An error in the reference shifts every
pose by the same angle and raises no alarm.

Full procedure:
[web UI README](https://github.com/Dash-organisation/dash-sim2real/blob/main/controller/fixed_gait/webui/README.md).
Settings and tolerances:
[journal of 2026-12-06](https://github.com/Dash-organisation/dash-sim2real/blob/main/docs/sim2real/journal/2026-12-06_journal.md) §1 (French).
