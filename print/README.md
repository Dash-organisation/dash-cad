# Spare parts to print

Printed parts of the current robot that are useful to have as spares, ready for a slicer. Each STL has the same
volume and outer dimensions as the Fusion design named below (checked on 2026-12-18). The source of truth is still
`fusion/`: if you change a part there, export the STL again.

| Part | File | Material | Layer / nozzle | Where it goes | Why it breaks |
| --- | --- | --- | --- | --- | --- |
| Pushrod joint | [`homing_pushrod.stl`](homing_pushrod.stl), [`homing_pushrod.3mf`](homing_pushrod.3mf) (2 copies) | PETG | 0.2 mm / 0.4 mm | both ends of each pushrod, 4 per robot. Design: `fusion/v2-full/push_rod_attache_v16` | not documented |
| Pushrod cap | [`pushrod1.stl`](pushrod1.stl) | PETG | 0.2 mm / 0.4 mm | against the pushrod joint, 4 per robot. Design: `fusion/v2-full/push_rod_cap_v3` | not documented |
| Achilles tube end, knee side | [`Tube_attachement_knee_left.stl`](Tube_attachement_knee_left.stl), [`Tube_attachement_knee_right.stl`](Tube_attachement_knee_right.stl) | PETG | 0.2 mm / 0.4 mm | upper end of the achilles tube, 1 per leg. Design: `fusion/v2-full/Tube_Attachmentknee_{left,right}_v1` | not documented |
| Achilles tube end, heel side | [`Tube_attachement_heel_left.stl`](Tube_attachement_heel_left.stl), [`Tube_attachement_heel_right.stl`](Tube_attachement_heel_right.stl) | PETG | 0.2 mm / 0.4 mm | lower end of the achilles tube, 1 per leg. Design: `fusion/v2-full/Tube_AttachmentHeelRigid_{left,right}_v3` | not documented |
| Thigh screw adapter | [`thigh_small_screw_adapter_v1.stl`](thigh_small_screw_adapter_v1.stl) | PETG | 0.2 mm / 0.4 mm | inside the thigh, 2 per leg. Design: `fusion/v2-full/thigh_small_screw_adapter_v1` | not documented |

The quantities are counted in the Fusion assemblies `Push_rod_assembly_v24`, `Achilles_{left,right}` and
`Thigh_right_v45`.

## Print settings

The material and settings come from the PrusaSlicer files used in October and November 2026: 15 % infill,
supports on, no brim. The pushrod joint, the tube ends and the screw adapters were last sliced for a Prusa MK3.5, and
the pushrod cap for an MK4S. Only the pushrod joint has a 3MF project here. For the other parts, choose the
orientation in the slicer.

Ream the holes after printing, because they come out undersized or not round ([`TIPS.md`](../TIPS.md) §6).

## Pushrod joint: two versions

`homing_pushrod` (November 2026) replaces an earlier joint, `fusion/v2-full/push_rod_attache_v1`, in
`Push_rod_assembly_v24`. The simplified pushrods of the MuJoCo export (`fusion/xshape/EXPORT_pushrod_*`) still have the
shape of the earlier joint. Use the files of this folder to print a spare, not the `EXPORT_*` parts.

The bumpers are not in this folder. Their designs are in `fusion/v2-full/`.
