# 6-DoF Wood-Cutting Robot Arm: Mechanical Design

Mechanical design of a 6-axis articulated arm that carries a small router spindle for wood cutting: parts, assembly and manufacturing drawings in SOLIDWORKS, with hand calculations used to size the motors and lighten the links.

![Turntable view of the assembly](media/arm_turntable.gif)

| Isometric | Front | Top |
|---|---|---|
| ![iso](media/arm_iso.png) | ![front](media/arm_front.png) | ![top](media/arm_top.png) |

Video (MP4): [`media/arm_turntable.mp4`](media/arm_turntable.mp4) · Assembly drawing with BOM: [`arm_assembly.pdf`](arm_assembly.pdf)

**Status:** in progress (December 2026 – January 2027)

## What is done

- **10 parts** (`*.SLDPRT`): base plate, base column, upper arm, forearm, wrist yoke, wrist pitch block, tool holder, plus the J2 drive unit (NEMA 34 + 20:1 planetary), the J3 drive unit (NEMA 23 + 40:1 planetary) and the J2 belt cover. The drive units are envelope models (motor, gearbox, output shaft) at catalogue dimensions.
- **Assembly** (`arm_assembly.SLDASM`): concentric and coincident mates for all 6 rotary joints; every joint is free to rotate. Interference detection is clean apart from the intended line-to-line fit of the J2 output shaft in the belt-cover bore.
- **Assembly drawing** (`arm_assembly.SLDDRW` + PDF): front, top and isometric views, bill of materials and item balloons.
- **Manufacturing drawings** (`*.SLDDRW` + PDF), A3 ISO, first-angle projection:
  - H7/g6 fits on the joint bores and shafts, ISO 2768-m general tolerances.
  - Materials: aluminium 6061-T6 links, AISI 4340 tool holder, carbon steel base plate. Part masses in the title block.
  - Section view A-A of the lightened upper arm (I-section).
- **Design calculations** (`design_calcs.py`): joint torques, link bending stress and safety factor, tool-tip deflection, pin shear and bore bearing pressure.
- **Actuator selection** (`actuator_selection.py`): stepper motor + planetary gearbox for every joint, checked for static and dynamic torque (1.5× margin, 60 % stepper derating), including the weight of the actuators themselves. J2 uses a 2:1 belt, J3 a 40:1 gearbox at the elbow, and the J4–J6 motors sit at the back of the forearm and drive through 2:1 belts in the Ø40 channel.
- **FEA verification of link2** (`fea/`): the bending stress and deflection agree with the hand calculation within about 3 %. Peak von Mises is 3.8 MPa at the hub-to-bar transition, giving a safety factor of 72. The ANSYS set-up for the same case is in `ansys/`.
- **Mass reduction of the two main links**, checked by calculation:
  - Upper arm (link2): two side pockets, 30 × 260 mm and 20 mm deep. The section becomes an I-beam with a 10 mm web.
  - Forearm (link3): Ø40 × 290 mm bore, which also serves as a cable channel.

## Parts

![All parts](media/parts_overview.png)

Individual part images are in [`media/parts/`](media/parts/).

## Results (worst case: arm horizontal, 1.5 kg spindle, 50 N cutting force)

| | Original | Lightened | Change |
|---|---|---|---|
| link2 + link3 mass | 8.20 kg | 6.39 kg | −22 % |
| J2 shoulder torque (static) | 89.2 N·m | 81.7 N·m | −8 % |
| J3 elbow torque (static) | 38.2 N·m | 36.3 N·m | −5 % |
| link2 safety factor (yield) | 86 | 94 | — |
| link3 safety factor (yield) | 153 | 129 | — |
| Tool-tip deflection (links only) | 0.37 mm | 0.39 mm | +6 % |

The lightened design keeps a safety factor ≥ 3 and a tool-tip deflection ≤ 0.5 mm. With a 1.5× dynamic margin, the motor + gearbox requirement is **J2 ≥ 123 N·m** and **J3 ≥ 54 N·m**.

Masses and centres of gravity come from SOLIDWORKS Mass Properties. The spindle mass and the cutting force are assumptions, to be updated once the spindle is chosen.

```bash
python3 design_calcs.py
python3 actuator_selection.py
```

![link2 FEA vs hand calculation](fea/link2_fea_vs_hand.png)

## Arm geometry

| Joint | Role | Link length |
|---|---|---|
| J1 | Base rotation | base column: J2 axis 0.30 m above the floor |
| J2 | Shoulder | upper arm 0.40 m (centre to centre) |
| J3 | Elbow | forearm 0.35 m + wrist yoke 0.05 m |
| J4 | Wrist roll | — |
| J5 | Wrist pitch | — |
| J6 | Tool roll | tool holder 0.10 m |

`fk.py` computes the tool-tip position from the joint angles (Denavit–Hartenberg). It was used to check that the CAD link lengths reach the planned workspace.

## Next steps

- [x] FEA check of link2 against the hand calculation (`fea/`)
- [ ] Repeat the link2 check in ANSYS Static Structural (`ansys/README.md`)
- [x] Choose motors and gearboxes from the torque requirement (`actuator_selection.py`) and add the J2/J3 drive units to the assembly
- [x] Assembly drawing with bill of materials
- [ ] Model the J2 shaft, bearings and belt pulleys in detail
- [ ] Exploded view of the assembly
