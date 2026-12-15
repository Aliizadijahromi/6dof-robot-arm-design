# FEA check of link2 (upper arm)

Linear static finite-element analysis of the lightened link2, to verify the hand calculation in `design_calcs.py`.

## Model

- **Geometry:** `../ansys/link2.step`, exported from `link2.SLDPRT`. The mesh volume gives 4.125 kg against 4.128 kg in SolidWorks.
- **Mesh:** 45 003 quadratic tetrahedra (290 k degrees of freedom), made with OpenCascade + TetGen (`mesh.py`).
- **Material:** aluminium 6061-T6, E = 69 GPa, ν = 0.33, ρ = 2700 kg/m³.
- **Load case:** the worst case from `design_calcs.py`, with the arm horizontal:
  - J2 bore fixed.
  - J3 bore: 93.4 N downward and 36.3 N·m about the joint axis. These are the loads from link3, the wrist, the 1.5 kg spindle and the 50 N cutting force.
  - The link's own weight.
- **Solver:** scikit-fem, conjugate gradient with an algebraic multigrid preconditioner (`solve.py`).

## Results

| | Hand calculation | FEA | Difference |
|---|---|---|---|
| Deflection at J3 | 0.091–0.102 mm | 0.092 mm | within range |
| Bending stress at 70 mm (pocket start) | 2.93 MPa | 3.00 MPa | +2 % |
| Bending stress at 100 mm | 2.78 MPa | 2.72 MPa | −2 % |
| Bending stress at 200 mm | 2.30 MPa | 2.33 MPa | +1 % |
| Peak von Mises | — | 3.8 MPa (hub-to-bar transition) | — |
| Safety factor on yield (275 MPa) | 94 (nominal) | 72 (peak) | — |

![FEA vs hand calculation](link2_fea_vs_hand.png)

The beam calculation matches the FEA within about 3 % along the whole link. The FEA also finds the stress concentration at the transition from the hub to the bar, which beam theory can't capture. Even there the safety factor is 72, so link2 has a lot of margin left for further lightening.

```bash
pip install cadquery-ocp tetgen scikit-fem pyamg matplotlib
python3 mesh.py ../ansys/link2.step 3.0 800   # surface deflection [mm], max tet volume [mm^3]
python3 solve.py
python3 plot.py
```
