# ANSYS Static Structural set-up for link2

The same load case as `../fea/`, ready to run in ANSYS Workbench (Student 2025 R1).

1. **Geometry:** in Static Structural, right-click Geometry, choose Import Geometry and pick `link2.step`. Units are mm. The link runs along +Y, J2 is at Y = 0, J3 is at Y = 400, and the bore axes run along X.
2. **Material:** in Engineering Data, add aluminium 6061-T6 (E = 69 GPa, ν = 0.33, ρ = 2700 kg/m³, yield 275 MPa) and assign it to the body.
3. **Mesh:** element size 3 mm, quadratic elements. Refine to 1.5 mm at the hub-to-bar fillets.
4. **Supports and loads:**
   - Fixed Support on the J2 bore face (Y = 0).
   - Standard Earth Gravity in −Z.
   - Remote Force of 93.4 N in −Z on the J3 bore face (Y = 400).
   - Moment of 36.3 N·m about −X on the J3 bore face.
5. **Results:** Total Deformation, Equivalent (von Mises) Stress, Normal Stress Y.

Expected results, from the hand calculation and `../fea/`:
- Deformation at J3: about 0.09 mm.
- Normal stress Y in the flange: about 3.0 MPa where the pocket starts.
- Peak von Mises: about 3.8 MPa at the hub-to-bar transition.
