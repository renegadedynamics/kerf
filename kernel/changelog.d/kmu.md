### Results change

- **Edges made by Booleans, sweeps and faces on found planes no longer state less than their distance from their faces**
  (decisions 99501, 99502): the Booleans' section-edge tolerance (an optimizer's figure), the sweep's and the pipe's
  (even samples) and `BRepLib_MakeFace` on the plane fitted through a wire (the edges' old tolerances) are covered by the
  every-span measure, which is stated, with a margin of a part in a thousand, where it finds more. Tolerances move by up
  to 0.8% in the Booleans of OCCT's corpus (cells_test, bug31850), from 0.079 to 0.232 on bug23706_3's pipe, from 1e-7 to
  3.9e-7 on offset/H3's face, whose check reports two faults where OCCT's script expects ten.
- **The curve on a plane of an edge placed with a scale runs at the edge's parameter** (decision 99501): it ran at the
  placement's scale times it (OCCT's `BRep_Tool::CurveOnPlane`), 1.26e-3 off a 1.26e-3 edge of bug26330's loft; the
  every-span measures read such edges point by point, as the proof does.
- **Sweeps state their edges by the every-span measure whatever their faces' statement, and `BRepLib::BuildCurve3d`
  states what its fit reached** (decisions 99502, 99504): Draw-lite's `buildsweep`, which keeps OCCT's face tolerances,
  left bug32444's edge between two fitted faces at 8.01e-6, 9.78e-6 from the second; a 3D curve fitted to a curve on a
  surface was stated at the tolerance asked however far the fit ended.
