### Results change

- **Edges made by Booleans, sweeps and faces on found planes no longer state less than their distance from their faces**
  (decisions 99501, 99502): the Booleans' section-edge tolerance (an optimizer's figure), the sweep's and the pipe's
  (even samples) and `BRepLib_MakeFace` on the plane fitted through a wire (the edges' old tolerances) are covered by the
  every-span measure, which is stated, with a margin of a part in a thousand, where it finds more. A sweep goes on
  stating twice what its samples find, as OCCT does, and the measure only where that falls short of it. Tolerances move
  by up to 0.8% in the Booleans of OCCT's corpus (cells_test, bug31850); by more in sweeps and pipes, whose samples can
  miss a peak (bug32444's edge 8.01e-6 to 9.79e-6; edges of pipe3 OCCT states 1e-7, up to 1.7e-4); and from 1e-7 to 3.9e-7
  on offset/H3's face, whose check reports two faults where OCCT's script expects ten. A vertex a Boolean places by those
  tolerances can move within its own: volumemaker/G8's by 1e-11, and one of volumemaker/E4's by 0.0042, to the other of
  the two crossings its tolerance of 0.0042 covers (decision 99508).
- **The curve on a plane of an edge placed with a scale runs at the edge's parameter** (decision 99501): it ran at the
  placement's scale times it (OCCT's `BRep_Tool::CurveOnPlane`), 1.26e-3 off a 1.26e-3 edge of bug26330's loft; the
  every-span measures read such edges point by point, as the proof does.
- **Sweeps state their edges by the every-span measure whatever their faces' statement, and `BRepLib::BuildCurve3d`
  states what its fit reached** (decisions 99502, 99504): Draw-lite's `buildsweep`, which keeps OCCT's face tolerances,
  left bug32444's edge between two fitted faces at 8.01e-6, 9.78e-6 from the second; a 3D curve fitted to a curve on a
  surface was stated at the tolerance asked however far the fit ended.
- **A sweep along a path that comes to rest at its end keeps its frame there** (decision 99505): the Frenet law's side
  probe at a singular end stepped past the curve's end on the short pieces the sweep's approximation cuts, and the
  tangent came out reversed. bug23706_3's pipe had faces folding within 1e-5 of the end (area 57.69, an edge 0.23 off a
  section 0.22 wide, stated 0.079); its faces are now within 4.7e-4 and their area is 1.678, OCCT's script's.
- **A modified edge on a closed surface no longer keeps a placeholder curve** (decision 99506): `BRepTools_Modifier`
  paired the new curve of an edge that had two curves on a surface with the line along U at V = 0 until the edge's second
  use replaced it, and a piece of a seam used once (a Boolean cut its other side away) kept it: draft/angle/J9's
  drafted edge carried a curve 31.6 from it at a tolerance of 1e-7. The first curve is stored alone; seams end as before.
  Drafts of a flat face lying along a seam, refused until now for that curve, build (a cylinder cut in half at its seam).
- **Sweeps whose fitted faces end in very narrow knot spans no longer throw an ArgumentException** (decision 99507): the
  crossing check's grid doubled back on itself there. They are refused as before where the faces cross, and build where
  only the doubled grid did.
