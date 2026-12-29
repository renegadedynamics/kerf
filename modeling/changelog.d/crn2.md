### Added: a chamfer on a face too narrow for it says so (lane CRN2)

- **`Chamfer` warns with `fillet.past-face-end` wherever a face beside an edge is too narrow for it** anywhere along the edge, with the edge, the face, where
  it runs out and the most that fits (kernel decisions 89621 and 89622). Some of these were built without a word. The shapes are the same.
- **Not judged**, and so without that warning: modes other than `ByDistances`, `CheckResult` off, edges other than lines, circles and arcs, faces other than planes, cylinders
  and cones, some chamfers by an angle, and what lies past a seam that a face carries on smoothly over (kernel decision 89621).
- **`FindMaximumChamferDistance` stops at the width of the faces beside the edges in those cases too**, as it takes no result with that warning.
- **`Chamfer` warns with `fillet.through-wall` where it goes through the wall of a pocket beside the edge** (kernel decision 89623).
