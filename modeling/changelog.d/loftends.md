- **`ControlledLoft` takes a curvature-continuous (G2) end: `SectionCondition.Curvature(faces, weight)`** (decisions 89702
  to 89706; the guide's "A loft you control").
  - Tangent to the faces as `Tangent` is, and bending across the section as they do, so reflections run on smoothly
    from the faces into the loft. Only the curvature square to the faces is matched; the loft's change of speed along
    itself is left free.
  - Measured on the made surfaces: `LoftReport.EndReport.CurvatureDifference` (and `CurvatureDifferenceAt`) is the
    largest difference in normal curvature across the section, over the larger of the faces' curvature and one over the
    section's size, at nine points across each face. Past 1e-6 the loft is refused with `modeling.loft-inexact`, naming
    the section and the place.
  - Two of the faces that meet smoothly at a point of the section but bend differently across it there (a flat side
    meeting a round end, cut at a slant) fail with the new `modeling.loft-faces-curvature-differ`, its values the
    section, the point and both curvatures: no surface can follow both.
  - It adds a row along the loft, so lofts with it have more poles: two sections with it at both ends are cubics with
    two knots between them.
  - `Smooth` lofts only, without rails, at ends with edges: with `NoOvershoot` (whose spans leave no second derivative
    free), `Straight`, rails (which set the loft's second derivative at its ends) or at a point, it fails with
    `modeling.loft-options-conflict`.
- **`SectionCondition.Perpendicular` takes a taper: the take-off (draft) angle** (decision 89701).
  - `Perpendicular(weight, taper)` leaves the section leaning off square by `taper` all round, with
    `ModelExtrudeOptions.Taper`'s sign: positive narrows the loft away from the section (a hole widens), negative widens
    it. At a corner the loft runs along the line where the two sides' leaning planes meet. The weight is the take-off
    weight. Met within 1e-7 rad, measured (`EndReport.AngleFromRequested`, against the leaning planes).
  - Within 90° of square less 1e-3 rad (`ArgumentOutOfRangeException` past it). A tapered open section or point fails
    with `modeling.loft-options-conflict`; a section that isn't planar with `not-planar`, as before.
  - **Breaking (binary only):** `Perpendicular`'s constructor gains the optional `taper`, so code compiled against the old
    constructor must be rebuilt; source is unchanged. Untapered, a loft builds exactly the poles it built before.
