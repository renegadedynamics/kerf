- **Loft rules: `ModelLoftOptions.Interpolation`, one rule between a controlled loft's sections** (decisions 85001,
  85003, 85004 and 85007; the guide's `ControlledLoft`). `LoftInterpolation.Smooth`, the default, is the loft as it was,
  to the bit. `LoftInterpolation.Straight` runs straight from each section to the next, with an edge along each section
  within the loft, and never strays past its sections; its faces either side of a section are proved to meet only
  along it. `LoftInterpolation.NoOvershoot` is slope-continuous, with an edge along each section within the loft, and
  keeps each point's way between its two sections in the loft's own frame: proved where neighbouring sections are
  scaled, stretched or moved along the loft, unturned and of one kind of curve, measured elsewhere. A banded loft
  (Straight, NoOvershoot) has a band of faces for each span, so more faces than a Smooth one. New codes:
  `modeling.loft-monotone-stops`, a NoOvershoot loft that would stop dead at a section (value `section`).
- **The overshoot, on every loft: `LoftReport.Overshoot`, and the warning `modeling.loft-overshoot`** (decision 85006).
  How far the loft strays past its sections between neighbours, as a share of its largest section's size, in which
  span, where, and whether that is proved from its poles or measured. Past 5e-2 for Smooth, and 1e-6 for Straight and
  NoOvershoot, the result warns, its values `largest`, `span`, `x`, `y`, `z`, `threshold`, and for a NoOvershoot loft
  with an end condition `start-weight-without-overshoot` or `end-weight-without-overshoot`. **A silent result made
  loud:** circles r 10, 10.5 and 10 at z 0, 0.5 and 30, square at the start at weight 0.1, built a valid solid ±148 mm
  wide reaching z 129 without a word; it now warns (`largest` 13.1). Smooth lofts that bulge more than 5% between their
  sections, which built quietly, now warn: of the tests, the five ellipses and the Ds among ellipses, each turning 30°
  a section, paired evenly and falling back (5.5% and 16%).
- **Breaking: `LoftEnd` is `SectionCondition`, and `LoftEnd.Normal` is `SectionCondition.Perpendicular`** (decision
  85002). `ModelLoftOptions.Start` and `End`, and `LoftReport.EndReport.Requested`, are `SectionCondition`s. Rename
  `LoftEnd.Free` to `SectionCondition.Free`, `LoftEnd.Normal(w)` to `SectionCondition.Perpendicular(w)`, and
  `LoftEnd.Tangent(faces, w)` to `SectionCondition.Tangent(faces, w)`; the weights mean what they did. New:
  `SectionCondition.Along(direction, weight)`, leaving (or arriving) along a direction, met exactly; a direction within
  1e-3 of the section's plane or against the loft's way fails with `modeling.loft-direction-not-along` (values
  `section`, `cosine`).
- **Breaking: options that conflict fail with `modeling.loft-options-conflict`, not an `ArgumentException`** (decision
  85005). A closed loft with an end condition threw; it now returns a failed result with the code, as do a closed loft
  with `NoOvershoot` and a `Straight` loft with an end condition (new combinations). Code that caught the exception
  should check the result's code.
- `LoftReport.Interpolation` says the rule the loft took. Tangent ends stay refined to within 1e-7 rad, measured
  (`EndReport.AngleFromRequested`).
