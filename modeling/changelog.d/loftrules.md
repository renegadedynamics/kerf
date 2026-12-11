- **Loft rules: `ModelLoftOptions.Interpolation`, one rule between a controlled loft's sections** (decisions 85001,
  85003, 85004 and 85007; the guide's `ControlledLoft`). `LoftInterpolation.Smooth`, the default, is the loft as it was,
  to the bit. `LoftInterpolation.Straight` runs straight from each section to the next, with an edge along each section
  within the loft, and never strays past its sections; its faces either side of a section are proved to meet only
  along it (creases that come very near each other without crossing may not be proved, and are refused as
  `modeling.loft-not-proved`). `LoftInterpolation.NoOvershoot` is slope-continuous, with an edge along each section
  within the loft, and keeps each point's way between its two sections in the loft's own frame: proved where
  neighbouring sections are scaled about the loft's axis at one pace or moved along it, unturned, of one kind of curve
  with the same rational weights. That guarantee covers straight lofts only: elsewhere NoOvershoot is measured, not
  proved, and can stray. Stretched sections (an ellipse changing its aspect) measure nothing to rounding; sections that
  twist, move sideways while they grow (5% in a case tested) or change kind (circle, square, circle: 1.4%) stray, and
  warn. Round a bend NoOvershoot can swing out (an elbow of circles at 0°, 20° and 90°: 16%; a U-bend: 29%; seven
  sections of a helix: 30%), and is measured and warned there as Smooth is, past its own threshold. An out-of-range `Interpolation` throws
  `ArgumentOutOfRangeException`. A banded loft (Straight, NoOvershoot) has a band of faces for each span, so more faces
  than a Smooth one. New code: `modeling.loft-monotone-stops`, a NoOvershoot loft that would stop dead at a section
  (value `section`, counted from 0).
- **The overshoot, on every loft: `LoftReport.Overshoot`, and the warning `modeling.loft-overshoot`** (decision 85006).
  How far the loft strays past its sections between neighbours, as a share of its largest section's size, in which
  span, where, and whether that is proved from its poles or measured. Where neighbouring sections turn to each other (a
  bend, a ring) the loft is also compared with the region the two sections sweep round the bend, which they set alone,
  so a bend isn't counted as straying: like sections that follow the bend measure 0, and any departure from it is
  measured. Past 5e-2 for Smooth, and 1e-6 for Straight and NoOvershoot, the result warns, its
  values `largest`, `span`, `x`, `y`, `z`, `threshold`, and for a NoOvershoot loft with an end condition whose span
  doesn't bend `largest-start-weight-without-overshoot` or `largest-end-weight-without-overshoot`.
- **Results made loud: calls that built quietly in 0.11.0 and now warn `modeling.loft-overshoot`.** The geometry is
  unchanged; each of these strays past its sections by more than 5% of its largest section, and said nothing:
  - circles r 10, 10.5 and 10 at z 0, 0.5 and 30, square at the start at weight 0.1: a valid solid ±148 mm wide
    reaching z 129 (`largest` 13.1);
  - **a Smooth loft with an end condition on a vase-like body, at any weight**: circles r 10, 20, 20, 10 at z 0, 10,
    20, 30, square at both ends, bulge 7.0% at weight 1 and still 7.0% at weight 0.01; square at the start alone at
    weight 0.01, 5.8%; `Along` ends 5.8% to 6.4%. Lowering the weight doesn't quiet it; `LoftInterpolation.NoOvershoot`
    does (0, proved);
  - **unevenly spaced sections under Smooth**: the same circles at z 0, 2, 25, 30 bulge 18.5%, and a ring of circles
    whose sizes change unevenly round it (r 5, 8, 5, 6, 5 at 0, 0.3, 2, 3.5 and 5 rad round a radius of 40) 42%;
    NoOvershoot keeps between them where it applies (not to a ring), Straight always;
  - **Smooth lofts that swing out round a bend**: circles r 5 square to an arc of radius 40 at 0°, 60°, 120° and 180°
    (a U-bend) leave their tube by 26% of r; seven circles over a turn of a helix of radius 40 and pitch 30, 24%; the
    elbow at 0°, 45° and 90° square at both ends at weight 2, 23%, or square at the start alone at weight 1, 25%;
  - any other Smooth loft bulging more than 5% between its sections; of the tests, the five ellipses and the Ds among
    ellipses, each turning 30° a section, paired evenly and falling back (5.5% and 16%).

  Like sections that follow a bend (a ring, an elbow, square ends that follow it) don't warn for the bend; a loft that
  leaves the bend's tube is measured by how far, and warns past its threshold.
- **Breaking: `LoftEnd` is `SectionCondition`, and `LoftEnd.Normal` is `SectionCondition.Perpendicular`** (decision
  85002). `ModelLoftOptions.Start` and `End`, and `LoftReport.EndReport.Requested`, are `SectionCondition`s. Rename
  `LoftEnd.Free` to `SectionCondition.Free`, `LoftEnd.Normal(w)` to `SectionCondition.Perpendicular(w)`, and
  `LoftEnd.Tangent(faces, w)` to `SectionCondition.Tangent(faces, w)`; the weights mean what they did. New:
  `SectionCondition.Along(direction, weight)`, leaving (or arriving) along a direction, met exactly; a direction within
  1e-3 of the section's plane or against the loft's way fails with `modeling.loft-direction-not-along` (values
  `section`, counted from 0, and `cosine`).
- **Breaking: options that conflict fail with `modeling.loft-options-conflict`, not an `ArgumentException`** (decision
  85005). A closed loft with an end condition threw; it now returns a failed result with the code, as do a closed loft
  with `NoOvershoot` and a `Straight` loft with an end condition (new combinations). Code that caught the exception
  should check the result's code.
- **Breaking: `LoftReport` has two new required members, `Interpolation` and `Overshoot`.** Code that makes a
  `LoftReport` itself (a test double, a deserializer) must set them, for example `Interpolation =
  LoftInterpolation.Smooth` and `Overshoot = new LoftReport.OvershootReport { Largest = 0, Span = 0, At = seam, Proved
  = false }`. `OvershootReport` has init properties, so members can be added to it later without a break. Tangent ends
  stay refined to within 1e-7 rad, measured (`EndReport.AngleFromRequested`).
