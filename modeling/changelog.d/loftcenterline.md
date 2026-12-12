- **`ControlledLoft` takes a centerline** (decisions 89801 to 89806; the guide's "A loft along a centerline").
  - `ModelLoftOptions.Centerline` holds the loft square to a curve: each section is carried along it in the frame a
    sweep uses (`CurveFrameMode.MinimalTwist`), and blended to the next by the loft's rule, so every section of the
    loft between them lies in the plane square to the centerline. Exact on lines, circular arcs and smooth chains of
    them; elsewhere fitted at degree 5 within 1e-9 of the loft's size (at least 5e-8 mm), or refused as `modeling.loft-inexact`
    within seconds where one stretch's fit would take too much work. Holes, tags, connectors,
    point ends (sharp) and the end conditions (at the centerline's pace, weight 1) work as before.
  - `LoftReport.Centerline` says where each section sits on it, how far the loft as made is from square to it and from
    the loft as defined, whether it was fitted, and its tightest bend.
  - Sections must sit square to it (place them with its `PlacementAt`): else `modeling.loft-section-not-square`. New
    codes `modeling.loft-centerline-misses`, `modeling.loft-centerline-ambiguous`, `modeling.loft-centerline-corner`
    and `modeling.loft-centerline-too-tight` (a loft reaching past a bend's center; reaching away
    from it builds, on a planar centerline however far). Rails, a ring, end weights other
    than 1, a Curvature end and a rounded nose along a centerline are `modeling.loft-options-conflict` in this release;
    a tapered Perpendicular end leaves at its angle and the centerline's pace.
  - Along a closed centerline the loft runs its way from the first section, through its start where the sections lie
    past it.
- `ControlledLoft`'s fold proof tests a patch passing an end cap's plane against the cap's outline rather than its box,
  so a loft that passes beside a cap (the next coil of a spring) is no longer refused as running into itself.
