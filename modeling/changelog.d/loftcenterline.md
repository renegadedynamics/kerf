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
    from it builds, on a planar centerline however far). A ring, end weights other
    than 1, a Curvature end and a rounded nose along a centerline are `modeling.loft-options-conflict` in this release;
    a tapered Perpendicular end leaves at its angle and the centerline's pace.
  - Along a closed centerline the loft runs its way from the first section, through its start where the sections lie
    past it.
- `ControlledLoft`'s fold proof tests a patch passing an end cap's plane against the cap's outline rather than its box,
  so a loft that passes beside a cap (the next coil of a spring) is no longer refused as running into itself.
- **`ControlledLoft` takes rails and tilted sections along a centerline** (decisions 89810 to 89814).
  - Rails: each is followed where it crosses the plane square to the centerline, so the loft stays square to it; exact
    for a straight rail along a line and a circle about an arc's axis, fitted elsewhere within the centerline's
    tolerance (a straight rail or a circle proved so from its poles; a fit smooth across the rail's own knots, its
    `Deviation` measured over every span of the rail and held to the centerline's tolerance). A rail that runs back along
    the centerline is `modeling.loft-rail-crosses-twice`. Bounded: at most 2,500 poles along the centerline for the rails'
    fits and 80,000 in all, else `modeling.loft-inexact` within seconds, saying to draw the rail with fewer points or
    knots (decision 89815). A fitted rail's fit runs to half the centerline's tolerance (the bend has the rest), so it
    follows its rail less closely than the first cut of this release did (about 1e-8 mm against 1e-12 on an arc's rail,
    with half the poles), always within that tolerance. Two rails whose maps agree at the loft's seventeen places but not
    between them now blend across the column (decision 89817; they were refused as `construction.curves-apart`).
  - Tilted sections: a section's tilt is blended out over the spans beside it, the rest stays square; no fixed limit
    (a 45° mitre builds), refused only where the loft would run back along the centerline
    (`modeling.loft-section-not-square`), the crossing is ambiguous (`modeling.loft-centerline-ambiguous`) or the bend is
    too tight. Perpendicular there is square to the section. A square section, set off its centerline anywhere in its
    plane, stays at its square crossing as before (decision 89816). `CenterlineReport.Tilts` and `LargestBlendTilt` are new;
    `LargestTilt` now measures the spans held square only.
  - Rails with a tilted section are `modeling.loft-options-conflict` in this release.
