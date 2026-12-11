- **Sweeps are measured before they are built, and a sweep that would be wrong is refused** (kernel decisions 86003 to
  86007). Silent wrong volumes are made impossible:

  | Before 0.12, built and valid | Volume | Now |
  |---|---|---|
  | Disc along a spline at 1.02 and 1.1 times its tightest radius | Pappus (wrong: it folds) | `modeling.sweep-too-tight` |
  | Disc along a planar spline at 1.5 times its tightest radius | Pappus (wrong) | `modeling.sweep-too-tight` |
  | Transformed corner of 30° | −6.7% | refused, or exact with `Mitred` |
  | Transformed corner of 90° (a disc) | −50% | refused, or exact with `Mitred` |
  | Transformed corner of 150° | −93% | refused, or exact with `Mitred` |
  | Transformed corner of 179° | 0.006 for 80 | refused (`modeling.sweep-corner-too-tight` with a rule) |
  | Turn of 0.5° under OCCT's 0.57° corner tolerance | −1.9e-5, tilted | a corner, by its rule |
  | Closed 3D loop, corrected Frenet frame | failed to close | closes: the closing twist is spread |

  New codes: `modeling.sweep-corner` (values `join`, `angle`), `modeling.sweep-corner-too-tight` (values `edge`,
  `trimmed`, `length`), `modeling.sweep-too-tight` (values `radius`, `extent`, `at` and the point) and
  `modeling.sweep-up-along-path`.
- **Breaking: every `Operations.Sweep` form returns `Result<Swept<T>>`**: the shape (`.Value.Shape`) with its
  `SweepReport` (the frame, the largest twist, the closing twist, the tightest bend and the corners), as
  `ControlledLoft` returns its report. Where code read `Sweep(…).Value`, it reads `Sweep(…).Value.Shape`.
- **Breaking: a sweep's path is an `IShape1D`** (an edge, wire, `Curve`, `Helix`, line object), not a kernel `Shape`:
  pass the curve itself, not `curve.AsShape()`. The forms taking a list of edges stay.
- **Breaking: `ModelSweepOptions.Frame` replaces `IsFrenet`, `Normal` and `Binormal`; the `SweepGuide` class is
  removed.** `ModelSweepFrame.MinimalTwist` (the default) turns the section no more than the path's bending makes it;
  `ModelSweepFrame.Up(axis)` keeps its attitude to a direction, which on a helix about the axis is the old Frenet frame
  exactly: a thread or a spring writes `Frame = ModelSweepFrame.Up(axis)` where it wrote `IsFrenet = true`. On a path
  whose slope against the axis changes, the section keeps the tilt it starts with and doesn't stay square to the path,
  so the sweep holds less than the section's area times the length (31.07 against 31.38 on a climbing spline).
  `ModelSweepFrame.Rail(curve)` turns it towards a curve, by length: write it where `Binormal = curve` was. The fixed
  `Normal`, whose section didn't stay square to the path, is gone without a replacement. The frame asked is the only one
  tried: `modeling.sweep-frame-changed` is removed, as no other frame is fallen back on.
- **Breaking: `ModelSweepOptions.Corners` replaces `Transition`; corners are refused by default, and the transformed
  corner is gone.** A join turning by more than `Constants.AngularTolerance` (1e-5°) is a corner: `SweepCorners.Refuse`
  (the default) fails with `modeling.sweep-corner`; `SweepCorners.Mitred` (the old `RightCorner`) and
  `SweepCorners.Round` (`RoundCorner`) treat it. Write `Corners = SweepCorners.Mitred` where `Transition =
  TransitionMode.RightCorner` was, and choose one where a path with corners was swept with the default.
- Figures that move with the minimal-twist frame on 3D paths: a rounded rectangle along a 3D spline holds 35.556833
  where it held 35.556907; four mixed sections along a 3D spline now cross themselves and are refused
  (`construction.sweep-folds`); a two-section sweep that asked for the fixed normal (5, 0, 1) held 19.83, and in the
  default frame holds 6.981, as the corrected Frenet frame did; the introductory example 14's 45° corner, transformed
  by default to 91398.22 (6.8% short), is mitred, 98018.448. Planar paths are unchanged.
