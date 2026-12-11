- **Sweeps are measured before they are built, and a sweep that would be wrong is refused** (kernel decisions 86003 to
  86007). Each silent wrong volume found is now refused, made right, or said:

  | Before 0.12, built and valid | Volume | Now |
  |---|---|---|
  | Disc along a spline at 1.02 and 1.1 times its tightest radius | Pappus (wrong: it folds) | `modeling.sweep-too-tight` |
  | Disc along a planar spline at 1.5 times its tightest radius | Pappus (wrong) | `modeling.sweep-too-tight` |
  | Transformed corner of 30° | −6.7% | refused, or exact with `Mitered` |
  | Transformed corner of 90° (a disc) | −50% | refused, or exact with `Mitered` |
  | Transformed corner of 150° | −93% | refused, or exact with `Mitered` |
  | Transformed corner of 179° | 0.006 for 80 | refused (`modeling.sweep-corner-too-tight` with a rule) |
  | Turn of 0.5° under OCCT's 0.57° corner tolerance | −1.9e-5, tilted | a corner, by its rule |
  | Closed 3D loop, corrected Frenet frame | failed to close | closes: the closing twist is spread |
  | Any sweep at a thousandth of the size (a steep helix, a rectangle) | up to +1.1% | within 1e-4, and said |

  New codes: `modeling.sweep-corner` (values `join`, `angle`), `modeling.sweep-corner-too-tight` (values `edge`,
  `trimmed`, `length`), `modeling.sweep-too-tight` (values `radius`, `extent`, `at` and the point) and
  `modeling.sweep-up-along-path`.
- **A sweep's surfaces are fitted to its sections' size** (review 1, M1): to 1e-4 of the sections' reach from the path,
  up to a reach of 1, and 1e-4 beyond, where they were fitted to an absolute 1e-4 whatever the size, so a sweep a
  thousandth of the size was up to 1.1% off with nothing said. The fit is never finer than 1e-6 (ten times the least
  tolerance a shape keeps): below a reach of 1e-2 it is coarser than 1e-4 of the reach, and the sweep says so,
  `geometry.conversion-inexact` (values `largest`, the fit, and `tolerance`, 1e-4 of the reach). Sweeps of sections
  reaching 1 or more are fitted as before.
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
  (the default) fails with `modeling.sweep-corner`; `SweepCorners.Mitered` (the old `RightCorner`) and
  `SweepCorners.Round` (`RoundCorner`) treat it. Write `Corners = SweepCorners.Mitered` where `Transition =
  TransitionMode.RightCorner` was, and choose one where a path with corners was swept with the default.
- **Breaking: `PlacementAt` and `Placements` default to `CurveFrameMode.MinimalTwist`**, where they defaulted to
  `Frenet`, so a section placed on a path lies in the frame the sweep carries it in. On a planar path the placement is
  the same except past an inflection, where Frenet's normal flips to the other side; on a 3D path it differs by the
  turn Frenet makes about the tangent. **Migration:** write `frameMode: CurveFrameMode.Frenet` to keep the old placement.
- Figures that move with the minimal-twist frame on 3D paths: a rounded rectangle along a 3D spline holds 35.556833
  where it held 35.556907; four mixed sections along a 3D spline, placed with `PlacementAt`, build at 46.788942 (the
  corrected Frenet sweep failed and fell back on Frenet, 46.788903); placed in Frenet frames, which are 11.7°, 152.1° and
  161.1° off the sweep's there, their surface crosses itself and is refused (`construction.sweep-folds`); a two-section sweep that asked for the fixed normal (5, 0, 1) held 19.83, and in the
  default frame holds 6.981, as the corrected Frenet frame did; the introductory example 14's 45° corner, transformed
  by default to 91398.22 (6.8% short), is mitered, 98018.448. Planar paths are unchanged.
- **Breaking: `SweepReport.ProfileExtent` is `TightestExtent`, and the report's corner record `SweepCorner` is
  `SweepCornerReport`**, so the tightest bend's fields share a prefix and the record isn't taken for the rule
  (`SweepCorners`). `SweepReport` gains `LargestTilt` and `TiltPoint`, positional after the tightest bend's fields: code
  that constructs or deconstructs it by position adds them. `LargestTwist` is unwrapped, so it may pass 180° (an up
  direction on a steep helix: 448.3°, reported before wrapped into a half turn).
- An up direction that tilts the section more than 1° off square to the path warns, `modeling.sweep-tilted` (values
  `degrees`, `x`, `y`, `z`), and the report gives the tilt and where it is; one the path's tangent comes within 1e-3 rad
  of anywhere, proved between samples from the curvature, is `modeling.sweep-up-along-path`.
- A closed path with corners round which the minimal-twist frame comes back turned (a closed 3D polygon) fails as
  `construction.sweep-closed-corners-turned`, saying to fillet its corners, where it failed as crossing itself or
  invalid; a mitered corner where a straight edge meets a curved one, which OCCT's miter often can't build, adds to its
  failure to use `SweepCorners.Round` or end the curve straight.
- Fixed false refusals: a rib reaching nearly to its arc's centre, a square offset from a twisting loop (kernel decisions
  86011, 86012). The tightest ratio no longer depends on the size of the sweep (0.2319 at size 1 and 0.2748 at 1000 for an
  L along straight runs, now 0.274768 at both; kernel decision 86014).
- A face with holes is swept as the outer sweep with the holes' sweeps inside it, without a Boolean: as cavities round
  a closed path, and along an open path as one shell with a ring at each end (kernel decision 86017). A tube along a
  closed spline at a thousandth of the size took 11.7 to 22 s, now 0.24 to 0.32 s; at size 1, 0.83 s, now 0.25 to
  0.7 s. Along an open spline: 4.3 s and 0.9 s, now 0.13 s and 0.2 s.
- A small sweep whose surfaces are exact (lines and arcs swept along lines and arcs) no longer says its fit is coarse
  (kernel decision 86019).
- `PlacementAt(0)` in the minimal-twist frame no longer carries the frame along the curve: 0.19 ms on filleted straight
  runs, where Frenet takes 0.04 ms; a placement further along costs up to about 2.4 times Frenet's (kernel decision 86016).
- An up direction on ordinary 3D splines builds again where its tangents keep well off it (kernel decision 86015).
