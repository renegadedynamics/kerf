### New: `Surfaces.Gordon`

- **`Surfaces.Gordon`** (decision 92901): the Gordon surface through a network of profiles and guides (OCCT's
  `GeomFill_Gordon`), with `GordonSurface` (the surface, whether it was approximated, the contact gap, where each curve
  lies on it, and `Deviation`, a `Figure`) and `construction.gordon-failed`. The surface is measured against its curves
  on every knot span (96102): an exact one farther than the tolerance is refused, or with `allowApproximate` returned as
  approximate. It checks nothing more than that: a curve meeting another twice, near misses within the tolerance, and
  folds pass through. Use Kerf.Modeling's `NetworkSurface`, which refuses them.
- **Intended differences from native OCCT:** a network of polynomial curves is built at the curves' own degree (95901),
  not rational at three times it, and one of arcs of one kind at about a third of native's degree (98001), each the same
  surface with far fewer poles; and a network whose two families' weights disagree, which native builds up to about 2%
  of its size off one family and calls exact, holds both to rounding (96101).
