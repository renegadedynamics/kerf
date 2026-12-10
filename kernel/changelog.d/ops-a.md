- **Breaking: `EdgeChamfer` is made by its factories** (decision 66001): `EdgeChamfer.Symmetric(edge, d)`,
  `EdgeChamfer.Distances(edge, d1, d2, referenceFace?)` and `EdgeChamfer.DistanceAngle(edge, d, angle, referenceFace?)`
  replace `new EdgeChamfer(edge, d, secondDistance?, angle?, referenceFace?)`. A spec can't hold both a second distance
  and an angle any more. A distance that isn't finite and more than zero, or an angle outside (0°, 90°), is refused when
  the spec is made (`ArgumentOutOfRangeException`), not when the chamfer runs. The properties are read-only outside the
  kernel, so `with` no longer recombines them. `SecondDistance` is null for a symmetric chamfer and for one by an angle.
- **Changed: a broken chamfer at an angle doesn't say to try a smaller length** (decision 66002). OCCT's chamfer by an
  angle built some lengths and not smaller ones, so the advice wasn't true; a chamfer by distances keeps it.
- **Fixed: the tight-corner check of a chamfer by an angle takes the faces' angle** (decision 66002). It took the other
  side as `distance·tan(angle)`, right only where the faces are square; elsewhere it is the law of sines with the
  faces' opening, and an angle that can't close isn't collapsed but left to the chamfer to refuse.
