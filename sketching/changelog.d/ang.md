### Angles are `Angle` (unit ANG)

Kerf.Sketching takes and gives `Kerf.Geometry.Angle` where it took and gave degrees, and solves as it did: the solver is
given the angle's degrees, the number the sketch held before, so a sketch made in degrees solves to the bit (decision
41005).

- `Angle(id, first, second, Angle angle)`, `Rotated(id, copy, original, center, Angle angle, multiplier)` and
  `SweepAngle(id, arc, Angle angle)`: the parameter is an `Angle`, named `angle` (was `degrees`).
- `SketchConstraint.Value` is split: `Distance` (millimetres) and `Angle` (for `Angle`, `SweepAngle` and `Rotated`).
- `SketchMeasure(Id, Distance, Angle)`, likewise; `SketchSolution.Measure(dimension)` returns a `SketchMeasure`.
- `WithValue(id, Angle)` is new; `WithValue(id, double)` refuses an angle's constraint, naming it.
- `SketchArc.SweepAngle` is an `Angle`, in degrees in [0°, 360°).

| Kind | Old | New |
|---|---|---|
| Parameter | `ConstrainedSketch.Angle(degrees)`, `Rotated(degrees)`, `SweepAngle(degrees)` (`double`) | `angle` (`Angle`) |
| Member | `SketchConstraint.Value` | `Distance` or `Angle` |
| Member | `SketchMeasure.Value` | `Distance` or `Angle` |
| Retype | `SketchSolution.Measure` (`double`) | `SketchMeasure` |
| Retype | `SketchArc.SweepAngle` (`double`) | `Angle` |
