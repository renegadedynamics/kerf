- **Fixed: `SectionCurve` far from the origin** (kernel decisions 97901, 97902): 1e6 away it was 4.3e-5 from the true
  curve (6e-8 at the origin) and refused finer tolerances as `modeling.intersection-tangent`, a wrong reason. It is now as
  accurate as at the origin, and a tolerance finer than the coordinates can hold (50 times the double precision of the
  largest coordinate: 1.1e-6 at 1e8) is refused `modeling.curve-inexact`, naming that floor; a curve within the floor of
  the true one (a plane tangent to a cylinder along a line, an exact ellipse) is taken as exact, without a warning.
- **Fixed: `ProjectedCurve` onto quadrics far from the origin** (kernel decision 97901): refused at every tolerance 1e6 away,
  it now builds as at the origin.
- **Fixed: `Fillet` 1e8 from the origin** and `Hollow` 3e6 and 1e8 from it (kernel decisions 97901, 97903), which failed at
  every tolerance.
