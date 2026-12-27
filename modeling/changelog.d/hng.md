### Fixed: subtracting or intersecting a ball could run for days (lane HNG)

- **Fixed: `Subtract` and `Intersect` with a `Sphere` whose pole comes near the other shape's side could run for days, and
  `Cancellation.Within` didn't stop them** (issue 247; kernel decisions 86701 to 86704). The issue's cut and common now
  come out right, in seconds, with the warning `boolean.retried-with-spheres-turned`. A time limit stops them on time.
- **A result made after an attempt was stopped so is proved right or refused**, and one given has the warning
  `boolean.curve-ran-away` (kernel decision 86705).
- **Results change:** some Booleans with small tools at a seam or a pole that were refused are now made (133 of 508
  refused among 24,000 random ones).
