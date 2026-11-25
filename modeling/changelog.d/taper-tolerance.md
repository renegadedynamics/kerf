- **A tapered `Extrude` with lofted sides is judged by its sides, not its volume: built within the tolerance, built with a
  warning within a limit, refused past it** (kernel decision 3206; the default limit and the volume's bound are for the
  owner's ruling). The check added with `modeling.taper-inexact` compared each lofted wire's volume with its taper's. It
  refused tapers that were right (Liberation Sans's O, o and 0 at 1° over 1; a smooth closed spline at 5° and ±10° over
  4), and a volume can't see a loft whose errors either side of the taper cancel (Liberation Sans's c strays 1e-4 with
  its volume right). Each loft's sides are now measured against the taper's:
  - within Kerf.Modeling's tolerance (10⁻⁶ mm), it is built;
  - past it, within the new `ExtrudeOptions.TaperDeviationLimit` (`DefaultTaperDeviationLimit`, 0.05 mm), it is built
    with the warning `modeling.taper-approximate`, whose values `largest`, `mean`, `tolerance`, `limit`, `volume-error`
    and `wire` say how far it strays, and in which loft (the O 2.2e-5 mm, the D 2.1e-3, a Bézier arch at 20° over 4
    0.02);
  - past the limit, with its volume more than 0.1% off, or where it can't be measured, it fails with
    `modeling.taper-inexact`, now carrying `largest` and `mean` too (Liberation Sans's t, f and P, about 0.5 mm off; the
    half disc of radius 10 widening 60° over 5.5, 0.43 mm off and 1% short).

  The words give the distance in millimetres and against the tolerance, the volume's error, and why the profile was
  lofted, with advice that holds for the case. `Solid.ExtrudeTaper` takes the limit as `deviationLimit`.
  **Breaking: what a caller does:**
  - Tapers it saw refused as inexact (the D, the arch, the stretched spline) are now built with the warning: read
    `Result.Diagnostics` for `modeling.taper-approximate`, and set `TaperDeviationLimit` to the most it accepts.
  - `Operations.Extrude` now carries the warnings of the steps it took on its result, where they went to the open
    `Warnings.Capture` scopes.
  - `Solid.ExtrudeTaper` has a new optional parameter, so a caller compiled against it is rebuilt.
- **A tapered profile with holes that fails as `modeling.taper-inexact` carries the whole solid tried, not a hole's loft**
  (kernel decision 3207). The failure's shape and invalid value (`TryGetInvalid`) is the outer outline's loft cut by its
  holes'. Its message gives the profile's volumes where they are the whole solid's, then names the loft refused with that
  loft's own figures. Where they aren't (a hole reaching through the wall), or the whole can't be made (then that loft is
  carried alone), the figures are the loft's, and the error's value `wire` says which. The error carries its figures as
  `volume` and `expected`. Why the whole couldn't be made follows as its own diagnostics, with their codes.
  **What a caller does:** read the carried solid as the profile's, and the figures as the loft's where `wire` is present.
