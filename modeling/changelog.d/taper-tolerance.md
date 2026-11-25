- **A tapered `Extrude` with lofted sides is judged by its sides, not its volume, and is built with a warning where they
  stray beyond the tolerance** (kernel decision 3206, for the owner to confirm). The check added with
  `modeling.taper-inexact` compared each lofted wire's volume with its taper's. It refused tapers that were right
  (Liberation Sans's O, o and 0 at 1° over 1; a smooth closed spline at 5° and ±10° over 4), and a volume can't see a
  loft whose errors either side of the taper cancel (Liberation Sans's c strays 1e-4 with its volume right). Each loft's
  sides are now measured against the taper's. Within Kerf.Modeling's tolerance (10⁻⁶) the taper is built. Beyond it, it is
  built with the warning `modeling.taper-approximate`, whose values `largest`, `mean`, `tolerance` and `wire` say how far
  its sides stray and in which loft (the O 2.2e-5, the loop at 10° 8.5e-6, the D 2.1e-3, the Bézier arch at 20° over 4
  0.02). A loft further from the taper than the taper moves its sides, or one that can't be measured, still fails with
  `modeling.taper-inexact` (Liberation Sans's t, f and P, whose lofts stray half a millimetre at any taper).
  **Breaking: what a caller does:** tapers it saw refused as inexact (the D, the arch, the stretched spline, the half
  disc over 5.5) are now built with the warning. Read `Result.Diagnostics` for `modeling.taper-approximate` and decide
  from `largest` whether the solid is near enough. `Operations.Extrude` now carries the warnings of the steps it took on
  its result, where they went to the open `Warnings.Capture` scopes.
- **A tapered profile with holes that fails as `modeling.taper-inexact` carries the whole solid tried, not a hole's loft**
  (kernel decision 3207). The failure's shape and invalid value (`TryGetInvalid`) is the outer outline's loft cut by its
  holes'. Its message gives the profile's volumes where they are the whole solid's, then names the loft refused with that
  loft's own figures. Where they aren't (a hole reaching through the wall), or the whole can't be made (then that loft is
  carried alone), the figures are the loft's, and the error's value `wire` says which. The error carries its figures as
  `volume` and `expected`. Why the whole couldn't be made follows as its own diagnostics, with their codes.
  **What a caller does:** read the carried solid as the profile's, and the figures as the loft's where `wire` is present.
