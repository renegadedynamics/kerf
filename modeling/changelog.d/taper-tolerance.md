- **A tapered `Extrude` whose loft is right to what the kernel can resolve is built again** (kernel decision 3206). The
  check added with `modeling.taper-inexact` allowed each lofted wire a tenth of the tolerance over its sides' area (plus
  a part in 10⁹ of the volume), below what the kernel's loft is built to (its sides within 10⁻⁶ of the taper's), and
  refused tapers that were right: Liberation Sans's O, o and 0 at 1° over 1 (the O holds 16.62929, as Steiner's formula
  gives), and a smooth closed spline at 5° and ±10° over 4. The allowance is now the length times the perimeter times the
  tolerance (10⁻⁶), so a loft whose sides lie on average within the tolerance is built; one further off still fails,
  as Liberation Sans's D, the Bézier arch, the stretched spline and the half disc over 5.5 do.
- **A tapered profile with holes that fails as `modeling.taper-inexact` carries the whole solid tried, not a hole's loft**
  (kernel decision 3207). The failure's shape and invalid value (`TryGetInvalid`) is the outer outline's loft cut by its
  holes', its message giving the profile's volumes, then naming the loft that was wrong with that loft's own. Where the whole
  can't be made, the wrong loft is carried alone, and the message says so. The error now carries its figures as the values
  `volume` (the carried solid's) and `expected` (its taper's). **What a caller does:** read the carried solid as the
  profile's; a caller that read the volume from the message can read `error.TryGetValue("volume", …)` instead.
