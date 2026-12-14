- **A loft along a long, high-degree B-spline centerline no longer hangs** (decisions 90240 to 90242). Inverting the
  centerline's arc length could step off the start of the curve (a clamped spline of degree 9 to 25 and hundreds of
  poles), and the loft then never returned or was refused "straying" millions of mm. The inversion now stays on the
  curve, the centerline's arc length is tabulated to rounding (so lofts there that were refused near 1e-7 mm now build,
  and those still refused say an honest bound), and a parameter off a curve fails as `modeling.loft-failed` instead of
  being evaluated on the curve extrapolated.
- **A loft along a long centerline builds in seconds, not minutes** (decision 90244). A loft whose centerline has many
  knots (a degree-3 spline of 1,000 poles cuts its side into about 2,000 faces) spent nearly all its time choosing
  each face's side edges, a cost that grew with the cube of the knots: 98 s or more at 1,000 poles, now about 8 s. The
  shape built is the same, bit for bit.
- **A loft along a centerline whose knots crowd together finds its way along it** (decision 90245). Where a B-spline's
  knots were very close (a spline whose first spans are 1e-16 wide), the loft lost its place along the curve near
  them and was refused with a made-up figure ("strays 0.368 mm"). It now builds, or, if it truly can't find its place,
  fails as `modeling.loft-failed` saying by how much it missed. Lofts through sections and along rails are unchanged by
  this, and so are lofts along centerlines other than where the knots crowd (decision 90246).
  Where the curve's own parameter can't tell points that close apart (knots a few units in the last place apart, or
  far from zero), the loft now fails loudly wherever it misses, not only where it happened to look; and a loft along
  a straight-segment centerline of more than 4096 segments is refused, as before, without telling you to report a
  bug (decision 90247).
