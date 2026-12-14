- **`Loft`: a Curvature end is proved, not only searched** (decisions 90201 to 90204; the guide's "A loft you
  control").
  - Once the search finds the end within 1e-6, every span of every column is bounded against its face over its whole
    length (Taylor models, roundings included), cut into pieces until each piece's bound is within the tolerance. The
    bound is of the same measure as `CurvatureFromRequested` and holds its true value at every point; a value measured
    in double arithmetic (`CurvatureFromRequested` included) may read above it only by that measure's own rounding.
  - `LoftReport.EndReport.Proved` (new) is true where every piece is proved, and `CurvatureFromRequestedBound` (new) is
    then the largest bound; both are null at ends without a Curvature condition.
  - Each piece is bounded against the face its run of the section carries on (`EndReport.Runs`), and within the hold
    distance of a joint against either run's face, so the proof is never made against a face the run didn't take
    (decision 90204).
  - Planes, spheres, cylinders, cones and tori are bounded in closed form; B-spline and Bézier faces (and trimmed faces
    over them) patch by patch, each piece cut where the section crosses one of the face's knot lines or its seam. A face
    whose surface isn't read (offset, swept or revolved surfaces) keeps the search, and its end reports `Proved` false.
  - Where the proof finds a point past 1e-6 the loft is refused with `modeling.loft-inexact`, as the search refuses it.
    Where a piece can't be bounded within the tolerance in 48 halvings, or the end takes more than 4,096 pieces (a
    provisional budget), a loft the search finds within 1e-6 is refused with `modeling.loft-not-proved`, naming the
    section, the place, the largest value read and the best bound.
  - The proof is held about the section's centre, its feet on a patch face sought there too, so lofts far from the
    origin are proved as near it (a loft 8e-3 across and 1e5 out within 4.4e-7; decision 90209).
  - A section lying a fraction of the hold off a B-spline or Bézier face (a cut or imported edge, a sketch snapped
    within tolerance) is proved: the face's foot is placed from how far the face's point is from being a foot, not from
    the section's distance to the face, which halving the pieces can't shrink (decision 90210). Before, a section 5e-7
    off a 10 mm face was refused `modeling.loft-not-proved` after up to 24 s.
  - Where the proof leaves pieces unresolved (or finds a point past 1e-6 the search missed), the loft is refined there and
    built again, at most three times, before it is refused (decision 90205).
  - `ModelLoftOptions.TimeLimit` (20 s by default, `Timeout.InfiniteTimeSpan` for none) limits the time a loft spends proving its
    Curvature ends; past it the loft is refused with `modeling.loft-not-proved`, the message naming the limit and how to
    raise it, so an end whose proof would run for minutes (bunched high-degree faces) never holds the caller longer
    (decision 90211).
  - Where every face of a Curvature end is one the proof reads, the search is spared its extra points, and the report's
    `CurvatureFromRequested` is the larger of what it read and the proved bound: an upper bound, never below the true
    difference (decision 90211).
  - A section a fraction of the hold off a face whose parameter runs very unevenly, far from the origin, is no longer
    refused `modeling.loft-face-off-section` from a foot that hadn't settled (decision 90211).
  - A Curvature end whose section lies 0.4 to 0.9 of the hold off a patch face bunched to a near stop (degree 9 at 1e-2 mm
    far from the origin, degree 25) is now proved, its foot placed by interval Newton, where it was refused
    `modeling.loft-not-proved` (decision 90212).
  - A Curvature end's section lying off a B-spline or Bézier face it carries on, within the hold distance but further than
    a ten-thousandth of it (a cut or imported edge, a sketch snapped within tolerance), is now brought onto the face before
    the loft is built: within its plane where it is planar (a solid's cap stays flat), else to its foot, at its own
    parameters, never further than the hold; the faces carried on are chosen first on the section as given. Not
    where the loft has rails (drawn through the section as given, they must meet it closer than any move): those lofts are
    built as before. `LoftReport.EndReport.SectionMoved` (new) is the largest move, `SectionMovedAt` (new) where (decision 90215). Lofts
    with their sections on their faces, and ends on planes, spheres, cylinders, cones and tori, are built exactly as
    before. This proves the class refused `modeling.loft-not-proved` though right (decision 90213: sections a hundredth to
    0.9 of the hold off faces bunched to a near stop, degree 9 to 25, 1e-2 mm and smaller, near and far from the origin),
    in about 1.5 s where the refusals took up to 13 s.
  - The proof's clearing of neighbor faces forms each patch cell's ranges once per face, not per piece; the outcomes are
    the same to the bit (a loft's square end on B-spline sides: 1.26 to 1.01 times integration's time; decision 90214).
