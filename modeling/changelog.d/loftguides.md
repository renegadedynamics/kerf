- **`ControlledLoft` takes tag sets** (decision 89501; the guide's "Tags and rails on a loft").
  - `ModelLoftOptions.Tags` names tags whose one point on each section (a vertex, or a point at a fraction along an
    edge) the loft joins section to section, as a connector would. A point at a fraction splits the loft's faces, not
    the section's curves.
  - Give the tagged objects as the sections: a section given as an object holding one face or one wire (a `Sketch` of
    one region, a `Curve`) is now taken as that face or wire, where it was an `ArgumentException`.
  - A tag missing from a section fails with `modeling.tag-not-found`; tags out of order with
    `modeling.loft-connectors-cross`; a tag on a hole of one section and the outer wire of the next with the new
    `modeling.loft-tag-loops-differ`. Each names the tag and its section (value `section`).
  - `LoftReport.Connector` gains `Tag` and `Rail`, saying what made each line.
- **Breaking: two points of one section joined to one point of the next close the faces between them to it**
  (decision 89507). Two tags on one vertex, or two connectors from one vertex, make the face between them close to that
  vertex, proved as a tip is: a triangular face at the first or last section; at a middle section, a face either side
  of it, each closing to the point.
  - Connectors meeting at one vertex were refused with `modeling.loft-connectors-cross`; they now build.
  - Where the face leaves a middle point flat (to first order along one line or in one plane, as Smooth through
    sections mirrored about it, or NoOvershoot where the point lies beyond both neighbours), the fold proof can't show
    it free of a pinch, and it is refused (`modeling.loft-not-proved` or `construction.loft-folds`); Straight builds it.
  - Under Smooth and NoOvershoot, most middle points are refused as crossing: the face's two edges pass the point with
    different slopes and swap over beside it. Straight builds them. Where the proof finds a pinch at the point itself
    (NoOvershoot, which flattens the face there), it says `modeling.loft-not-proved`, not that the loft folds.
  - A rail through such a point is refused, naming the rail.
  - A connector from one section's seam to a point away from the other's is still refused as crossing the seams.
- **`ControlledLoft` follows rails** (decisions 89502 to 89504 and 89508; the guide's "Tags and rails on a loft").
  - `ModelLoftOptions.Rails` takes `LoftRail(curve)` (with an optional `Tag`). Each rail must cross every section once,
    within 5e-8 mm of its curve, and is trimmed where it runs past the end sections.
  - Between rails the sections are turned and scaled about their centres so that they run through every rail, exactly:
    four rails alike round a circle give circles all the way. The loft keeps its own poles across and the rails' own
    poles along; faces beside a rail that differs from its neighbour are three degrees higher across.
  - `LoftReport.Rails` gives each rail's crossings, measured `Deviation`, `Strain`, `ParameterSpread` and
    `CurvatureJump`, and whether it was `Fitted`.
  - New refusals: `modeling.loft-rail-off-section`, `-crosses-twice`, `-off-tag`, `-not-smooth`, `-unsettled`,
    `-against-end` and `-at-center`, and `modeling.loft-rails-cross`.
  - New warnings: `modeling.loft-rail-strained` (strain past 5), `-parameters-differ` (once for the loft, with its poles
    and about how many rails on one parameter would give), `-curvature-break` (a Smooth
    loft only slope-continuous across a middle section beside a rail whose crossings aren't spaced as the sections) and
    `-fitted`.
  - `ModelLoftOptions.RailsByHeight` fits the rails so their heights follow the loft's, at a cost in poles (about four
    times the rails' own along the loft, in a case measured). The fit keeps each rail's crossings at the sections and
    its tangents at the ends.
  - Rails on a ring, and rails on sections that aren't planar, are refused in this release.
- **`LoftReport.PoleCount` and `LargestDegree`**: the lateral faces' poles summed, and their largest degrees.
- **Breaking: automatic corner matching** (decision 89505). Where two neighbouring sections have different numbers of
  corners and nothing is given to join them, the corners of the one with fewer are each joined to a distinct corner of
  the other, by dynamic programming over their places round the loft and their turns, the same wherever each section's seam is and however the whole loft is turned. Before, none were joined, and
  every corner of one landed at an arbitrary point within an edge of the other.
  - Lofts that change: those with a pair of neighbouring sections whose corner counts differ, both with corners, and no
    seams, connectors, tags or rails given for the pair. For example a triangle to a square, or a square to a pentagon.
  - Every other loft builds the poles it built before.
