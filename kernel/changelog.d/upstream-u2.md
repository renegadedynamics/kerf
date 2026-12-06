- **A STEP B-spline whose data can't be a spline's is refused and named, not read as another shape** (decisions 5701 and
  5702; upstream `573b4be651`, extended to surfaces). Knots that go down, which OCCT merged into the knot before (a part
  read as a valid solid of 120.21 mm³ for 124.79, a loft as 333.26 for 344.19, without a word), knots past the
  multiplicities and weights past the poles (ignored), an infinite or huge knot, pole or weight (a free curve of length
  NaN), a multiplicity of 0 or less, multiplicities that overflow or don't fit the poles, and a degree out of range: each
  curve (3D or 2D, Bezier, uniform, quasi-uniform, rational or not), surface (in either direction) and polyline is
  refused, and `Step.Read` names it in `exchange.entity-skipped` with why ("The first says: The knots of a B-spline
  curve go down (9.472135955 then 5)."). A curve, point or surface of a geometric set that makes nothing, which went
  missing without a word, is named the same way, and a free point that isn't finite is no longer a vertex at infinity.
  OCCT's STEP files read as before. **Breaking (loud):** a part with such a curve or surface, which was read as a solid,
  is read as the faces that could be made, with the warning.
- **An external reference given as STEP AP242 is read, and one passed over for its format is said** (decision 5703;
  upstream `8f95c78c7c`). With `ExternalReferences`, a file that gave "STEP AP242" in a `SHAPE_REPRESENTATION` read as
  an assembly of empty parts, without a word; it now reads its parts. A reference whose format is none of STEP AP203,
  AP214 and AP242 is passed over with the warning `exchange.external-references`, naming the file and the format.
  **Breaking (loud):** such a reference given in a plain `REPRESENTATION`, which was read, is passed over with the
  warning (the format is now looked for in any representation, as upstream does).
- **A real in BREP text is read whole, however long** (decision 5704; upstream `d9518ceb77`): a number of more than 30
  characters (another writer's, with more digits than a double holds) was read as two, and the read failed with
  `exchange.malformed`; it now reads. A word that isn't wholly a number ("1.5abc", "one"), which was read as its
  numeric prefix or 0, is refused with `exchange.malformed`. OCCT's BREP files read as before.
