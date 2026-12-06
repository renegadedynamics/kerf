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
- **A STEP face one of whose loops couldn't be made is left out and named** (decision 5706): OCCT made it of the loops
  left, a plane's face without its outer loop being the whole plane (an area of 4E+100). The warning names the loop and
  the face.
- **Every external STEP reference is read, whatever format it names, and what isn't read is said** (decisions 5703 and
  5705; upstream `8f95c78c7c`; the owner's ruling). With `ExternalReferences`, a file that gave "STEP AP242" (or
  another format) in a `SHAPE_REPRESENTATION` read as an assembly of empty parts, without a word; every reference is
  now read, and its file decides by its content. The format is now only the document's item named `data format` (OCCT
  took its first descriptive item, which real files make 'creating system' or the authoring system); one other than
  STEP AP203, AP214 or AP242 is said as information (`exchange.external-references`, a warning). A referenced file
  that isn't STEP data, or gives no shape, and a reference that names no file or no part, which left their parts empty
  without a word, are named with why (`exchange.external-references`, a warning).
- **A real in BREP text is read whole, up to 4,096 characters** (decision 5704; upstream `d9518ceb77`): a number of
  more than 30 characters (another writer's, with more digits than a double holds) was read as two, and the read failed
  with `exchange.malformed`; it now reads. A word longer than 4,096 characters, or one that isn't wholly a number
  ("1.5abc", "one"), which was read as its numeric prefix or 0, is refused with `exchange.malformed`. OCCT's BREP files
  read as before.
