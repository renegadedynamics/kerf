### Faster: small operations (lane PRF)

- **`FillOutline` is about twice as fast** (decision 92201): its check that no edge given was left out of the face no
  longer measures distances for an edge the face holds on the same curve (four lines: 1.15 ms, now 0.63 ms). The faces,
  edges and errors are the same.
- **Every operation's record of what it made reads its result's and inputs' sub-shapes with less work** (decision
  92202). The records, tags and `Select` answers are the same.

### Results change (lane PRF, round 2)

- **Fixed: `FillOutline` with a closed curve given twice made a disc of twice the area**, valid, with no diagnostic
  (decision 92204). The two circles were chained at their seams into one wire of two edges. The duplicate is now
  dropped, as a line given twice is, and the face is the disc. Also changed:
  - the very same closed edge given twice was refused with `modeling.loop-touches-itself`; it is now the disc;
  - two different closed curves meeting at their seams (a circle of radius 10 and one of radius 5 inside it, touching
    at the seam) made one face of the two discs' areas summed; now the second is left out
    (`modeling.curves-left-out`), as a concentric circle is;
  - any closed loop given with an extra edge between two of its points (an arc, its diameter and the circle's other
    half; a square and a diagonal; two triangles sharing an edge) said `modeling.loop-not-closed`; the loop is now
    found, and the extra edge is said to be left out (`modeling.curves-left-out`);
  - where the extra edges lie along that loop (an arc, its diameter, and the diameter again in two halves), they aren't
    left out, as edges along a loop never were, so what was refused is now the face (the half disc).
- **Fixed: `FillOutline` could drop a curve that only touches the loop at a few points, or a straight edge beside a
  near-copy of it** (decision 92206). A closed spline through eight points of a circle, with the circle, made the
  spline's disc and dropped the circle silently (it is 0.113 off the spline between them); a rectangle's top given as a
  line and again as a spline with a spike 0.1 wide dropped the line. Whether an edge lies on another is now decided
  exactly, not by sampling: the same line, the same circle or ellipse, or the same spline definition (poles, weights and
  knots, either way round), with its range covered. Both are now said to be left out (`modeling.curves-left-out`).
  - **Results change:** a duplicate that is the same curve but defined differently (a spline fitted again, a circle given
    as a spline, a line given as a spline of more than two poles) is no longer dropped: it is said to be left out, and the
    message says it runs between the same ends as the loop's edge but can't be shown to be the same curve, so give one of them. Duplicates made the same way
    (the same circle, arc, ellipse or spline twice, either way round, or turned about the circle's center) still make the
    face.
- **Changed: a symmetric extrude is now built as one prism**, owner-approved (decision 92205). This applies to one face
  extruded both ways by an amount, untapered, cleaned, and needing no clean: lines and circles square to the extrusion,
  no two edges in line. It used to be two prisms fused and cleaned.
  - About 12× faster: `Extrude(rectangle, 15, both ways)` 9.7 ms → 0.8 ms; SolidCraft's case 06 with its outline
    11 ms → 1.8 ms.
  - The same solid: volume, area, counts, validity and `Select.New`/`Select.Last` are unchanged.
  - **Results change: the order of its faces, edges and vertices (and some faces' orientation flags) changes.** Every
    geometric selector resolves to the same face or edge as before. A pick by number (Swarf's `.Numbered`) on a saved
    symmetric extrude may now name another face: regenerate kept files before 1.0, as with the loft face-count change.
  - Tapered, unclean, several-face and to-a-face extrusions, and profiles the clean would merge, are built as before.
