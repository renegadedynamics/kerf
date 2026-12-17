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
  - an arc, its diameter and a third edge between the same ends (the circle's other half, or the arc turned) said
    `modeling.loop-not-closed`; the loop of the arc and its diameter is now found, and the third edge is said to be
    left out (`modeling.curves-left-out`).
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
