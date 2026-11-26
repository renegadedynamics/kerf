- **`Operations.ControlledLoft`: a loft whose sections' points are joined as asked and whose ends leave as asked**
  (kernel decisions 11201 to 11207), beside `Loft`, which stays the default. `LoftOptions` takes `Connectors`
  (`LoftConnector(section, from, to)`, each end a `SectionPoint.Vertex(i)` or `SectionPoint.Near(point)`), `Seams`,
  `Pairing` (`LoftPairing.ArcLength` or `Parameter`), `Closed`, and `Start` and `End` (`LoftEnd.Free`,
  `LoftEnd.Normal(weight)`, `LoftEnd.Tangent(faces, weight)`, G1). It returns `Result<LoftedPart>`: the part and a
  `LoftReport` of the seams and connectors joined (chosen or given), each pair's twist, how far the pairing strays from
  the rule within a face, and how each end was met.
  - The sections are kept exactly: lines, arcs of circles and ellipses and B-splines are each face's curves as they are,
    so the loft's end edges are the sections' (within 1e-11 mm on the cases tested), and the faces share their edges as
    built, with no sewing. Connectors land exactly; today's loft missed the same connectors by up to 20 mm.
  - Normal ends are exact (within 1e-14°); tangent ends follow their faces within 1e-7 rad (the handle on two cone bosses
    within 2.2e-13°, where `Loft` arrives 15° off), along the line both faces share at a section's corner.
  - It proves from its surfaces' poles that it doesn't fold, pinch or run into itself, and fails with
    `construction.loft-folds` where it does, or `modeling.loft-not-proved` where it can't tell (a twist within about a
    degree of half a turn); where end weights carry it too far, the values `largest-start-weight` and
    `largest-end-weight` give the largest that build, each end's with the other as asked.
  - Within a face the sections' exact curves are paired by their own parameters; where that strays more than a
    thousandth of the face from equal arc length (ellipses, B-splines) it warns with `modeling.loft-pairing-approximate`,
    and the report's `PairingDeparture` gives the figure (two 12 × 4 ellipses a quarter turn apart: 28.7%).
  - New codes: `modeling.loft-connectors-cross`, `loft-no-such-vertex`, `loft-no-such-section`, `loft-point-off-section`,
    `loft-ring-twisted`, `loft-section-side-on`, `loft-face-off-section`, `loft-face-in-section`, `loft-inexact`, `loft-not-proved` and the warning `loft-pairing-approximate`, each
    with values; and `modeling.not-planar`, `modeling.loop-not-closed` where they apply.
  - Its record says which section edges generated each face, which vertices each edge along the loft, and what the end
    sections became, so `Select.New` and "made by" answer for it.
  - It allocates between a third of and 1.5 times what `Loft` does on the same sections.
  - Not yet: conditions on middle sections, G2 ends, open sections, vertices as sections, faces with holes.
