### Added: how sure a result is, on the result (lane ASR)

- **Every object carries its assurance** (`ModelShape.Assurance`, a `ShapeAssurance`, decisions 98601 to 98603): its
  class (`AssuranceClass` `Exact`, `Proved`, `Measured` or `Unverified`), the least sure of the step that made it and
  of the objects that step took in, with the figures, tolerances (`AppliedTolerance`) and checks (`AssuranceCheck`,
  `CheckBasis`) the step stated, and its inputs' assurances, carried as warnings are. It is what the operation already
  computed: reading it costs nothing. `Measured` is the largest a dense measure found, checked, never a guarantee.
  - Exact: the primitives of lines, planes, conics and quadrics (box, cylinder, sphere, the sketch primitives, lines
    and arcs, B-splines and Béziers of the poles given), an extrusion along a line, a revolution, rigid moves and a
    uniform scale of an exact object.
  - Measured: Booleans (their new edges' distances as the Boolean measured them), patches (the boundary's figure as a
    `FaceFigure`).
  - Unverified: a network surface fitted by Gordon (its figure is "at least"), most lofts (their reports' figures are
    "at least"), imported shapes, and every operation that states no figures yet (fillets, chamfers, offsets, sweeps,
    sewing): honest, not a guess. A kernel shape given where an object goes (a face selected from a part, an imported
    face) carries no class, so a result made from one reads `Unverified`: pass the object to carry its class.
- **`ModelShape.Verify()`**: the independent audit, run only when asked and cached on the object. Every edge's distance
  from its faces is proved (Taylor models, decision 98301) or measured densely, every face figure measured again by
  other code; a Boolean or an import whose edges are all proved reads `Proved`, a figure stated "at least" and measured
  densely reads `Measured`. A figure found understated, or an edge proved further from a face than its tolerance, is
  the warning `modeling.assurance-understated` and makes the class `Unverified`; an edge whose proof spent its budget
  is measured, and every edge left unproved (a near-tangent section, a surface the proof doesn't model, a spent
  budget) is said in the warning `modeling.assurance-downgraded`. Every edge end is checked against its vertex, and an
  invalid shape reads `Unverified` (`modeling.assurance-invalid`). A Boolean or import with edges Verify can't audit
  (wires, mesh faces) keeps its class as made. Cancellable.
- **`AssuranceOptions.Require`**: in a scope (`AssuranceOptions.Use`), a result weaker than required is refused with
  `modeling.assurance-below-required` (values `class`, `required`), judged on the outermost operation only; a bare constructor isn't judged, its `Make` form is.
