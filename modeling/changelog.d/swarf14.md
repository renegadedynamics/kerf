- **`WarningScope.Diagnostics`: the warnings a `Warnings.Capture()` scope collects, as diagnostics with their codes and
  shapes** (Swarf's request 14; decision 31403). New public API, beside `Messages`, which keeps the words. Every
  warning now has a code: the new `modeling.not-cleaned` (`ModelingDiagnostics.NotCleaned`) for a result kept
  uncleaned, which had none, and the kernel's `construction.non-manifold-wire` for a wire that branches. Which
  warnings an operation's result carries is unchanged, but **a behaviour change:** those it carries now keep their
  shapes, which they lost. Such a warning reaches the scopes open round the operation too, so a caller reading both
  sees it twice: read the result's for the operation's own, the scope's for those no result carries.
- **Failures say their numbers and shapes, not only in words** (decisions 31402 and 31404). The kernel's
  `fillet.too-large` after `modeling.fillet-failed` carries the most that fits as its `limit` value
  (`DiagnosticValue.Limit`): `Fillet(box, box.Edges(), 20)` on a box 40 × 30 × 20 gives 10. **A behaviour change:**
  `modeling.fillet-failed` itself now names the edges at fault in its `Shapes` (the faulty contours' edges the kernel
  names), where it named none. Where the kernel names none, `Shapes` stays empty, which means not known which, not
  "none at fault": `Shapes` holds only what Kerf named, never every edge given in its place.
- **A shell too thick for the solid fails with the kernel's new `offset.faces-meet`** (decision 31405). **A behaviour
  change:** `Offset` by −16 of a box 20 tall with its top open failed with `result.invalid`, "its volume is 24000 from
  24000. The offset failed; another kind of join may work."; it now fails with `offset.faces-meet`, naming the two
  sides 30 apart and carrying 15 as its `bound` (no more can fit; less may still fail, as 14.99 does). Closed, it
  failed with `modeling.offset-failed` ("it made no shape"), and now fails with `offset.faces-meet` too, the top and
  bottom meeting at 10, carried as its `limit` (9.999 builds). `Hollow` throws it as a
  `ModelingException`, where it threw one with `result.invalid` (openings) or a plain `InvalidOperationException`
  (none).
- **Throws that are now failed results** (decisions 31406 and 31407). **Behaviour changes:** `Draft` of a face that
  isn't a plane, cylinder or cone threw `ArgumentException` "Draft not supported on face(s) with geometry: SPHERE"; it
  now fails with `modeling.draft-failed`, "The face to draft is a Sphere: a draft takes planes, cylinders and cones
  only.", naming the faces. `Loft` through sections with different numbers of holes threw `ArgumentException` "All
  sections must have the same number of inner wires"; it now fails with `construction.loft-sections-differ`
  (`Kerf.Construction.Sweeps.LoftSectionsDiffer`), saying how many holes each section has and carrying their faces.
- **A `Selector` step that doesn't suit its shapes throws `ModelingException` with the new
  `modeling.selector-not-applicable` (`ModelingDiagnostics.SelectorNotApplicable`)** (decision 31408). **A behaviour
  change:** `Selector.Apply` with `GroupBy(ShapeKey.Radius)` over straight edges threw a plain
  `InvalidOperationException` "Shape could not be reduced to a circle"; it now throws `ModelingException` (still an
  `InvalidOperationException`) whose error names the step, in words and as its `step` value (`DiagnosticValue.Step`,
  a whole number from 0), and carries the shapes it couldn't measure each alone; where it fails only on them
  together, it says so and names none.
- **Vertices from another copy of a sketch or curve, and `Hollow`'s, `MaxFillet`'s and `MaxChamfer`'s selections from
  another copy, fail with `modeling.foreign-selection`** (decision 31409). **Behaviour changes:** a 2D fillet or
  chamfer of another copy's vertices was a success that left the corners unchanged without a word; it now fails. A 1D
  fillet found corners by position, so one of an equal copy's vertices worked and now fails; a moved copy's threw
  `ArgumentException`, and a 1D chamfer `InvalidOperationException` "Sequence contains no elements", and both now
  fail. A sheet's fillet or chamfer threw `ArgumentException`, and now fails. `Hollow`, `MaxFillet` and `MaxChamfer`
  threw the kernel's `ArgumentException`, and now throw `ModelingException`.
