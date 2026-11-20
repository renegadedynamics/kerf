- **A diagnostic carries the numbers a program needs by name** (Swarf's request 14; decision 31401). New public API:
  `Diagnostic.Values` (an `ImmutableArray<DiagnosticValue>`), `Diagnostic.TryGetValue(name, out double)`,
  `Diagnostic.WithValue(name, value)`, and the `DiagnosticValue` record struct (`Name`, `Value`, and the shared names
  `DiagnosticValue.Limit`, `DiagnosticValue.Bound` and `DiagnosticValue.Step`). Each code's entry in diagnostics.md
  says which values it carries, and a shared name makes one promise for every code: `limit`, a size a thousandth under
  it builds and none beyond it can; `bound`, none beyond it can, but less may still fail; `step`, a whole index from 0.
  Two diagnostics are equal only if their values are too, in order. **A behaviour change:** their shapes now compare one
  by one by `IsSame`, where the array was compared by reference, so two diagnostics naming the same edge, made apart,
  are equal; diagnostics with neither values nor shapes compare as before.
- **`fillet.too-large` carries the most that fits as its `limit` value** (decision 31402), where it was only in the
  message's words: `box.Fillet([edge], 11).Error!.TryGetValue(DiagnosticValue.Limit, out double most)` gives 10 for a
  10 mm cube. Fillets and chamfers against a face's width or inset, chamfers at a convex arc, and a chamfer of two
  lengths against the face it's measured on. `offset.too-large` on a face thickened carries it too, where the face's
  own geometry gives it (a cylinder's, cone's, sphere's or torus's radius), and carries `bound` where only a freeform
  face's samples do; on an offset or wall that kept a face past its centre it carries no size, as such a face can
  rightly go.
- **An offset, thick solid or hollow solid moved inwards whose faces meet, or come within a hundredth of it, fails
  with the new `offset.faces-meet` (`OffsetOperations.FacesMeet`), naming the two faces** (decision 31405). **A
  behaviour change:** a box 40 × 30 × 20 given `ThickSolid` or `Hollow` by −16 with its top open failed with
  `result.invalid` ("its volume is 24000 from 24000"); it now fails first with "The thick solid can't be made: moved
  inwards by 16, two faces facing each other 30 apart meet at 15, so no more than that can fit, and less may not
  either.", carrying 15 as its `bound`, the `result.invalid` error after it; from 14.99, which the check of a wall
  can't tell from full, it says they "come within 0.02 of each other". An `Offset` inwards that made nothing
  (`offset.failed`, "it made no shape") or wasn't valid fails first with it too where two planar faces meet; after any
  other status the kernel gave, which stays first. Where they meet is carried as `limit` for a solid offset (not a
  wall) of a convex solid of flat faces that holds a ball of that radius between them (`Offset` by −11 of that box:
  10), as `bound` where the whole solid lies between them otherwise, and not at all where the solid goes on past them.
  Only planar faces facing each other across the solid, or a face and an opening facing it, are looked for, and only
  once the result is known to be wrong or not made; the search obeys cancellation.
- **`fillet.too-large` at its limit names only the edges at it** (decision 31404). **A behaviour change:** where the
  size is the limit and the case can't be built yet, it named every edge given; it now names those whose size is at
  their limit (a box 40 × 30 × 20 filleted all round at 10: the eight horizontal edges, not the four upright ones).
  A diagnostic's `Shapes` holds only what Kerf named; empty means not known which (diagnostics.md).
- **`Sweeps.LoftSectionsDiffer`**, a new property for the existing code `construction.loft-sections-differ`, which
  Kerf.Modeling's `Loft` now also gives for sections with different numbers of holes (decision 31407).
