### New: sewing

- **`Operations.Openings(surfaces, EncloseOptions?)`** (kernel decision 94503): the openings left where faces are sewn
  together, each an `Opening`: its free edges in order (the edges given, so a picked edge finds its opening with
  `Opening.Contains`), its `Loop` as one wire that `Patch` takes as it is, and its largest `Gap` to another opening's
  edges (for the only opening, to its own other edges) with the point (`GapAt`), measured on every knot span
  (decision 94507). A seam left open is two openings whose gap is its width, a slit one opening whose gap is its width; a
  missing face is an opening with a large gap.
- **`Operations.TangentChain(within, picked, tolerance = 0.5°)`** (decision 94505): the run of edges through a picked
  edge, each carrying on smoothly from the last, as a wire: a slot's rim from one of its edges. It stops where no edge
  carries on, or more than one does.
- **`EncloseOptions.Tolerance` and `SheetOptions.Tolerance`** (decisions 94501, 96003): the gap to sew within; null for
  the larger of 1e-6 mm and 1e-9 of the diagonal of the faces' box, so anything up to 1 m across sews as before.
- **`modeling.sew-tolerance-raised`** (decisions 94502, 94507, 96002, 97101): `Enclose`, `Sew`, `Openings` and the sheet
  operations warn, with the gap and where, when the sewing closed a gap past the edges' own tolerances, or left an edge
  further from its faces than the tolerance it had: that edge is raised to 1.1 times its measured deviation (values
  `raised`, `distance`, `raised-tolerance`, `along`, `past-asked`). A raised tolerance widens later Booleans' fuzz:
  features under about ten times it near the edge may be lost. Where 1.1 times the deviation is past the sewing tolerance,
  can't be measured in full, or the raised shape isn't valid, it is refused, `modeling.sew-inconsistent` (94509).
- **`modeling.enclose-open` gives each opening** (decision 94503): its message lists them, with each one's largest gap
  and the tolerance that would close the smallest (ten named, the rest counted); an info `modeling.enclose-opening`
  follows for each, carrying its loop, `edges`, `gap` and the point.

### Breaking changes: `Sew`

- **`Operations.Sew(faces, mergeCoplanar)` is `Sew(surfaces, SheetOptions?)`** (decision 94504): it takes any shapes
  holding faces, and faces of any surface (it took only planar and cylindrical faces). `Sew(faces, mergeCoplanar: true)`
  is `Sew([.. faces], new SheetOptions { MergeCoplanar = true })`: a list of faces is spread, as a list of `Face` isn't
  one of `IShape`. Planar and cylindrical faces sew as before.

### Results change: sewing

- **`Sew` given no faces fails `modeling.no-faces`** (decision 94504): it returned an empty sheet.
- **`Enclose` names a face given twice** (decision 94501), which was refused as "1 shell and 0 faces on their own".
- **`Enclose` takes faces that meet tangentially along an edge** (decision 94506): a fully filleted cube's own faces, and
  a corner patched tangent to its fillets, were refused.
