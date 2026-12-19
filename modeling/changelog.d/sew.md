### New

- **`Operations.Openings(surfaces, EncloseOptions?)`** (kernel decision 94503): the openings left where faces are sewn
  together, each an `Opening`: its free edges in order (the edges given, so a picked edge finds its opening with
  `Opening.Contains`), its `Loop` as one wire that `Patch` takes as it is, and its largest `Gap` to another opening's
  edges (for the only opening, to its own other edges) with the point (`GapAt`), measured at every knot and refined, never
  understated by sampling between them (decision 94507). A seam left open is two openings whose gap is its width, a slit
  one opening whose gap is its width; a missing face is an opening with a large gap.
- **`Operations.TangentChain(within, picked, tolerance = 0.5°)`** (decision 94505): the run of edges through a picked
  edge, each carrying on smoothly from the last, as a wire: a slot's rim from one of its edges. It stops where no edge
  carries on, or more than one does.
- **`EncloseOptions.Tolerance`** (decision 94501): `Enclose(surfaces, options)` sews within the gap you give (1e-6 mm
  by default, as before).
- **`modeling.sew-tolerance-raised`** (decisions 94502, 94507): `Enclose`, `Sew`, `Openings` and the sheet operations warn, with the gap and where,
  when the sewing closed a gap past the edges' own tolerances: how far the result departs from the faces given. OCCT's
  sewing grows tolerances without a word; Kerf now says so. A sewn edge left further from its own faces' surfaces than
  the tolerance it states is refused, `modeling.sew-inconsistent` (decision 94509). Edges of many spans are measured in
  every span, in well under a second for 800 spans (decision 94510).
- **`modeling.enclose-open` gives each opening** (decision 94503): its message lists them, with each one's largest gap
  and the tolerance that would close the smallest (ten named, the rest counted); an info `modeling.enclose-opening` follows
  for each, carrying its loop, `edges`, `gap` and the point.

### Breaking changes

- **`Operations.Sew(faces, mergeCoplanar)` is `Sew(surfaces, SheetOptions?)`** (decision 94504): it takes any shapes
  holding faces, and faces of any surface, an open quilt of patches, network surfaces and lofts' faces (it took only
  planar and cylindrical faces). `Sew(faces, mergeCoplanar: true)` is `Sew(faces, new SheetOptions { MergeCoplanar = true })`.
  Planar and cylindrical faces sew as before, with the same checks and figures.

### Results change

- **`Sew` given no faces fails `modeling.no-faces`** (decision 94504): it returned an empty sheet.

- **`Enclose` names a face given twice** (decision 94501): it was refused as "1 shell and 0 faces on their own",
  blaming a face closed on itself; it now says which face the sewing left out as a duplicate.
- **`Enclose` takes faces that meet tangentially along an edge** (decision 94506): a fully filleted cube's own faces, and
  a corner patched tangent to its fillets, were refused because the kernel's exact section of a fillet and its corner
  sphere failed the crossing check; such a pair is now checked with a fuzzy section of 1e-6.
