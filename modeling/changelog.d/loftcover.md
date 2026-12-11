- **Breaking: `ControlledLoft` takes faces with holes** (decisions 88001 and 88002; the guide's `ControlledLoft`). A face
  with holes was an `ArgumentException`; each hole is now carried through every section as a hole through the solid,
  lofted by the outer's rule, spacing and end conditions, and each cap is a face with the holes; a ring's holes run
  right round it. Holes are matched section to section by their centres carried along the outer wires' own pairing, so
  they follow an outer that moves, turns, grows or leans. Where the sections' hole counts differ the loft fails with
  `construction.loft-sections-differ` (its value `holes` saying so); where a hole can't be told from another, with the
  new `modeling.loft-holes-ambiguous`, and a connector between the two holes says which is which. A hole that runs into
  the outer between sections is refused as the loft running into itself (or not shown not to). `LoftReport.Holes` gives
  each hole's chain: its inner wire in each face, its seams, connectors and face count. Lofts without holes build as
  before, to the bit.
