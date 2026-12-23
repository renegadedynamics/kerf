### Fixed

- **A planar offset of a profile with curves is whole, whatever order its edges are given in** (decision 83306). Where a
  curve met a straight side, `Offset2D` (and `Operations.Offset` of a sketch) could leave a side out, or leave a gap as
  wide as the distance between two sides, and call it valid. **Such results change**: a curve's parallel and its
  neighbour's now meet at the corner; with `JoinKind.Intersection` a curve is carried on along its tangent to the mitre,
  by a straight edge. Offsets of a few hundredths, of text for one, no longer have gaps of up to 0.1 µm between a curve
  and its neighbour.
- **A planar offset with a gap or a side missing is refused, `offset.incomplete`**, with where (decision 83307).
  `IsValid` passed them, as the corner's tolerance had grown over the gap.
- **STL and 3MF exports warn of faces that enclose nothing, `exchange.surface-not-closed`** (decision 83305). The files
  are as before.
- **glTF exports draw open faces from both sides** (decision 83305): their material is `doubleSided`. Closed parts'
  files are byte for byte as before. Read back, a material that says `doubleSided` and nothing else is no color; it was
  read as white.
