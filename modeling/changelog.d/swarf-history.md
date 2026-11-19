- **`Select.New` and `Select.Last` answer for extrusions, revolutions, a solid's offset, mirrors and the objects, and no
  longer throw** (Swarf's request for a "made by this operation" rule). `Extrude` (one way, both ways and up to a face),
  `Revolve`, `Offset` of a solid with no openings and `Mirror` now keep the kernel's record of what they did in
  `History`, as the Booleans, `Fillet`, `Chamfer`, `Draft` and `Loft` did: `Extrude(new Rectangle(10, 20), 5).Value
  .Faces(Select.New)` is the four sides and the top, not the profile; a revolution's start is a copy of its profile, so
  isn't new; a mirror makes nothing new, each face being one of its input's mirrored (`History.Modified`). The objects
  (`Box`, `Rectangle`, `Line` and the rest) record that everything in them is new.
- **Breaking: `Select.New` and `Select.Last` on an object with no record select nothing, with the new warning
  `modeling.no-history` (`ModelingDiagnostics.NoHistory`), where they threw `InvalidOperationException`.** The empty
  list then means "unknown", not "none": check `History`, which is null for those objects. A tapered `Extrude`,
  `Sweep`, `Thicken`, `Offset` with openings or of a sketch or curve, and a `Loft` with `clean: false` still record
  nothing, as their kernel algorithms keep parts of the input as copies they don't name, which would be called new.
