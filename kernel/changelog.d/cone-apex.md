- **Fixed: a pointed cone's side thickened outwards with mitred joins was a success reaching the whole space** (decision
  6801; Swarf's request 68). `Thicken` of a whole turn of a cone's side that comes to a point, outwards, with
  `JoinKind.Intersection` (as Kerf.Modeling thickens), gave a solid every check called valid whose outer cone ran on
  past its own tip: a box of ±1e100 and a volume of 3.7e102, with nothing said. It now gives the right solid, the outer
  cone carried on to its own tip (1671.27663 for `Cone(10, 0, 20)` thickened by 2): where the offset can't close the
  whole turn, the cone is split in two along its axis, the halves thickened together, and their history carried back to
  the face. A thickening's result is now checked for size, against a reach worked out from its geometry (the thickness
  with round joins; with mitred joins the sharpest of a cone's tip, the mitre between two faces and a corner of three,
  or a thousand times the thickness where four faces or more meet), which a face or shell, having no volume, didn't
  get; one past it fails with `result.invalid`, or across a cone's apex, where the halves fail too, with the new
  `offset.cone-apex` (`OffsetOperations.ConeApex`), naming the conical face and where its apex is, and carrying what was
  made. **What a caller does:** nothing.
