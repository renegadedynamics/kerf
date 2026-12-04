- **Fixed: a pointed cone's side thickened outwards with mitred joins was a success reaching the whole space** (decision
  6801; Swarf's request 68). `Thicken` of a whole turn of a cone's side that comes to a point, outwards, with
  `JoinKind.Intersection` (as Kerf.Modeling thickens), gave a solid every check called valid whose outer cone ran on
  past its own tip: a box of ±1e100 and a volume of 3.7e102, with nothing said. It now fails with the new
  `offset.cone-apex` (`OffsetOperations.ConeApex`), naming the conical face and where its apex is, and carrying what was
  made. A thickening's result is now checked for size as an offset's is, its box within the face's grown by the
  thickness's reach (three times it with round joins, a thousand times with mitred), which a face or shell, having no
  volume, didn't get; one found past it with no cone's apex fails with `result.invalid`. Round joins build the cone's
  side right (its tip a sphere of the thickness about the apex), and so does part of a turn with mitred joins (its tip
  sharp), as a tapered extrusion's rounded corner does: those pass. **What a caller does:** nothing, unless it relied on
  that result; a thick cone can be made with round joins, or as one cone less another.
