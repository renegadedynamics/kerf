- **`ExtrudeUntil` through all, to the end and up to a face goes through, from a profile anywhere and with a taper**
  (decision 43001): the prism ran the shape's largest box extent from the profile, along its tapered side. A profile
  off the shape's box (a null sketch face) cut short or nothing (from 14 above a box of 10, 6 deep; from 25 above,
  nothing; through the hollow sphere from above, one wall and most of the other), and a taper left a skin across the
  hole's bottom (0.038 thick through a box of 10 at 5 degrees); each result was valid. It now reaches past the shape and
  the profile each way, whichever way the profile's face is turned or mirrored. The engine's draft prism keeps OCCT's
  height for the DRAW commands.
- **A draft's, an extrusion's (`ExtrudeUntil`) or a face split's result that is wrong by volume fails
  `kerf.invalid-result`** (decision 43002), as a fillet's does (decision 50001): a draft changes the solid only between
  each drafted face's surface and its new one (the tangent faces it drafts with them counted), an extrusion only within
  its tool, and splitting faces not at all (nor, for faces alone, their area). The bounds are loose: they catch a result
  wrong by a large part of the body, not a small error. A result with no solid from a shape with one is checked as
  holding none, for fillets and chamfers too.
- **An `ExtrudeUntil` pocket whose cut took nothing away is made right, or fails `kerf.invalid-result`** (decision
  43002): where the result is a plain Boolean of the shape and its prism (through all, to the end, or a height with no
  face glued), it is checked as that Boolean's result is, and where it is wrong, Kerf's own Boolean of the same prism is
  the result, or the prism is run a little further past the shape. Cuts through the hollow sphere and a halved torus at
  some places took nothing, valid (most so with OCCT's height too); all but one are now right, and that one fails.
- **A face split's check measures only the faces that changed** (decision 43002): the same volume check, for less than
  the split itself costs.
