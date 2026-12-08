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
  the result (with the warning `feature.history-incomplete`, as its history lacks the profile's generated faces), or the
  prism is run a little further past the shape. Cuts through the hollow sphere and a halved torus at some places took
  nothing, valid (most so with OCCT's height too): of the twelve known, nine are now right and three fail. A result
  made right so costs far more than one the engine gets right (0.3 to 2.7 s where about 30 ms is usual), and one that
  fails after every try about 1.9 s.
- **A taper within 0.06 degrees of a right angle is refused** (`ArgumentOutOfRangeException`, decision 43001): it fell
  back to the shape's height and an unchecked short cut.
- **Known issue** (decision 43002): a tapered boss fused with a halved torus at some places comes back as the torus and
  the whole prism, as if apart, valid and unrefused (Kerf's Booleans with the evolved prism there; a Booleans
  follow-up).
