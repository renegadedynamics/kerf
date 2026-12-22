- **Fixed: UnifySameDomain could glue spline edges into an edge whose curve on a face ran out of step with its curve in
  space, its tolerance raised up to 1,220 times to hide it** (decision 96701). OCCT's C1 glue rescales each piece's
  parameter by speed ratios, and where a piece isn't C1 in parameter (a reparametrised rational circle) the curves on
  the faces could no longer be made to follow it: a tube's cap came out at tolerance 0.0917 from 1e-7, and
  `bcut_complex/Q1`'s clean an edge at 0.22 from 1.8e-4. Such chains are now glued exactly (each piece's curves in
  space and on the faces shifted alike, joined C0), keeping their tolerances; chains OCCT's glue handles are unchanged.
  GeomConvert's concatenations of rational pieces were measured exact and are unchanged (decision 96702).
  The glued edge's end vertices keep their tolerances (decision 96705). A rescued edge now carries its pieces' own
  parametrisation, C0 at their joints, so an operation that needs it C1 refuses loudly where it used to work on the
  C1 curve: a chamfer of 1.5 on the tube's cap at c = 0.7 was valid on the base (459.7087) and now refuses with
  "Unorientable shape", as the input's own cap edge, never glued, refuses on the base.
