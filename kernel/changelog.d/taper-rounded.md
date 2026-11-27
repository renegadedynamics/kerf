- **New: `Edge.Degenerate`, a degenerate edge: a point of space that is a line in a surface's parameters**, as a cone's
  apex or a sphere's pole is, starting and ending at one vertex and carrying only its curve on the surface (OCCT's
  `BRep_Builder::Degenerated`), so a face on such a surface whose boundary passes through the point can close its
  boundary in the surface's parameters (decision 3226: a tapered extrusion's rounded corners are cones from the profile's
  vertices). It fails with `construction.curves-apart` where its curve strays from its point past its tolerance.
