### Fixed (lane THK)

- **Fixed: a solid whose side is one closed B-spline face with a seam failed to shell, or shelled outwards into the wrong
  solid, where its surface doesn't read closed** (decision 95501). `MakeThickSolid` (and the thick solid, hollow and
  offset with openings built on it) refused it with "The thick solid isn't valid: Intersecting wires", where the same
  shape cut into two faces shelled. Such surfaces are rational B-splines whose end rows' poles meet but whose weights are
  in another ratio (a loft joined round its loop), or whose rows meet only to the edges' tolerance (as files bring). The
  offset carried the face on past its seam, round on itself, and its sections with its neighbours ran through the
  overlap. It is now carried on along its seam but not across it, as a surface that reads closed always was. Nothing
  else changes: faces without a seam, or on surfaces that read closed or periodic, are enlarged as before.
