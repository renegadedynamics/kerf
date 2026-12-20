### Changed: a Curvature end's proof rounds its bounds upward (lane RND2)

- **A Curvature end's proof rounds its bounds upward** (decision 98203): γ_n, the Taylor models' remainders, their
  ranges' ends and the final bound's operations each err on the safe side by construction, not by a margin.
- **A Curvature end's proof against a sphere, cylinder, cone, torus or plane face** takes the face's radii, axis and
  half-angle as the exact values they stand for, with their rounding bounded (decision 98204), not as exact.
- **A loft's fold proof bounds its own rounding rigorously** (decision 98205) for its faces' normals, the joined proof
  and the crossing search: each patch's bound is carried through the knot insertions that made it. No loft that built
  before is refused; the tips' parting, caps and creases keep their reasoned allowances.
