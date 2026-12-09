- **A closed solid's mesh short of the solid by more than 5% of its volume warns, `mesh.volume-short`** (decisions
  54001, 54002): the deflection bounds a distance, not a volume, so a deflection coarse against a part's thin features
  kept every point within it and still lost volume in silence (a ruled loft of ellipses 5 × 0.5, meshed at 0.15, 7.86%
  short). `Mesher.Mesh`, `ToScene`, `Render` and the STL, glTF, 3MF and OBJ writers now compare each closed solid's mesh with its
  volume (the one kept for it, or measured coarsely, and finely and kept only where the coarse figure can't decide), and warn naming the solid (and the part), the shortfall, the
  deflection and a finer one to try; the value `bound` and the message say whether a mesh within its deflection could
  lose that much (the deflection is coarse) or not (the mesh is off its surface). Ordinary parts and the gallery's models
  lose at most 1.4% at every default and don't warn. Open shells, solids with a face not meshed and meshes larger than
  their solid aren't warned of (the owner's rulings: 5%, and shortfall only). The mesh is unchanged.
