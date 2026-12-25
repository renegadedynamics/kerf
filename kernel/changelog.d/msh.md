### Fixed: meshes that strayed from their part, some without a word (lane MSH)

- **Fixed: a face with loose edges was meshed coarsely at any deflection, and nothing said so** (issue 149; decision
  84401). The mesher raises a face's deflection to twice its edges' largest tolerance, and the check on the finished mesh
  used the raised figure too. The inner wall of a loft through circles of radius 30, 33 and 20, hollowed by 2 and open
  at the bottom, came out 0.11 off at a deflection of 0.05, 0.01 and 0.002 alike, in silence. Such a face is now meshed
  to the deflection asked and measured against it: that wall is within 0.05 at 0.05 and within 0.01 at 0.01.
- **Where the edges themselves are off the surface, the warning says so.** No mesh that meets the face beside can be
  nearer than its edges. `mesh.deflection-exceeded` then gives the true distance and "Its edges are up to X from its
  surface, and the mesh follows them", with X as a new value, `edges`.
- **Fixed: a turned spline side strayed up to 22 times its deflection** (issue 178; decision 84402): 0.42 at 0.1, and
  0.22 at 0.01 for an S-shaped one, with a warning. Triangles that still stray after the mesher's passes are now split
  until they don't. The same mends most faces that warned before, on fillets, lofts and imported parts.
- **Fixed: a false warning on a plain turned cylinder** (issue 178; decision 84403). A straight spline revolved was
  said to be up to 0.034 off at 0.01 where it is 0.005 off.
- **Fixed: edges drawn inside a sphere's or a torus's face lost up to all of the mesh's volume** (decision 84405). Three
  edges from one place left a third to a half of a sphere out, and a sphere with an arc fused to its pole had a mesh of
  no volume. Some tori with such edges were also left open beside them. Of 300 spheres and 300 tori with three random
  edges, all are now closed, within their deflection and hold their volume.
- **Fixed: a part cone had triangles of no width at its tip** (issue 131; decision 84404), eight on each tried.
- **Results change** only on faces that strayed from the deflection asked, cone tips, and faces with internal edges.
  Such a face has more triangles, at most about four times as many. Of 2,245,855 faces of 1,433 meshes of small test
  parts, all but 178 are the same to the bit; of data/occ's 7,755, all but 35.
