### Fixed: meshes that strayed from their part, some without a word (lane MSH)

- **Fixed: a face with loose edges is meshed coarsely at any deflection, and nothing said so** (issue 149; decision
  84401). The mesher raises a face's deflection to twice its edges' largest tolerance, and the check on the finished mesh
  used the raised figure too. The inner wall of a loft through circles of radius 30, 33 and 20, hollowed by 2 and open
  at the bottom, came out 0.11 off at a deflection of 0.05, 0.01 and 0.002 alike, in silence. Every face is now
  measured against the deflection asked, and `mesh.deflection-exceeded` names such a face, with its true distance and the
  deflection its edges raise it to. Its mesh is made no finer than before.
- **Where the edges themselves are off the surface by more than the deflection, the warning says so too:** "Its edges are
  up to X from its surface, and the mesh follows them", with X as a new value, `edges`. No mesh that meets the face beside
  can be nearer than that.
- **Fixed: a turned spline side strayed up to 22 times its deflection** (issue 178; decision 84402): 0.42 at 0.1, and
  0.22 at 0.01 for an S-shaped one, with a warning. Triangles that still stray after the mesher's passes are now split
  until they don't. The same mends most faces that warned before, on fillets, lofts and imported parts. A split that would
  turn a triangle over against the surface isn't made; where that leaves no way, the mesh stays as it was, with its warning.
- **Fixed: a false warning on a plain turned cylinder** (issue 178; decision 84403). A straight spline revolved was
  said to be up to 0.034 off at 0.01 where it is 0.005 off.
- **Fixed: edges drawn inside a sphere's or a torus's face lost up to all of the mesh's volume** (decision 84405). Three
  edges from one place left a third to a half of a sphere out, and a sphere with an arc fused to its pole had a mesh of
  no volume. Some tori with such edges were also left open beside them. Of 2,800 random faces with one to five such edges,
  on seven kinds of solid, 2,788 are closed, unfolded and of the right volume (2,254 before), and each of the others gives
  a warning or an error (152 gave none before).
- **Fixed: a part cone had triangles of no width at its tip** (issue 131; decision 84404), eight on each tried.
- **Results change:** parts with loose edges give a warning where they gave none. Meshes change only on faces that strayed
  from the deflection asked, at cone tips, and on faces with internal edges; a face that strayed has more triangles, at
  most four times as many and 1,000. Against the released code, over 39 made parts, data/occ's 37 and a quarter of
  OCCT's smaller test files at four settings each, 2,254,369 faces are the same to the bit and 186 differ.
- **Cost:** 1.2 to 1.8 times as long on hollowed lofts with loose edges, up to 1.9 on a part with a face that is split
  (data/occ's `MAT`), and about the same elsewhere.
