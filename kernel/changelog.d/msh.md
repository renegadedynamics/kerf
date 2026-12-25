### Fixed: meshes that strayed from their part or were left open, some without a word (lane MSH)

- **Fixed: a face with loose edges is meshed coarsely at any deflection, and nothing said so** (issue 149; decision
  84401). The mesher raises a face's deflection to twice its edges' largest tolerance, and the check on the finished mesh
  used the raised figure too. The inner wall of a loft through circles of radius 30, 33 and 20, hollowed by 2 and open
  at the bottom, came out 0.11 off at a deflection of 0.05, 0.01 and 0.002 alike, in silence. Every face is now
  measured against the deflection asked, and `mesh.deflection-exceeded` names such a face, with its true distance and the
  deflection its edges raise it to, and says so if the edges don't account for all of it. Its mesh is made no finer than before.
- **Where the edges themselves are off the surface by more than the deflection, the warning says so too:** "Its edges are
  up to X from its surface, and the mesh follows them", with X as a new value, `edges`. No mesh that meets the face beside
  can be nearer than that.
- **Fixed: a turned spline side strayed up to 22 times its deflection** (issue 178; decision 84402): 0.42 at 0.1, and
  0.22 at 0.01 for an S-shaped one, with a warning. Triangles that still stray after the mesher's passes are now split
  until they don't. The same mends most faces that warned before, on fillets, lofts and imported parts. No split turns a
  triangle over against the surface or leaves one of no width; where that leaves no way, the mesh stays as it was, with its warning.
- **Fixed: a false warning on a plain turned cylinder** (issue 178; decision 84403). A straight spline revolved was
  said to be up to 0.034 off at 0.01 where it is 0.005 off.
- **Fixed: edges drawn inside a sphere's or a torus's face lost up to all of the mesh's volume** (decision 84405). Three
  edges from one place left a third to a half of a sphere out, and a sphere with an arc fused to its pole had a mesh of
  no volume. Some tori with such edges were also left open beside them. Of 2,800 random faces with one to five such edges,
  on seven kinds of solid, 2,790 are closed, unfolded and of the right volume (2,254 in 0.13.0, 2,278 with 0.13.1's mend of
  issue 150 alone), and each of the others gives a warning (152 gave none in 0.13.0).
- **Fixed: a solid's mesh was open along a narrow step, and nothing said so** (issue 225; decision 84406). A post with a cap
  0.0081 narrower on top had 43 to 107 open sides in its STL at five of six deflections. The chords of the step's two
  circles crossed, and the mesher filled only a part between them. The chords that cross are now divided, only where the
  face would come out open. At some deflections a step of 0.003 or less can still be left open or unmeshed, and says so.
- **A closed solid whose mesh is open all the same now says so:** `mesh.open`, a warning of `Mesher.Mesh` and of the writers that
  mesh, with the number of open sides (`count`). The code was an error of `TriangleMesh` only; its new use is provisional.
- **Fixed: a face with internal edges meshed at a second try** (0.13.1, decision 3734) **was measured against the deflection its
  edges raise**, so one 0.055 off at 0.05 said nothing. It is measured against the deflection asked, like any other.
- **Fixed: a part cone had triangles of no width at its tip** (issue 131; decision 84404), eight on each tried.
- **Results change:** parts with loose edges give a warning where they gave none. Meshes change only on faces that strayed
  from the deflection asked, at cone tips, on faces with internal edges, on faces whose outline runs along itself both ways (such as a sphere's face in OCCT's
  `bug32332_2.brep`), and on faces that came out open and those beside. A face that strayed has more
  triangles, at most four times as many and 1,000. Against 0.13.1, over 39 made parts, data/occ's 37 and half of OCCT's
  smaller test files at four settings each, 4,498,902 faces are the same to the bit and 173 differ. None of those is left with a hole or
  a fold it didn't have. Seven of those 3,169 meshes, of three files, now give `mesh.open`, and each is open; one file's meshes that were open are closed.
- **Cost:** 1.0 to 1.7 times as long on hollowed lofts with loose edges, up to 1.8 on most parts with a face that is split (2.3 on
  one turned part), and about the same elsewhere. A cone cut across near its tip takes 1.2 to 2.1 times (10 ms against 5). A part whose narrow
  step came out open takes 1.2 to 1.8 times, with up to 1.4 times the triangles, and 2.3 times (96 ms against 41) with a step of 0.001 at a deflection of 0.02. A finished mesh is made no finer where the edges are loose.
