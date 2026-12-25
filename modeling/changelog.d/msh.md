### Fixed: meshes that strayed from their part or were left open, some without a word (lane MSH)

- **Fixed: hollowed lofts are meshed coarsely inside at any deflection, and nothing said so** (issue 149; kernel decision
  84401). The inner wall of a hollowed three-circle loft is 0.11 off at 0.05 and at 0.002 alike, as its edges are loose.
  `Triangulate`, `Tessellate` and the exporters now give `mesh.deflection-exceeded`, with the true distance and the cause.
- **Fixed: turned splines strayed up to 22 times their deflection, and a plain turned cylinder was warned of falsely**
  (issue 178; kernel decisions 84402 and 84403).
- **Fixed: spheres and tori with edges drawn inside their face lost a third or more of their volume when meshed**
  (kernel decision 84405).
- **Fixed: a part with a narrow step was exported open, and nothing said so** (issue 225; kernel decision 84406). A lofted post
  with a cap 0.0081 narrower on top had 43 to 107 open sides in its STL at most deflections. It is closed now. A closed solid
  whose mesh is open all the same gives a new warning, `mesh.open`, from `Triangulate`, `Tessellate` and the exporters.
- **Fixed: a part cone had triangles of no width at its tip** (issue 131; kernel decision 84404).
- **Results change:** faces that strayed have more triangles, at most four times as many and 1,000. Most parts that gave
  `mesh.deflection-exceeded` no longer do, while parts with loose edges now do. Every face that kept to its deflection has
  the same mesh as before, but for part cones' tips, faces with internal edges, and faces that came out open.
