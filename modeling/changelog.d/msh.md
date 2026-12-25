### Fixed: meshes that strayed from their part, some without a word (lane MSH)

- **Fixed: hollowed lofts meshed coarsely inside at any deflection, without a warning** (issue 149; kernel decision
  84401). The inner wall of a hollowed three-circle loft was 0.11 off at 0.05 and at 0.002 alike. `Triangulate`,
  `Tessellate` and the exporters now keep it to the deflection asked. Where a part's own edges are off its surface by
  more than that, the warning `mesh.deflection-exceeded` says how far.
- **Fixed: turned splines strayed up to 22 times their deflection, and a plain turned cylinder was warned of falsely**
  (issue 178; kernel decisions 84402 and 84403).
- **Fixed: spheres and tori with edges drawn inside their face lost a third or more of their volume when meshed**
  (kernel decision 84405).
- **Fixed: a part cone had triangles of no width at its tip** (issue 131; kernel decision 84404).
- **Results change:** faces that strayed have more triangles, at most about four times as many, and most parts that gave
  `mesh.deflection-exceeded` no longer do. Every face that kept to its deflection has the same mesh as before.
