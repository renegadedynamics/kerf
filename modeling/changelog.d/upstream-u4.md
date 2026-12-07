- **Breaking (loud): `Fillet` past a convex arc in a face beside its edges fails, and `MaxFillet` no longer overstates**
  (kernel decision 5804). Where an edge's loop runs round a convex arc in a flat face (a slab with rounded lobes, a box
  whose upright edges are rounded), a radius past the arc's own came back valid and wrong: upstream's trefoil slab,
  lobes of radius 10, filleted 10 to 17.75 round its top, was 68 to 1,363 mm³ low, and `MaxFillet` gave 17.75. It now
  fails with `modeling.fillet-failed` and the kernel's `fillet.too-large`, saying the most that fits, and `MaxFillet`
  gives 9.999999645, which builds right. Each run of edges is judged by its own radius, so a second radius elsewhere in
  the same call no longer hides it.
- **`Fillet` and `Chamfer` round a corner shallower than 0.1 radians** (kernel decision 5803): asked with other edges,
  such an edge was left sharp without a word; asked alone, it failed with "there are no suitable edges". A corner so
  shallow that its fillet would differ from it by under 1e-7 is still left as it is.
- **Breaking (loud): an edge `Fillet` or `Chamfer` would leave as it is fails it** (kernel decision 5802), its message
  naming it, with the kernel's `fillet.not-rounded`: an edge bounding one face only. A smooth edge (a
  rounded edge, a seam) among those asked is still left out without a word.
