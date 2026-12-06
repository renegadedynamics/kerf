- **`CheckedBounds()`: a shape's box as far as it is known** (the kernel's decision 5051). On every shape and object, the
  `Bounds()` twin, tight by default: a `ShapeBox` whose `Kind` is `Known`, `Enclosure` (a finite box that holds the shape
  but may be larger) or `Unknown` (no finite box is known to hold it: a damaged face, a spline continued through a zero
  of its weight, a face on a whole plane), with the reason. Its `Box` throws `measurement.box-unknown` where it isn't
  known: an unknown box is never a figure. It is worked out once for the shape's geometry at its placement and kept, and
  raises nothing into `Warnings`, so a cached box's warning can't land on whichever reader asked first; the reason is in
  the value. `Bounds()` gives the same figures as before and raises the kernel's `measurement.box-fallback` each time it
  is asked, now from the box kept, so asking it again costs nothing.
- **`MeshTolerances.For` and `Triangulate()` with no tolerances cope with a box that isn't known** (the kernel's decision
  5052; Swarf's request 66). Where the box is known the tolerance is today's to the bit. Where it is only an enclosure it
  is 0.1% of that, and where no finite box is known 0.1% of the extent of the shape's edges, each raising the kernel's
  `meshing.deflection-estimated` saying the figure and why; where neither has a size `MeshTolerances.For` throws
  `meshing.deflection-unknown`: give tolerances. They took 0.1% of the whole space before (3.46e97 for Swarf's damaged
  bowl, six triangles), without a word. **Meshes that move:** only those of a shape whose box isn't known.
- **3MF and glTF exports write a part whose box isn't known when its mesh fits** (the kernel's decision 5054); they
  refused it as reaching infinity.
