### Fixed

- **`Distance` finds one shape inside a solid that the other holds** (issue 146, decision 82451). Against a compound, at any
  depth, a shape wholly inside one of its solids was given its distance to that solid's skin, `IsInside` false, and nothing said
  so; now it is 0 and inside, as against the solid itself. In a composite solid only some of the solids had an inside; now
  each has. **Such results change**, and so does the `Uncertainty` of a distance from a compound that holds a solid: at least 2e-7,
  as from a solid. A point the classifier can't decide in a solid held fails the distance or warns
  (`measurement.distance-unproven`), as with the solid itself.
