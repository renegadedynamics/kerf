### Fixed

- **`Distance` finds one shape inside a solid that the other holds** (issue 146, decision 82451). Against a compound, at any
  depth, a shape wholly inside one of its solids was given its distance to that solid's skin, `IsInside` false, and nothing said
  so; now it is 0 and inside, as against the solid itself. In a composite solid only some of the solids had an inside; now
  each has. **Such results change**, and so does the `Uncertainty` of a distance from a compound that holds a solid: at least 2e-7,
  as from a solid. A solid held that bounds no finite region (one turned inside out, one whose shell isn't closed, a
  half-space) has no inside, so against it the distance is to its faces, as it was; such a solid by itself still holds what is
  outside it. Where a point can't be classified in a solid held the distance is the one to the faces, with a
  `measurement.distance-unproven` warning whose `lower` is 0.

### Known limits

- **A point outside a few valid imported solids can still read as inside** (decision 82451): the classifier's fault, as for the
  solid by itself, but `Distance` now asks it of every solid held, so an assembly holding one can show a false clash.
