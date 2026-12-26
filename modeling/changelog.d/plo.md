### Fixed: placements, tangents and pieces along the outline of a face that closes on itself (lane PLO)

- **Fixed: `PlacementAt`, `Placements`, `DistributePlacements` and `ParameterAt` along the outer wire of a cylinder's,
  cone's, sphere's or torus' side** could face backwards or across the wire, with nothing said (decisions 73001 and
  73002). A position given as a length or a share is now followed to its edge and never found again from its point, and
  the wire's curve runs every edge the right way. Listed as a known fault in 0.13.0.
- **Fixed: `Trim` of such a wire** joined the pieces in the wrong order, failed, or threw at a cone's tip, and
  `OrderEdges` gave the seam's two passes in either order. Trimming a long wire is faster too: 105 to 0.8 ms for 199
  lines.
- **Results change: a point the curve passes twice is refused where the answer depends on which pass is meant.** That is
  the seam of such an outline, or where a curve crosses itself. `TangentAt(point)` and `DerivativeAt(point)`, where the
  passes differ, `Trim` and `TrimToLength` at a point, `ReferencePoints.Between` and a `BridgeEnd` past G0 fail with
  `modeling.not-measurable`, which gives the positions: pass the one you mean. They picked one without a word before. Every
  pass within 1e-6 of the point counts, so a crossing given to 6 or 7 decimals is refused too. A corner, a closed curve's
  start and a point beside either are one place, and answered as before.
- **Fixed: positions along a line and a loop, reversed, jumped** from the line's far end to the loop, as its edges came out
  of order (decision 73003).
- **`ParameterAtPoint` gives the first of such places**, as the curve runs.
- **`TangentAt` given a cone's tip** is along the side, not across it.
- **Unchanged to the bit:** positions, tangents, placements and pieces along flat outlines and open wires.
- **Cost:** `TangentAt` at a point takes about as long as before or less, at a joint too. One that is refused takes longer:
  60 to 270 us on the seam of an extruded spline. `PlacementAt` on a cylinder's outline goes from 10.9 to 0.16 ms.
