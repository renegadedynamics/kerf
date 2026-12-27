### Fixed: fillets at corners of four edges and more (lane MEC)

- **Fixed: where two or more of the edges at a corner of four or more were rounded, the corner was filled with a patch
  that wasn't the round, valid and without a word** (decisions 87301 to 87313; OCCT does the same). Every edge rounded
  by one radius now leaves the ball's skin; anything else leaves the mitre. At made corners of four to eight edges,
  right before and now: two rounds 116 and 4,242 of 4,407; more but not all of the edges 4 and 2,628 of 2,771; all by
  one radius 1,468 and 2,741 of 2,745; all by radii that differ none and 2,597 of 2,736. The rest carry a warning, but
  for seven of 13,856, 0.04 of the radius off at most.
- **The mitre** is what each round leaves, cut alone, in common (between concave edges, what either adds). It covers
  curved faces, chains and loops through several such corners, and radii that change along an edge, and doesn't depend
  on the order of the edges, but where only the order asked can be built (decision 87313). The result is held to each round asked, so that none can be missing (decision 87309).
- **Radii less than 1e-7 apart are one,** as 0.3 and 0.1 + 0.2 (decision 87310).
- **The ball's skin,** where every edge of a corner of planes is rounded by one radius: pieces of ball and cylinder.
- **A corner of three edges and two rounds that was refused for its patch** (decision 86505) is built as the mitre where
  that can be proved, as a hexagonal prism's upright and top edge past 4.33. What is still refused says which corner,
  how far off it is and what to try.
- **New warning `fillet.corner-patched`** (`FilletDiagnostics.CornerPatched`) for each corner of four edges or more that
  is still filled with a patch more than 0.01 of the radius off the ball, or in the place of a mitre, with the values
  `off` and `radius`, and the corner and its edges as shapes. Also where two rounds along spline edges, as a loft's
  rim, are mitred round a re-entrant corner, where the ball would turn (decision 87311; no `off`): those were silent.
- **Fixed: a corner of two edges at different angles was held to what any of the other edges leaves, not all of them,**
  where three edges or more were asked, in fillets and chamfers (decision 87307).
- **Results change** at such corners: other volumes and other faces. Fillets without such a corner are as they were.
- **Time:** the mitre of three rounds or more takes up to 2.7 times as long as the patch did, and of all the edges with
  radii that differ 3 to 4 times, as each round after the first is a Boolean; on an imported part with curved faces up
  to 3.5 and 18 times (1.4 s). Now and then up to four ways are tried, for seconds, before the patch is kept.
