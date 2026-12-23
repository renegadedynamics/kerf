### Results change: stated tolerances cover the distance measured

- **The measure of an edge's distance from its faces finds peaks beside and between a surface's knot lines** (decision
  99801), and never reads less than before: a smooth top just before a knot line, a top beside a kink, a narrow span of
  the surface and a periodic surface's seam were passed by. The healing, the STEP reader, the Booleans' fitted edges and
  `EdgeFigures` use it. Over the STEP corpus's 338 files, 158 of 149,484 stated tolerances move, every one up, by 5% at
  most.
- **Past its bound the measure refuses rather than thins** (decision 99801): an edge whose curve on a face crosses about
  15,600 to 110,000 knot lines (hundreds of turns round a surface of many spans) is given an infinite distance, which is
  never stored as a tolerance: the edge is left not SameParameter, and the STEP reader says so.
- **Cost** (decision 99803): about 1.15 times the measure before over the STEP corpus's edges; 2.0 to 3.3 times on a
  single edge on a rational, offset, extruded or revolved surface (by up to a few milliseconds), and up to 6.6 times
  where a cubic curve runs many turns past a periodic seam.
- **SameParameter never states a tolerance under the distance it leaves** (decisions 97001, 97002): in the Booleans,
  `Simplify`, sewing and wherever it is called, by up to ×4.5 in the Booleans' corpus. Where one fit is off by more than
  the tolerance asked, the curve on the face is fitted again in pieces cut at the kinks, and kept if closer; such a
  curve can now be C0 at those points.
