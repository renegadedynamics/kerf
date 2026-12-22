### Fixed (lane HMV)

- **The every-span measure of an edge's distance from its faces finds tops beside and between a surface's knot lines,
  and never reads under the measure before** (decision 99801). A peak sampled at a knot line's crossing was refined
  only towards the other sample of its pair where that one read higher by rounding, so a smooth top just before the
  crossing was passed by; a top just before a real kink (a knot where a curve, or a knot line where the surface, isn't
  C1) was no peak of the samples; a span of the surface a few sample steps wide or less was sampled by the steps, not by
  its own width; and a periodic surface's seam, and its lines past the seam, weren't looked for at all. The measure
  before is now kept whole as a base pass, and a supplement only adds to it: samples by its own width in each piece
  between crossings that the grid samples thinly, a thousandth of a step beside each kink, the lines past the seam, and
  a refinement of each peak past samples that say nothing about it. The figure is the largest either finds, so it is
  at least the measure before on every edge (5,400 random cases bit for bit in a test; 0 under it in 2 million more,
  nor in 9.5 million shapes of hill climbs for one).
  bug33261.stp read with its healing stated an edge at 4.69383e-6 where its curves lie 4.69398e-6 apart; it now states
  4.92868e-6 (5% over the measure, as the healing states an edge its tolerance doesn't cover). Over the STEP corpus's
  338 files read with and without their healing, 158 of 149,484 stated tolerances move, every one up: bug33261's two
  edges by 5%, five by 0.16% to 0.56% (bug32239, trj3_s1-ct), three by 7.7e-6 to 0.059%, and 148 by under 1e-7 (the
  last digits of a refinement). The healing and the read's own check use the same measure, and so do the Booleans'
  fitted edges (BRepLib's SameParameter) and the shape assurance's edge figures. The corpus gate's inputs ledger loses
  bug33261's two rows, all its edges now proved.
- **The measure's added work is bounded, and past the bound it refuses rather than thins** (decision 99801). The
  supplement may add 2^20 samples between crossings and spend 2^24 evaluations in all; an edge whose pcurve crosses more
  knot lines than that measures (about 110,000 for a line on a ruled surface, 35,000 for a cubic on a bicubic one,
  15,600 at high degrees: a curve running hundreds of turns round a periodic surface of many spans), or has millions of
  kinks, is given the infinite distance within milliseconds. The measure before answered such an edge from samples
  that met none of its crossings. An infinite distance, by this route or the older one of a point that can't be
  evaluated, is never stored as a tolerance: BRepLib's SameParameter leaves the edge not SameParameter with its
  tolerance and its vertices' as they were (it stored 2e100 and flagged the edge where the approximation was done at
  a loose tolerance), the fillets treat it as a failed approximation, the healing leaves the edge not SameParameter.
  `EdgeFigures` and the STEP read's warnings (`exchange.tolerance-understated`, `exchange.curve-off-edge`) say "a
  curve on a face crosses more knot lines of the surface, or has more kinks, than are measured" for it, and a healed
  read no longer says such an edge strayed ten times its size. Every loop of the measure checks for a cancel.
- **Cost of the measure**: on six corpus files (50,143 uses) 1.13 to 1.16 times the measure before, on a loaded
  machine (the worst file, bug33261, 1.16 to 1.22); an edge whose every knot is a kink 0.99 to 1.24. It costs more
  wherever a pcurve crosses many knot lines of its surface, each crossing now a piece sampled by its own width: a
  curve on a bicubic patch of 10 by 10 to 200 by 200 spans 1.4 to 3.1 times, a helix on a periodic cubic tube 1.4 to
  5.5, an edge across 20 or 500 kinked lines 1.7 and 1.9, a contrived pcurve of degree 11 flicking across 1,000 lines
  11.6. A pcurve running many turns round a periodic surface, whose lines past the seam the measure before didn't
  look for, costs what its crossings cost: 1,000 lines by 100 turns 0.5 to 0.7 s where it took 4 to 9 ms.
- **Known limit, the measure before the same**: the measure samples the intervals a curve reports, which for a smooth
  B-spline of degree 5 or more is one for the whole curve, not one a knot span; a bump one span wide on such a curve of
  200 spans can be missed whole (decision 99801). To be dealt with on its own.

### Added (lane HMV)

- **`EdgeFigures.Of(edges, faces, budget)`: many edges' figures at once, worked out side by side** (decision 99802),
  each exactly as `EdgeFigures.Of(edge, faces, budget)` gives it, in the edges' order, the same on any number of
  threads (one in a runtime without threads). Cancellable at every edge, face and piece.
