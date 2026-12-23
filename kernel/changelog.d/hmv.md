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
- **Cost of the measure** (decision 99803): about 1.15 times the measure before over the STEP corpus's edges, and from
  1.0 to several times on a single edge, by its kind. Each edge was timed against the measure before in the same
  process. Six corpus files (50,143 uses): 1.12 to 1.17 times in four runs on a loaded machine (1.76 to 2.09 s before,
  2.03 to 2.43 s now). A curve on a bicubic patch of 10 by 10 to 200 by 200 spans: 1.1 to 1.4 times, about 1.2 at the
  middle (it was 1.4 to 3.1 with the supplement as first written). A contrived pcurve of degree 11 flicking across a
  knot line by a rounding step: 1.1 and 1.3 times where 5 and 20 lines cross it, 1.8 at 100 and 2.2 at 1,000 (2.6 to
  11.6 before). A helix with a straight pcurve on a periodic cubic tube: 1.3 to 2.0 on a tube of 8 to 40 lines, 2.1 to
  2.9 on one of 80 lines. Not sped up at all, and costing what the supplement first cost: edges on rational surfaces,
  offsets, extrusions and revolutions, and periodic curves, 2.0 to 3.3 times (0.09 to 2.4 ms an edge before, 0.24 to
  5.9 ms now; a rational tube under a helix of 200 turns 36 ms and 81 ms); and a cubic pcurve many turns past a
  periodic surface's seam, 2.0 to 3.3 times and, at 50 turns over 80 lines, 4.6 to 6.6 (3.0 ms before, 18 ms now). Of
  the review's 90 shapes 43 were at twice or more. The owner accepted this cost on 22 Dec. Where it is faster: a
  narrow piece between two crossings is no longer sampled where its largest distance is proved within what is found
  already, bounded from three to seventeen points read from the poles of the spans it lies in (lines and non-rational
  Bezier and B-spline curves on planes and non-rational Bezier and B-spline surfaces), or found on its polynomial.
  Everything else is sampled as before, and every sample and bracket outside proved pieces is the same, so the figure
  isn't under the supplement's as first written but for the rounding of the points and of their parameters: over the
  corpus's 149,484 stated tolerances none differs from it. A piece that may hold the largest distance of all is
  sampled as before, not stated by its bound, for the first four of an edge and wherever the bound stands more than
  1e-10 over what is found (far from the origin: the bound's excess is about 5e-14 of the coordinates); so an edge
  whose distance is rounding alone, with more than four such pieces, may be stated up to 1e-10 over what the samples
  read, and no further. A piece narrower than a knot-line crossing's own pair of samples is never proved, and is
  sampled and refined round as before, unless it is a single parameter on a knot line or at a span's end, whose
  distance is taken. The crossings of a straight pcurve many turns round a periodic surface are placed by about five
  points of the pcurve each, where the bisection took forty.
- **Known limit, the measure before the same**: the measure samples the intervals a curve reports, which for a smooth
  B-spline of degree 5 or more is one for the whole curve, not one a knot span; a bump one span wide on such a curve of
  200 spans can be missed whole (decision 99801). Since fixed: see lane KNT's entry (decision 83401).

### Added (lane HMV)

- **`EdgeFigures.Of(edges, faces, budget)`: many edges' figures at once, worked out side by side** (decision 99802),
  each exactly as `EdgeFigures.Of(edge, faces, budget)` gives it, in the edges' order, the same on any number of
  threads (one in a runtime without threads). Cancellable at every edge, face and piece.
