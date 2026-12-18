- **Results change: were wrong, unflagged. `FindMeetings` on a freeform face no longer reads a crossing next to a notch
  in the face's natural (untrimmed) boundary as a `Touch`** (decision 93701; the known limit decision 92801 left). Where
  the surface near a piece of the edge reaches a natural edge of the face that is neither a seam nor a pole, the piece is
  read as continuous only where that edge's image is shown convex towards the surface (straight edges and outward
  bulges pass; a notch, a re-entrant corner at a knot or an inward bulge doesn't). Elsewhere the edge is halved on, and
  answered where its parts come away from the natural edge, or refused (`measurement.intersection-unsettled` or
  `-undecided`). On review 10's sweeps no answer that was right before is refused now (MEASUREMENT_SUMMARY).
