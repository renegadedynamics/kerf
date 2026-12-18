- **Results change: were wrong, unflagged. `FindMeetings` on a freeform face no longer reads a crossing next to a notch
  in the face's natural (untrimmed) boundary as a `Touch`** (decision 93701; the known limit decision 92801 left). Where
  the surface near a piece of the edge reaches a natural edge of the face that is neither a seam nor a pole, the piece is
  read as continuous only where the surface there is shown to lie inside every tangent of that edge (straight edges
  pass; a notch, a re-entrant corner at a knot or at a pole, and a curved edge don't; nor does an offset's).
  Elsewhere the edge is halved on, and answered where its parts come away from the natural edge, or refused
  (`measurement.intersection-unsettled` or `-undecided`). On review 10's sweeps (about 10,000 calls) every answer is
  unchanged but in the polyline ramp tables at a 2.5T gap, where 31 wrong answers and 10 answers the referee counts right
  are now refused.
  Crossings within a few T of a curved natural edge are still answered (none refused in 2,160 tried) but cost about
  1.6× there (1.2× with JIT); elsewhere the cost is unchanged.
