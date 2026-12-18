- **Results change: were wrong, unflagged. `FindMeetings` on a freeform face no longer reads a crossing as a touch, or two
  crossings as one, where the surface winds round an axis within a few T of the edge** (decision 92801; review 8's M2,
  0.12.0's known limit). A piece of the edge is read as continuous only where the surface near it is shown one sheet
  over a plane, as well as one piece in parameters. A ramp's turns lie over each other, so there the edge is halved on,
  and answered where its parts come to lie near one turn, or refused (`measurement.intersection-unsettled` or
  `-undecided`). On review 8's ramp grid (144 calls) the result went from 51 wrong, 38 right and 55 refused to 52 right
  and 92 refused; none that was right before is refused now. Near a pole of an offset surface the same check refuses
  where the walk needs it. **Still a known limit, not changed by this:** a crossing next to a notch or re-entrant corner
  in a face's natural (untrimmed) boundary, within about T, can be reported as a `Touch`, unflagged (decision 92801); a
  fix is pending.
