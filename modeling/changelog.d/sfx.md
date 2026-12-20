### Results change

- **Imported STEP models state honest edge tolerances** (kernel decisions 98101, 98102): the healing's edge fix measures
  the curves it keeps on every knot span, and the read checks every edge's tolerance against that measure, raising the
  understated with the warning `exchange.tolerance-raised` (or `exchange.tolerance-understated` past the read's largest
  tolerance). Imported edges that claimed to lie within 1e-7 of their faces while 0.3 mm off now say so.
  An imported edge whose curve on a face lies so far off that no tolerance should state it (further than ten times
  its size and 1 mm) is left not SameParameter and said, `exchange.curve-off-edge`.
