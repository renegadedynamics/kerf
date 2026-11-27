- **A thread's distance is proved to the model's tolerance** (decision 11401): `MeasureOperations.Distance` between a bolt
  and its tapped hole (or any shapes whose faces are ruled helicoids of one screw, such as Swarf's threads, B-splines
  ruled between one-turn helices) proves the least in closed form at each angle between their faces and by a search in
  that angle, so `DistanceResult.Allowance` is 2e-7 where it was up to a thousandth of the gap, and the
  `measurement.distance-unproven` warning that M8 to M12 bolts in step gave is gone. Measured M3 to M12, coarse and fine,
  in step and out of step, either hand, and a two-start thread: within 2.6e-8 of a reference worked out from the thread form alone. With a lead-in
  and a chamfered tip the allowance is the proved distance of the Boolean's section edges from the flanks they lie on (up
  to 4.6e-6). The helicoid faces are recognised by a proof that they are within 1e-6 of the exact form; threads of
  another pitch, hand or axis are searched as before. The values are unchanged.
- **A distance from a solid is no longer given an allowance of twice the solids' largest edge tolerance where it is
  further than that** (decision 11402): that floor stands for a vertex inside the solid by less than the classifier's
  margin, which can't give a value further than the margin. A Boolean's result with section edges of tolerance 5e-6 had
  an allowance of at least 1e-5 at any distance; it is now 2e-7 where proved. Distances within twice the margin keep it.
