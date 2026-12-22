### Results change

- **Booleans, sweeps and faces made on a wire's plane state their edges' tolerances at least at their measured distance
  from their faces** (kernel decision 99502): a few edges' tolerances rise, by up to 0.8% in the Booleans of
  OCCT's corpus and by more in some sweeps and pipes, whose samples can miss a peak between them; so `Verify` no longer
  finds them understated.
- **A flat face lying along a cylinder's or a cone's seam can be drafted** (kernel decision 99506): a cylinder cut in half
  at its seam refused the draft of its flat face, as the edge moved off the seam kept a stray curve on the round face.
- **A sweep no longer throws an `ArgumentException` where its faces' fit ends in very narrow spans** (kernel decision
  99507): it is refused where the faces cross and builds where they don't.
