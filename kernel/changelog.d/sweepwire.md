- **Breaking: `CurveFrameMode.CorrectedFrenet` is now `CurveFrameMode.MinimalTwist`, rotation-minimizing off a plane too**
  (decision 86001). The corrected Frenet law twisted where a path isn't planar: 14.46° too far over two turns of a helix,
  1.52° along a 3D spline, 3.94° round a closed 3D loop. Planar curves give exactly what they gave. `SweepFrame.MinimalTwist`
  sweeps in it; round a closed path its closing turn is spread evenly, so the sweep closes on itself (decision 86002).
- `Sweeps.Measure`: what a sweep will meet, measured on its own laws without building it (decision 86004): its tightest
  bend against the sections' reach towards the centre of curvature, proved below 1 or found at or past it
  (`SweepBend.Proven` false for a bound that could be neither), the joins and the sections' reach into each, the edges'
  lengths and the frames' twist. `Sweeps.PathFrames`: the frames a sweep places its sections in.
- `SweepOptions.CornerAngle`: the smallest turn treated as a corner (OCCT's `angmin`; the surfaces' angular fitting
  tolerance is left as it was); null keeps OCCT's 0.57°, under which a turn is smoothed by tilting the section
  (decision 86005).
- The cause of OCCT #1630 is found: on some planar curves the corrected Frenet law turns its binormal over near the
  ends, and the sweep fails. The minimal-twist frame checks for it (at 256 points: a check, not a proof) and carries
  the frame itself there (decision 86001).
- A sweep that crosses itself where its path comes back within twice its sections' reach is refused,
  `construction.sweep-folds`: the clearance is proved on the spine, and where it can't be, the swept faces are intersected
  (decision 86006). Springs whose coils clear each other cost 40 to 140 ms more; where coils cross, about 1 s.
- A failed sweep round a closed path, in a frame other than the minimal-twist one, says the angle its frame comes back
  turned by (value `closing-turn`), where OCCT blamed sharp corners (decision 86002).
- A sweep whose stored edge, face or vertex tolerances grew past ten times the tolerance asked (the corners' fillings
  stored 0.3 to 0.85 where 1e-4 was asked) reports it as an inexact fit (decision 86008).
- **Breaking: `SweepOptions`' defaults are now the minimal-twist frame and right corners** (decisions 86001, 86005),
  where they were OCCT's corrected Frenet frame and transformed corners. Transformed corners turn the section round a
  corner, so the volume near it is wrong, silently: a disc round a corner of 30° came out 6.7% short there, 90° 50%,
  150° 93%; right corners hold the section's area times the path's length exactly between straight edges. The corrected
  Frenet frame turns the section where a path's curvature changes direction off a plane. **Migration:** to keep the old
  results, write `Frame = SweepFrame.CorrectedFrenet` and `Transition = TransitionMode.Transformed`; the fallback to the
  Frenet and discrete frames (`TryOtherFrames`) still applies only to the corrected Frenet frame. A right corner too tight
  for a thin profile fails where transformed built it (OCCT #639's T profiles), saying so.
- A sweep made with `TransitionMode.Transformed` whose path has a corner warns, `construction.sweep-transformed-corner`,
  with how many (`corners`) and the sharpest turn (`degrees`), naming where it is and the volume risk.
- The Bernstein curvature roots that the measure and the fillets' bend limits share no longer allocate as they halve,
  and the binomial table is read without a lock. Ordinary sweeps, checks and all, take 0.55× to 1.4× the base's time
  (best of 11, two runs each), and 1.04× to 1.8× its allocation; a straight sweep of a rectangle, 1 ms in the base,
  takes about 1 ms more (1.6× to 2.3×), the measure's and checks' fixed cost.
- **Fixed: a thin swept tube fitted closely came back inside out and was refused** (decision 86009): a disc of radius 0.01
  along a steep helix, fitted to 1e-5, measured −0.0403624 and failed `construction.sweep-folds`. The solid is now
  oriented by its first cap, which must face back along the path, and OCCT's ray from infinity only where the cap can't say.
- A minimal-twist sweep round a closed path with corners whose frame comes back turned, which OCCT can't build, fails as
  `construction.sweep-closed-corners-turned`, with the turn (`closing-turn`) and the corners (`corners`), advising to
  fillet the corners (decision 86010). It failed before as crossing itself or invalid: review 1's closed 3D pentagon
  under every rule.
- **Fixed: a failed sweep round a closed path in a frame other than the minimal-twist one threw** where it should have
  said its closing turn, its value named `closingTurn`, which a value's name can't be (decision 86002).
- **Fixed: false refusals of sweeps as crossing or folding:** a rib reaching nearly to its arc's centre (its exact
  planar and cylindrical faces met at their shared edge; decision 86011), and a square offset from a twisting loop (its
  faces' sample cells crossed where the surfaces don't; decision 86012). Real crossings between planar and cylindrical
  faces are still found.
- `SweepMeasure.LargestTilt` and `TiltPoint`: the section's largest tilt from square, and where; `UpClearance`: under
  a constant binormal, a proved least angle of the path from it. A tilted section's bend is proved with its tilt.
  `LargestTwist` is unwrapped, so a twist past half a turn (448° on a steep helix under an up direction) is all reported
  (decision 86013).
- **Fixed: the minimal-twist frame's normal on a straight piece could turn 90° with the size of the path**, the
  tangent's rounding picking a different axis: an L section along filleted straight runs measured a tightest ratio of
  0.2319 at size 1 and 0.2748 at 1000; now 0.274768 at every size (decision 86014). OCCT's Frenet law itself, and an
  explicit Frenet frame, are unchanged.
- **Fixed: a constant-binormal sweep refused right sweeps along ordinary 3D splines** (decision 86015): the bounds
  between the points checked are refined where they are loose, and widened by the frame's own turn rate; a failed bound
  says the direction couldn't be shown clear, not that it came within 0°. `UpClearance` is 0 where nothing was shown.
- A sweep along straight edges skips the frame sampling, a single straight edge the crossing proof, and the
  minimal-twist frame is carried only past the curve's start (decision 86016).
- **Fixed: a thin swept tube round a closed path could come back inside out and be refused**; with no cap, the sign of
  its volume orients it (decision 86018).
- The transformed-corner warning's threshold is documented: the corner angle, or OCCT's 0.57° where none is given.
