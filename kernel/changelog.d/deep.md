- **The Boolean check no longer takes a distance as exact** (decision 63001): to tell a point well inside a shape from one
  within its tolerances, the check measured the point's distance from the shape and read the value the search found,
  which the truth may be below by the search's own uncertainty (up to a thousandth of it, or a face's edge gap) or
  further where the search says it couldn't prove it (`measurement.distance-unproven`). A point now counts against a
  result only where the least its distance is proved to be is deep enough. Where only distances not proved so would
  refuse a result, it is still refused, `kerf.invalid-result`, but the message says the result can't be shown right
  rather than that it is wrong. No result changes in lane volchk's sweeps (24,316 drafts and draft prisms, 16,847
  tapered prisms), the Boolean sweeps or the test suites: where such distances occurred, each refusal rested on proved
  points or on the result's grown tolerance too. **A refusal's message can change**, with the result and the code
  the same: it may name a different point, or say the result can't be shown right where it said it was wrong (the
  common of two spheres a millionth apart does). One new refusal is possible, none seen: a point the classifier holds
  on the result's boundary was let off where its distance from that boundary was found deep, and is now let off only
  where that is proved, or the result is refused as not shown right.
