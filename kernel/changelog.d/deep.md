- **The Boolean check no longer takes a distance as exact** (decision 63001): to tell a point well inside a shape from one
  within its tolerances, the check measured the point's distance from the shape and read the value the search found,
  which the truth may be below by the search's own uncertainty (up to a thousandth of it, or a face's edge gap) or
  further where the search says it couldn't prove it (`measurement.distance-unproven`). A point now counts against a
  result only where the least its distance is proved to be is deep enough. Where only distances not proved so would
  refuse a result, it is still refused, `kerf.invalid-result`, but the message says the result can't be shown right
  rather than that it is wrong. No result changes in lane volchk's sweeps (24,316 drafts and draft prisms, 16,847
  tapered prisms), the Boolean sweeps or the test suites: where such distances occurred, each refusal rested on proved
  points or on the result's grown tolerance too. No search in them said `measurement.distance-unproven`.
