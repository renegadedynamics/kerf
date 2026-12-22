### Fixed (lane RCE)

- **Fixed: a Boolean run in parallel could, rarely, leave a vertex's tolerance below the serial result** (decision
  95201). The parallel solvers that build pcurves share vertices, and one of them raised a vertex's tolerance without a
  lock (as OCCT does): a larger value could be lost to a concurrent smaller one, so the result could depend on the
  threads' timing. Raising a tolerance is now an atomic maximum, so every order gives the serial result. Not seen in a
  Boolean in any test; a stress of the raise itself lost the larger value in 41 of 3,000 rounds before. A raise costs a
  few nanoseconds more.
- **Fixed: giving a new edge the pcurves of a seam it lies along gave it only one** (decision 95202), from two OCCT bugs:
  the check that the old edge is a seam of the face always said no, and the transfer dropped a seam's second pcurve.
  Booleans never reach this case and are unchanged.
