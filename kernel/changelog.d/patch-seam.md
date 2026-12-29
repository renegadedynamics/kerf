### Added: an internal closer fit in the sewing, for Kerf.Modeling's second try (lane patch-seam)

- **Nothing changes for callers of the kernel**: the closer fit of an edge sewn from two that run along one curve at different
  paces is off, not public, and asked for only by Kerf.Modeling, after its own check has refused an ordinary sewing
  (decisions 95351 and 95352).
