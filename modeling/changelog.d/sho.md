### Fixed

- **A small part's shell or offset with openings that failed at its own size is made on a copy scaled up by a power of
  two and scaled back** (kernel decision 99201). A box 1e-3 mm across (10 scaled by 1e-4), with or without its upright
  edges rounded, hollowed by a tenth of its side, failed; `Hollow`, `Shell` and `Offset` with openings now build it,
  checked at the part's own size, and the kernel's info `offset.scaled` among the step's warnings says so. Parts 10 mm
  across or more, and every shell that builds at its own size, are unchanged; the tolerance applied (the offset rule's,
  or the one given) is scaled with the part, so the result is held to it.
