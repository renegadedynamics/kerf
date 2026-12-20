### Changed: edges' tolerances proved on more surfaces (lane BPE2, through the kernel)

- **The kernel's proof of an edge's tolerance now covers surfaces of extrusion and revolution, periodic B-splines,
  parabolas and offset curves and surfaces** (kernel decisions 98901–98904): a Boolean's section edges on such faces,
  stated `Measured` before, can be stated `Proved` by the assurance layer, or `AtLeast` where a point lies beyond the
  tolerance. The guide's "How sure a stated figure is" lists the kinds.
