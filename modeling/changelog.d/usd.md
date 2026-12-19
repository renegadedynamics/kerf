### Fixed

- **Booleans and `Clean` on a joined loft's side face no longer fail where they cross its seam** (kernel decision
  96501): the kernel's simplify refused (as not valid) a joined loft cut in two and fused again, or cut by a slab, and
  now gives the loft, its side one face with its seam, volume unchanged.
