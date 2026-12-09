- **`ExtrudeUntil`'s fallback is quicker, with the same results** (decision 58001): where the draft prism's own Boolean is
  refused and its result is made again (Kerf's own Boolean of the prism, their common part, the prism run further past
  the shape), each check of those tries asked the same points of the same inputs how deep they lie, and searched for
  each distance afresh. The distances to frozen shells are now kept while the extrusion runs and read back. The hollow
  sphere's pockets made right by a longer prism allocate about 40% less (1.7 GB to 1.0 GB). Nothing is kept after the
  extrusion, nor for a shell that isn't frozen, nor where a search warned. Every verdict, diagnostic, volume and BRep is
  the same, bit for bit (24,312 drafts and draft prisms of lane volchk's sweep, and its 16,844 cone references).
