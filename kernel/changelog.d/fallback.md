- **`ExtrudeUntil`'s fallback is quicker, with the same results** (decision 58001): where the draft prism's own Boolean is
  refused and its result is made again (Kerf's own Boolean of the prism, their common part, the prism run further past
  the shape), each check of those tries asked the same points of the same inputs how deep they lie, and searched for
  each distance afresh. Once the first try is refused, the distances to frozen shells are kept until the last try and
  read back; a right first try keeps nothing. The hollow sphere's pockets made right by a longer prism allocate about
  40% less (1.7 GB to 1.0 GB). Nothing is kept after the extrusion, nor for a shell that isn't frozen, nor where a
  search reported anything. Every verdict, diagnostic, volume and BRep is the same, bit for bit (lane volchk's sweep of 24,312
  drafts and draft prisms, and its 16,847 tapered prisms against their cone references).
