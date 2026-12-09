- **The Boolean check is quicker, with the same results** (decisions 47001 and 47002): its classifiers of the inputs and
  of the result share the work for each face they have in common (its intersector, polyhedron and boxes), and its proofs
  share one 2D classifier for each face, each made once a check instead of once for each classifier or proof that asked.
  Nothing is kept after the check, so a held result keeps no more memory. Every verdict, diagnostic and volume is the same,
  bit for bit.
