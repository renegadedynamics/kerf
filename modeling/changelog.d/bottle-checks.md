- **`Hollow`, and `Offset` with `Openings`, check their shells faster, with the same results** (the kernel's decisions 5001
  and 5002): the shell check no longer proves a plane's edge gaps again for every point, and it builds each face's
  classifier once for the check, not once a point, and keeps none after it. Bento's bottle example recalculates in about
  half the time it took in 0.10.0. Each result is the same, bit for bit, and a held result keeps no more memory than in
  0.10.0.
