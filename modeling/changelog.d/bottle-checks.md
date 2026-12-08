- **`Hollow`, and `Offset` with `Openings`, check their shells faster, with the same results** (the kernel's decisions 5001
  and 5002): the shell check no longer proves a plane's edge gaps again for every point, nor builds a face's classifier
  again for every point. Bento's bottle example recalculates in about half the time it took in 0.10.0, and allocates
  a fifth less. Every result is the same, bit for bit.
