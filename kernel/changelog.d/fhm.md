### Fixed: checking some sweeps and lofts for crossings ran out of memory (lane FHM)

- **Fixed: a sweep with a long flat side beside a small rounded corner could take gigabytes, or all the memory there was,
  while its result was checked** (decision 84701; in every version with the check). A gutter of radius 0.1 round one corner of
  60° between legs of 30, set down slantwise, ran out under 4 GB; so did an off-centre rectangle of 0.72 by 0.24 round a
  closed path of ordinary size, as one of its sides passes 0.04 from the path. The check now takes about the same memory
  whatever the sides' length: 14 MB for that whole sweep, legs of 30 or of 30,000.
- **Faster:** over 4,000 random sweeps the check took 120 s in all, where it took 1,116 s; on small ones it takes about as long
  as before. A ruled loft with many small faces beside a long one is checked in half the time or less.
- **Every answer is the same**, the message and the place it names included, wherever the old check finished (decision 84702).
- **New refusal: a check that isn't finished says so** (decision 84703). A shape with so many pieces close to one another that
  the search reaches its work budget is refused with `construction.sweep-folds` or `construction.loft-folds`, the message
  saying that the search for a crossing wasn't finished. No shape of the tests uses a hundredth of it.
- **Cancelling** stops the check at every stage; the part that filled the memory didn't look.
