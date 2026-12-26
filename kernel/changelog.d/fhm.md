### Fixed: checking some sweeps and lofts for crossings ran out of memory (lane FHM)

- **Fixed: a sweep with a long flat side beside a small rounded corner could take gigabytes, or all the memory there was,
  while its result was checked** (decision 84701; in every version with the check). A gutter of radius 0.1 round one corner of
  60° between legs of 30, set down slantwise, ran out under 4 GB; so did an off-centre rectangle of 0.72 by 0.24 round a
  closed path of ordinary size, as one of its sides passes 0.04 from the path. The check now takes about the same memory
  whatever the sides' length: 14 MB for that whole sweep, legs of 30 or of 30,000.
- **Faster:** over 3,400 random sweeps the check took 94 s in all, where it took 650 s; on small ones it takes about as long
  as before. A ruled loft with many small faces beside a long one, or a sweep of a section of many sides along an arc, is
  checked in under half the time: 7 s for a gear's section of 25 teeth, not 130 s.
- **Every answer is the same**, the message and the place it names included, wherever the old check finished (decision 84702).
- **New refusal: a check that isn't finished says so** (decision 84703). A shape with so many pieces close to one another that
  the search reaches its work budget is refused with `construction.sweep-folds` or `construction.loft-folds`, the message
  saying that the search for a crossing wasn't finished. No shape of the tests uses a thirtieth of a limit; a gear's
  section of over about 130 teeth along an arc does pass it, where the check used to take over 700 s for 50 teeth.
  The refusal gives the limit it reached. The pairs of pieces the check keeps are bounded, at about 1.2 GB for the whole
  process; the rest of its memory grows with the number of faces, as before: by about
  57 KB a face in ruled lofts, and more in threads.
- **Cancelling** stops the check at every stage; the part that filled the memory didn't look.
