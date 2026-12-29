### Fixed: Booleans on long threads and thin rings took minutes (lane SLW)

- **Faster: Booleans with long spline edges near the points their check places** (decision 89212). A box joined over a modelled
  thread of 250 faces took 138 to 153 s and takes 57 to 90 s, on a machine 73 to 100% busy.
- **Faster: Booleans made again because their first result had gaps** (decisions 89213 and 89214). Crossings already walked
  and face volumes already integrated are read back by the next way. A notch in a ring of radius
  500 with rounded edges took 109 to 122 s and takes 83 to 87 s, likewise.
- The results of these are the same to the bit.
- **Faster and closer: the area and volume of long spline faces, and of faces whose boundary has very many knot spans**
  (decisions 89216 and 89217). A long face is integrated across, in work that grows with its spans and not their square; a
  boundary curve fitted with hundreds to tens of thousands of spans, as a Boolean's is, is taken in runs. The notch above then takes 37 to 42 s. Their figures
  move: on 2,467 real parts by at most 6.4e-8 of themselves at the default 1e-6, on made-up faces by more, mostly
  where the old figure was the one out. Others are the same to the bit.
- **A cancel or time limit is heard sooner** while faces are united, edges measured, curves fitted and points placed
  (decision 89215). Over the two Booleans above the longest stretch without a look is 1.0 s of processor time (1.2 s before).
