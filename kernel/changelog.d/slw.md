### Fixed: Booleans on long threads and thin rings took minutes, and their slowest steps weren't cancellable (lane SLW)

- **Faster: Booleans with long spline edges near the points their check places** (decision 89212). FIG4191
- **Faster: Booleans made again because their first result had gaps** (decisions 89213 and 89214). Crossings already walked
  and face volumes already integrated are read back by the next way. FIG23062
- Results are the same to the bit.
- **A cancel or time limit is heard sooner** while faces are united, edges measured, curves fitted and points placed
  (decision 89215). FIGLOOK
