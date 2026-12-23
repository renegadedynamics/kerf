### Faster (lane HMV)

- **`ModelShape.Verify()` proves its edges side by side** (decision 99802): each edge's figure is worked out on the
  machine's threads into its own place and read in the edges' order as before, so the figures, warnings and class are
  the same on any number of threads (one in a runtime without threads). On a loaded machine in Release,
  as1_motor.step's audit (864 edges) went from 13.1 s to 6.5 s and tr9_r1001-ec.stp's (2,660 edges) from 22.5 s to
  5.1 s, every figure the same.
