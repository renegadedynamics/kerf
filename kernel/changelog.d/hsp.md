### Faster: healing and reading STEP, with the same results (lane HSP)

- **`ShapeFixer`'s healing takes about half the time**, winning back much of what 0.13.0's measure of every edge against
  its curves on faces cost (decision 88501). Over 289 STEP files of OCCT's test data the healing of the shapes read takes
  0.51 times as long in total (a typical file 0.67 times) and allocates a third less; `Step.Read` as a whole takes 0.82
  times as long (a typical file 0.88). More than half of the measures repeated one already made: each is now made once in
  a healing or a read, and once for a part however often an assembly places it. Nothing is kept after the call.
- An edge that isn't yet SameParameter is no longer measured on curves its fix doesn't take (decision 88502).
- The shapes, tolerances, warnings and refusals are the same to the bit: compared on the 289 files, read and healed, one
  at a time and side by side, and on 2,560 BREP files healed.
