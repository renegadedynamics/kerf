### Faster

- **`NetworkSurface` of polynomial curves (lines, splines) is built at the curves' degree** (kernel decision 95901), not
  three times it: about a ninth of the poles or fewer, and faster to build and to prove free of folds. The hull-like
  6 x 6 network of 11-point splines went from 270 x 270 poles of degree 9 (72,900) to 48 x 48 of degree 3 (2,304),
  about 1.2 s to 0.15 s a network, its fold proof 0.32 s to 0.04 s. A grid of lines 6 x 6 went from 576 poles to
  36. Networks with a rational curve are as before. Networks of independent splines that were refused as too complex
  may now build: 8 x 8 splines through 29 points each are 242 x 238 poles instead of about 2.5 million. A `Timeout` is
  now heard inside the fold proof's preparation too (kernel decision 95902), so such a network's limit is no longer
  overrun by seconds.
