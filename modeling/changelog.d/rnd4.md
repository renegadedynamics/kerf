### Changed: a loft's fold proof is rigorous at its tips, caps and creases; a proved overshoot says Proved (lane RND4)

- **A loft's fold proof bounds its own rounding rigorously at its point ends, its caps and its creases** (decision
  99001), as it did for its faces' normals: every direction, distance and plane test reads a bound on its rounding, and
  0.12.1's tests stay as floors. **The cap's box is now an enclosure:** it was the section sampled 33 times a piece with
  5 % room, so a patch crossing the cap through a narrow tooth of the section between samples could have been passed
  over (no such loft is known).
- **`LoftReport.Overshoot.Largest` is `FigureBasis.Proved` where every cell of the loft is proved to keep within its
  sections** (decision 99004), its value the proof's bound, not 0 `Measured`: its tolerance τ = 1e-12·max(1, size) (absolute below a size
  of 1) and its rounding, over the largest section's size. So it runs from a few 1e-12 up to about 1e-9 for small or
  far-out parts: measured 7.6e-12 to 1.2e-11 at scale 1, 1.0e-10 to 2.9e-10 at scale 1e-3, and 1e-9 to 2e-9 at scale
  1e-3 1e3 from the origin; exactly 0 for spans of degree 1.
