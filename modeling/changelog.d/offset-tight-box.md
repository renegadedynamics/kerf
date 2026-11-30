- **`Offset` and `Hollow` shell a solid turned from a spline, where they refused it** (kernel decision 12101).
  build123d's tea cup's bowl (a revolved spline, open at its planar top and bottom) shelled 3 inwards failed with
  `result.invalid`, "the thick solid is wrong: it reaches 63.51 past its input's box and more", though the kernel's shell
  was right: the size check read the inner wall's loose box, which reaches twice its radius out on one side. It builds
  now, its volume within 2.4e-8 of Pappus on the wall's section worked out apart from Kerf (the kernel fits the arc
  join's torus as a B-spline, 2e-6 off), and the whole tea cup (its base, every edge rounded and the swept handle) builds
  as one valid solid. Other revolved spline bowls shelled open at the top or at both ends build too; two too thick for
  their bowls are still refused.
