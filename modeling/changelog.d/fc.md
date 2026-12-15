- **`PositionAt` on a stiff spline takes milliseconds, not up to a second** (decision 90341). On the surface lofted onto
  a rational face of weight 1e-3, a point by position took up to 0.9 s, and sampling an edge 2001 times took minutes. A
  call now takes about 15 ms and lands within 1e-11 of the length of the true point (4e-10 before). Ordinary curves give
  the same answers as before, bit for bit.
- **`DistanceTo(point)` on a B-spline of many poles is 18 times quicker** (decision 90342). The curve's or face's pole
  bounds are made once per shape, not at every call: 2.3 ms a call against 42 ms on a 1,000-pole curve, with the same
  answers.
