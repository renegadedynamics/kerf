### Faster: distances, sections, projections and measures of curved faces, with the same answers (lane SPD)

- **Fixed: a distance to a wall that a round hole crosses took seconds and couldn't be proved** (issue 229; decision
  84205). A pin in a bore with a small hole across it: 5.4 to 9.9 s, now 0.09 to 0.26 s, and the warning `measurement.distance-unproven`, which
  said the distance could be as low as 0, is gone. **Results change:** the distance and its solutions are the same to the
  bit; its uncertainty is smaller (3.0e-4 to 7.3e-5 and 8.7e-5 for two pins 0.3 from their bores, 2.0e-4 to 5.3e-7 for one
  0.2 from it). This holds for two cylinders whose axes cross and whose distance wasn't proved before,
  but for axes within 1e-4 of parallel and faces that wind more than one turn; one that was
  proved is as it was. A few such pairs stay unproved, where a hole's rim is a spline.
- **Faster, the same results to the bit:**
  - `Distance` from a cylinder or torus that other faces pierce (issue 153; decision 84201): 4.9 s, now 0.05 s.
  - A curve's or line's points projected onto a B-spline or Bézier surface, one after another (issue 168; decision
    84202), and lines crossed with one shape, one after another (issue 169; decision 84203). The last few surfaces' and
    shapes' tools are kept between calls, at most 8 of each and 32 MiB, and only for shapes that can't change.
  - Points of surfaces of degree 15 and up, or of degree 6 and up with widely spread weights (issue 196; decision 84207):
    about half the time at degree 25.
  - Their area and volume, which run along one parameter with the other fixed (issue 196; decision 84208): a sixth of the
    time a point there at degree 25.
