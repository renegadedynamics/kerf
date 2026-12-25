### Fixed: sweeps got worse with a finer tolerance (lane SFT)

- **Fixed: a sweep along a long or wavy path could come out worse the finer its tolerance** (GitHub issue 181; decision
  83001). The swept surface was allowed 100 spans, cut from the start of the path on, and where they ran out the rest of
  the path was one span, up to 0.26 off for a rail of radius 1.2. It is now given as many as it needs (up to 1,600, or
  sixteen to each span of the path), the worst first, so a finer tolerance no longer misses by more
  than a looser one, except where the path's frame jumps: no number of spans follows a jump, and nothing changes there. Sweeps that met their tolerance are unchanged, to the last bit.
- **Fixed: an edge along an offset surface could come out loose where the surface has many spans** (decision 83003), up to
  0.27 for the seam of an offset sweep. Where 30 segments miss its tolerance it is made again with up to 480. Edges that met
  their tolerance are unchanged, to the last bit.
- A thickened spline face whose edges were loose may now be refused where 0.13.0 gave it with `offset.unverified` and a wrong shape
  (one of 59 tried), and a few such refusals take longer; they can be cancelled.
