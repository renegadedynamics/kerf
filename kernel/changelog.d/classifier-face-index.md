- Each point classified in a solid no longer clears a flag on every face's intersector first (decision kidx-1): each
  intersection now clears its own. The same states, by the same route, on 35,319 points of 93 solids. The offset check
  (`OffsetReach`) changes answer where a line it tried lay in a planar face's plane: a later line crossing that face is
  now judged there, where it went unjudged, so an offset it couldn't judge can now be found wrong.
- A point is classified in a solid of many faces by asking only the faces its line can reach, from trees of their boxes
  (decision kidx-2): the same states, by the same route, as asking them all. A Boolean check finds the result's planes
  parallel to an input's face from cells of their normals instead of a scan of them all (decision kidx-3). A checked cut of
  a polyhedral sphere of 100,000 faces took 345 s and now takes about 22 s, and of 20,000 faces 14.5 s and now 5.5 s,
  with the same results; a point classified in it, 35 ms and now under 1 ms in the median.
