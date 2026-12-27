### Fixed: rounds and chamfers beside a boss as wide as the bar it stands on (lane RCF)

- **Fixed: edges that end where a face runs smoothly into a round wall now build** (kernel decisions 88701 to 88705). On a bar
  with a round boss as wide as the bar, the bar's top edges, the boss's foot, and the two together were refused, or in
  a few cases built wrong. Now each builds, as a round or a chamfer, and is right against a volume worked out by slices
  (640 of 670 bars and sizes tried, none wrong; 30 are refused, where the boss's seam splits its foot close to the
  bar's side). A boss in the middle of the bar builds too.
- **Rounds on a top edge and on the foot asked for together** give what they give one after the other, the convex edge
  first. **Results change:** both top edges and the foot rounded together built valid and wrong (on a bar 40 x 16 x 10,
  9404.378 for 9403.289 at radius 1 and 9139.193 for 9086.539 at 5).
- **Results change: some rounds and chamfers that built wrong there are refused** (`fillet.tangent-end`, or
  `fillet.failed` where nothing was built): a convex and a concave edge that end together on a leaning side, or beside
  a bore.
- **Chamfers of a convex and a concave edge that end together there are refused** (`fillet.tangent-end`), and the
  message says to chamfer the convex edge first: the two orders give different solids.
