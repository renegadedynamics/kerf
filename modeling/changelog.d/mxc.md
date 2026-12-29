### Fixed: a corner where only an outside edge and an inside edge are blended is the right shape, or said not to be (lane MXC)

- **Where an outside and an inside edge end at one corner and another edge there is left sharp, the inside edge is blended over
  the outside one** (kernel decision 95102), for fillets and chamfers, as the same two calls make it. The corner was filled with a smooth patch
  that wasn't the exact shape, and nothing said so: a bracket's inner corner and one front edge rounded 2 took 7.929, and now take
  8.207. **Results change** at such corners, and some calls that failed there now build. A call with several such corners can take up to
  twice as long.
- **New warning where such a corner is still a patch** (`fillet.corner-patched`, now of chamfers too; kernel decision 95101): where the
  blend would run on along an edge that wasn't asked for, as from a boss's upright and one side of its foot to the other side, where
  a radius varies, or where the two steps can't be built. The message names the corner and says how to have the exact one.
- **A concave edge's round rolled over convex edges' no longer rounds an edge nobody asked for** (kernel decision 95104). Where a convex
  and a concave edge anywhere in the call came so near that their rounds overlap, a boss's upright and one side of its foot also
  rounded the foot's other side, silently.
