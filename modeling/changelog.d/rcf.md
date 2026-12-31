### Fixed: rounds and chamfers beside a boss as wide as the bar it stands on (lane RCF)

- **Fixed: edges that end where a face runs smoothly into a round wall now build** (kernel decisions 88701 to 88705). On a bar
  with a round boss as wide as the bar, the bar's top edges, the boss's foot, and the two together were refused, or in
  a few cases built wrong. Now each builds, as a round or a chamfer, and is right against a volume worked out by slices
  (640 of 670 bars and sizes tried, none wrong; 30 are refused, where the boss's seam splits its foot close to the
  bar's side). A boss in the middle of the bar builds too, at one side of its
  foot or both, at its top edges, or at one side's top edges and foot together. All of its level edges at once are refused.
- **Rounds on a top edge and on the foot asked for together** give what they give one after the other, the convex edge
  first, with one radius or a radius each. **Results change:** both top edges and the foot rounded together built valid and wrong (on a bar 40 x 16 x 10,
  9404.378 for 9403.289 at radius 1 and 9139.193 for 9086.539 at 5).
- **Results change: some rounds and chamfers that built wrong there are refused** (`fillet.tangent-end`):
  a convex and a concave edge that end together on a leaning side, beside a bore, or where a boss in the middle of a bar touches the
  bar's sides (all level edges chamfered 2 there gave 14544.537 for 14506.828, without a warning; kernel decision 88710).
- **Where another boss, a rib or a groove is nearer the boss's foot than the radius** the foot is built if it can be shown right and
  refused otherwise (`fillet.off-round`, kernel decision 88709).
- **Chamfers of a convex and a concave edge that end together there are refused** (`fillet.tangent-end`), and where
  chamfering the convex edge first builds, the message says so: the two orders give different solids.

### Fixed: the foot of a square boss, and a top edge that runs on along a foot's round (lane RCF, round 2)

- **Fixed: the foot of a boss with sharp uprights is rounded all the way round** (issue 211; kernel decision 88707). Two foot edges that meet at a
  sharp upright were refused at every radius. Now the round turns about the upright, a part of a ring, as the ball does: a 30 x 20 boss on a
  plate gains 21.761369 at radius 1, which is the figure by hand. For walls square to the face they stand on and one radius, whatever the
  outline, and for all of the edges or some (174 tried, all right).
- **Where walls lean or the radii differ it is still refused, and the message now names the corner and says what Kerf can build there** (kernel decision 88708).
- **Fixed: a top edge that ends on the round at a boss's foot now builds where the body came from a file or was cleaned** (kernel decision 88706).
  The same body as first built was already right.
- **Results change: a fillet or chamfer that runs into a face with no edge near is refused** (`fillet.self-intersecting`, kernel decision 88711). A
  rod passing just over the flat at a boss's foot was run into, valid and without a warning: a chamfer of 2 on a wide plate added 108.909 for
  106.767.
- **Fixed: a boss's foot and the edge of its plate rounded together, nearer than the two rounds reach** (kernel decision 88712). The two were built as if
  each were alone: at radius 5, 6 apart, 140.759 was added for 91.104, valid and without a warning. **Results change:** a convex and a
  concave edge whose blends overlap on a face are now rounded one kind after the other, the convex first, or refused (`fillet.off-round`).
  Chamfers there are refused. Rounded one kind after the other in the same way: a convex edge whose round runs over a hole, asked for with any concave
  edge (part of the hole's mouth was closed over), and two edges on flats that meet at a few degrees.
- **Results change: a fillet or chamfer that swallows a rod running along inside it is refused** (`fillet.self-intersecting`, kernel decision 88711). The rod
  was counted twice.
- **Fixed: two radii at the corner of a block whose walls are split into several faces** (kernel decision 88713). Both edges got the first radius:
  1 and 2 on a block of 40 took off 17.07 for 42.67, valid and without a warning. Where nothing else builds it, it is refused.

### Fixed: rounds that go past a face's end, at rounded openings, and at a boss that touches its block's side (lane RCF)

- **Fillets past the end of a face beside the edge now build in more cases**, with the warning `fillet.past-face-end`, as single straight
  edges already did: past both faces beside an edge, on the rim of a hole or an arc through a plate thinner than the radius, on
  a whole outline that passes a notch, and on lofted walls (kernel decision 88714). They were refused as too large. The part's other
  features mustn't be in the way: then it is still refused. A radius equal to a rib's or a wall's thickness builds too, without a
  warning; from just over it to about 0.05% over is refused on a rib. **Results change:** a round past
  both faces beside its edge at one place was refused as too large in 0.13.1 (a cube of 10 by 11) and is now built, with the warning saying BOTH and carrying what fits,
  unless less than a hundredth of the narrower face would be left across the corner. `OffsetFaces` puts such a round back the same way (kernel decision 88714). Chamfers and `FindMaximumFilletRadius` are as they were.
  In 0.15.0 the default will change: the face's far edge will stay where it is, and today's way will be an option.
- **Inside edges of a pocket in a block with rounded edges now build** where the pocket's corner ends at the rounding: flush with the
  opening (kernel decision 88715).
- **The foot of a boss that just touches the side of the block it stands on builds** whichever way the boss's seam is turned, as a fillet
  or a chamfer, flush with the side (kernel decision 88716). Where it touches a wall that stands on the same flat it is refused, as before.
- **Fixed: faces and edges you have split stay split, with their tags**, where a fillet or chamfer adds material at a foot or a limit
  (kernel decision 88717). Two tagged faces on one plane could become one with both tags, away from the edges rounded.
- **Fixed: an edge given twice to `Fillet` is warned of** as when given once (kernel decision 88717).
- **Results change: a fillet at the foot of a round boss with a wall nearer than its radius is refused** (`fillet.off-round`, kernel decision 88718). It was
  7% too small beside one wall, 13% between two, valid and without a warning: 69.996 for 75.569 at radius 3, half a unit from the wall.

### Fixed: the root of a twisted blade, and failures without a reason (lane RCF)

- **Fixed: fillets along the root of a loft whose strips meet at a corner that hardly turns build again** (GitHub issue 275, kernel decision 195901).
  They built in 0.13.1 and were refused in the previews of 0.14.0. The corner is filled with a patch that is held to the rolling ball, and the
  result has the warning `fillet.corner-patched` with how far off it is: about 0.0001 of the radius on the blade reported.
- **Fixed: a fillet or chamfer that fails at a corner says which corner and why** (kernel decision 195902). The message could be
  "on 0 of 8 edges (error: )", or name a seam that had nothing to do with it.
- **Results change: a fillet whose corner of three edges can't be made exactly builds where its patch is within a tenth of the radius**
  (kernel decision 95903), with the warning `fillet.corner-patched` saying how far off it is, as corners of four edges or more did. It was refused past a
  twentieth. The root of a lofted post on a slab tilted by 15 degrees now builds, as in 0.13.1, which said nothing. Where anything exact can be
  built, it still is. Such a patch can fold slightly near its tip, as in 0.13.1; the warning says so.
  A refusal for such a corner no longer advises a smaller radius where that can't help.
- **Fixed: a round's end that nothing closes is refused with its place** (kernel decision 95904). It was `engine.program-error`, "the operation failed".
