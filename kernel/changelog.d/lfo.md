### Fixed: face moves and drafts refused where the solid gains or loses a face, edge or corner (lane LFO)

- **Fixed: `OffsetFaces` refused a face moved past a notch or a hole beside it**, a face that touches another in its plane at one
  corner, one piece of a split face, and a top beside a boss that hangs over a splined side (decision 88301). What the face passes
  through is now added or taken away. A move that would leave a pit, a fin or a ledge standing on its own is refused (decision 88309). What these
  ways may do is limited by counted work, the same on any machine, and a refusal says so where that stopped it (decision 88307).
- **Fixed: `Draft` failed where the drafted face goes past where its neighbours meet**, past a hole near its rim, or in under what
  stands on its rim (decision 88302). Where neither way makes it, the error says what stopped each.
- **Fixed: `Draft` gave a solid that passed through itself, and nothing said**, where a face is drafted in through a hole that isn't
  beside it. It's now made right, or refused with the faces that meet (decision 88302).
- **Fixed: `OffsetFaces` could lose the last nick of a hole or notch a round side moves in past** (decision 88301).
- **`Draft` of a compound is refused where a solid of it would pass through itself, and of a shell warns `feature.unverified`** where it
  may (decision 88305). `Draft` gives the same warning where it can't settle whether a solid it made passes through itself (decision 88302).
- **Fixed: `OffsetFaces` and `Draft` could leave part of a slot's or groove's floor standing out of the moved wall**, or a pit in a wall
  moved out across a rib's top, where the floor slopes, is stepped or bulges and comes out at a face beside the wall. The solid was
  valid and nothing was said. It's now made right, or refused (decision 88309).
- **What a moved or drafted face does to what it passes follows one rule** (decision 88309), and every result is held to it before
  it is given. What the picked faces don't reach isn't changed: a post on a tray's floor stays when the rim is lowered past its top,
  and a pin between feet when the feet are shortened. A slot or notch closed in by the faces beside them goes where they pass its
  floor; a boss that stands out of a moved wall stays, and is never cut off flush with it. Where what they reach could go as well as
  stay, the call fails and the error says both readings: a post in a pocket that the move does away with, or a bar on the top that
  would be left hanging over a wall moved in. `Draft` still leaves a pad on the top hanging over a wall drafted in under it (decision 88302).
- **New warning `offset.left-hanging`** (`OffsetDiagnostics.LeftHanging`; from `Draft`; decision 88302, amended; the name is provisional).
  A face drafted in past a step or pad beside it that wasn't picked leaves it hanging out past the face, as before, and now says
  so: it could as well have been cut along the face. It names the face left hanging and gives a place. Pick the step's or pad's faces
  too and it leans with the face; draft less far and the face stays clear of it.
- **New warning `offset.face-gone`** (`OffsetDiagnostics.FaceGone`; from `Draft`; decision 88302, amended; the name is provisional).
  Where the faces beside a drafted face now run over the whole of it, the shape is given and it is said that the face has no part left,
  naming it and a place where it was: a shaft's taper drafted straighter than a neck in it, for one. 0.13.1 refused these.
- **A cone isn't drafted about a neutral plane beyond its apex** (decision 88302, amended): where the plane meets the cone of a face
  only on the far side of the apex from the face, there is no circle to turn it about, and `Draft` fails with
  `feature.draft-face-failed`, naming the face and saying to take a plane on the face's own side of the apex. A cone was made there
  that no reading of the draft gives; 0.13.1 refused these.
- **`Draft` refuses a round side that comes to a point before its end** (decision 88302, amended by review 6): a pin 2 in radius and 20
  high drafted 20 degrees about its foot came as two cones touching at a point, 446 of volume for 23, valid and with nothing said, in
  0.13.1 too. `feature.draft-face-failed` now says so; a smaller angle, or a neutral plane nearer the end, may build.
- **A refused `OffsetFaces` says what the move would do** where a solid could be made and wasn't what the rule gives, in place of how
  one way of making it failed.
- **New warnings on a right result, `offset.through-wall` and `offset.cut-level`** (`OffsetDiagnostics.ThroughWall`, `CutLevel`; from
  `OffsetFaces` and `Draft`; decision 88309). The first where a face moved or drafted inwards goes right through the wall it is a side
  of, so that the pocket or bore behind is open; it names the face. The second where the faces go past the top of something that
  wasn't picked and is joined to the walls beside them (a rib across a tray, the rim lowered past its top; a step of a pocket's
  floor): it is cut level with them, could as well have been left standing, and the warning names the faces lost. A post that stands
  free stays, as before. The base refused all of these.
- **`OffsetFaces` and `Draft` refuse a result that leaves a strip of a picked face where it was** (decision 88309): in front of a post
  that stands on the face's edge, a fin of the old top was left with nothing said. A round log in a wall's top edge is no longer
  made longer by a draft of the wall.
- **Known: three kinds of move that were made before this change are refused** by the rule's judge (decision 88309), each with an error and none with
  a wrong solid: a wall thickened beside a gusset that a hole breaks; a cone's or a leaning block's top moved up past the end of a
  round post at its rim; and a shaft's land or a clevis base's top moved past a keyway, groove and bore together. To be mended in 0.15.0.
- **`OffsetFaces` and `Draft` refuse to fill a hollow that isn't in front of the moved faces** (decision 88309): a base raised past the
  lowest point of a pin hole through the lugs or the post that stand on it, by however little, or past a hollow in the underside of
  something that hangs over it. Such moves were refused before this change too.
- **`OffsetFaces` and `Draft` refuse a result in which a piece the moved faces add was left out, or a groove's wall cut into the new
  face** (decision 88309): where grooves in a side, or ring grooves round a bar or in a bore, cross in what the faces pass through, so
  that a bar or ring between them comes loose. A draft or move that leaves the part in two solids was refused before this change too.
- **`OffsetFaces` and `Draft` refuse to leave behind what a rib or boss fills of a hole that breaks out through the side it stands on**
  (decision 88309): the rib's side moved in part of the way across the hole would leave the rest of the filling there, closed by a wall
  the part never had. 0.13.1 refused these too.
- **They also refuse to leave part of a round hollow or a flat-sided pocket filled where a rib or boss over it is moved in** (decision 88309): a
  slab with two balls' hollows, r 3.1 and 3.4, under a rib came as 31,928.5 for 31,890.6, valid and with nothing said. 0.13.1 refused these too.
- **`OffsetFaces` refuses to move a ball's side out past the flat face it stands on** (decision 88309), and keyways along a round side that
  cross in what the side adds are refused as grooves are.
- **`OffsetFaces` and `Draft` warn with `offset.unverified` where a wall beside the moved face is neither flat nor round** and a narrow strip
  of the face lies beside it (decision 88309): whether a piece of what the face adds was cut off couldn't be told there. 0.13.1 gave
  such parts with nothing said, and they are the same parts.
- **Known: a groove round a bar that narrows outwards closes to a void inside the part** when the side is moved out past where its walls
  meet (decision 88309). The volume is right, and nothing is said.
- **`OffsetFaces` and `Draft` refuse a side moved or drafted out past where a slot with round walls comes into the slot beside it** (decision 88309),
  as past keyways that cross only towards the wide end of a drafted bar. Where neither this nor turning back happens before the
  new side, more of them are made than in 0.13.1.
- **Neither lets what it adds come out past a flat face beside the moved ones that the whole part lies behind** (decision 88309): a side
  with a bent slot in it could come out below the block's bottom. It is refused, and the error gives a place.
- **Where the openings of two cuts overlap in the face that is moved or drafted, the solid has one opening there**, and it is that
  opening's outline that is carried on (decision 88309): a slanted hole that breaks into a slot stops at the slot's far wall and doesn't
  come out beyond it.
- **Both refuse a side moved in behind a round bar along it** where another face cuts the bar's side off before it comes round to the wall
  (decision 88309): a foot of what the face passes would stay under the bar.
- **A shaft with a five-sided pocket in its side is drafted wider and moved out again** (decision 88309): it was refused, where 0.13.1 makes it.
- **`OffsetFaces` and `Draft` refuse a side with a pocket that opens into a groove or another pocket beside it, where one comes out past the
  other's far wall in what the side adds** (decision 88309): the pocket was ended at the groove and the part past it filled, or a wedge past
  its own wall was cut out there, and nothing was said. 0.13.1 refused most of these. To be made right in 0.15.0.
- **A bore or shaft with a box-shaped pocket that leans along its axis is moved and drafted again** (decision 88309): it was refused, where 0.13.1 makes it.
