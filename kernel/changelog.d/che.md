### Fixed: a chamfer cut past the end of its edge into the wall the edge ends at (lane CHE)

- **Fixed: `Chamfer` of an edge that ends at an upright standing on the part could cut on into the upright, valid and
  without a word** (decision 87801). It happened where the edge runs away from the upright at a slope, or the upright's
  front leans out over it: OCCT carries the chamfer on through the faces round the edge's end. The chamfer now stops in
  the plane of the upright's side (or on its surface, where it is curved). The same holds for a concave edge, whose fill
  ran on past the wall it ends at. All sizes: one length, two lengths, a length and an angle.
- **Upgrade note: chamfers whose edge ends at a wall can come out smaller.** A slab with its corners cut at 45 degrees
  under an upright: 32607.95 before, 32608.370 now. In the worst case measured the chamfer took 9.255 where 4.023 is
  right. Edges that end square to a wall with a level edge are the same to the last bit, and so is every chamfer that
  doesn't end at a wall.
- **Between two walls, one on each face, the chamfer stops at the facing one**, which the edge runs into most squarely,
  whatever the chamfer's lengths. There is no setting for it. Where it runs into both as squarely, it runs on to the one the cut
  meets, as in 0.13.1.
- **Some that were refused now build:** 11 of 206 refused single edges in 80 random bodies. None that built is refused.
- **New warning, `fillet.past-edge-end`** (`FilletDiagnostics.PastEdgeEnd`; decision 87802): the chamfer still runs on past a
  wall its edge ends at, where Kerf can't stop it yet, as at a wall that reaches less far down beside the edge than the
  chamfer does (7 for 4). It was silent. It looks only at edges that end at a wall.
- **Fixed: a chamfer at a post with sides narrower than the chamfer is wide was cut short at the first side's plane, with
  nothing said** (decision 87808): a hexagonal post flush with a slab's front, radius 4, chamfer 3: 56.18 for 61.60. The chamfer
  goes on to the post's next side, as in 0.13.1, and at a hollow of that shape no longer has a false `fillet.past-edge-end`.
  Two lengths or an angle there, which 0.13.1 refuses and which came out short, are refused again. So does one at a post over
  the slab's end, on to that end: 117.00 for 120.84.
- **`fillet.past-edge-end` is also given where the chamfer is wider than the whole post**: it stops in the plane of the post's
  first side, carried on past the post, unless that side is square to the edge, or ends the chamfer on one of its two faces (decision 87808). It was silent.
- **Fillets are not changed**, nor `Kerf.Engine`'s own chamfer builder, which stays as OCCT's.
- **Known misses, not new, and silent:** a nook, a wall on each face of the edge square to it (3.972 for 4), and a round upright
  that overhangs the slab with its underside level with the edge's end (4.791 for 4.349), and an edge that turns inwards from
  the slab's front below a leaning upright (1.920 for 1.885). Half the rim of a cylinder that
  ends at two walls is still refused.
- **Fixed: a small chamfer at a round boss's foot could run on past the foot's end, along a step that begins there, with
  no warning** (decision 87804). It now ends at the boss's end where the boss is flush with the bar's, and warns
  (`fillet.past-edge-end`) where it can't be ended there. The same edge in a pocket of that shape, cut past its end
  at every size, warns too. The same check, and so the same warning, holds for fillets.
- **Fixed: a chamfer or fillet at the foot of a boss that stands on a floor and hangs over its end could run on past the
  foot's end over a step, with no warning**, where the boss's underside is level with the floor (decision 87806). It warns now.
- **Fixed: a fillet at the foot of a boss flush with a bar's end, by a step that begins there, ran on over the step**, with a
  warning (decision 87809); 0.13.1 was right. It ends where the boss does again. A chamfer of such a foot is made faster too.
- **A chamfer at a post with rounded corners is made as at one with sharp corners** (decision 87810). Where the post's side leans over the edge by less than 45
  degrees, the new rule for narrow faces refused it with `fillet.too-large`; 0.13.1 built it right.
- **`fillet.past-edge-end` is no longer given where a blend ends at one face after another at its edge's end, each line of it at just one** (decision 87811), as
  at an edge that ends at a short side with a steeper one behind it. The blends are as they were.
- **New warning: a fillet or chamfer whose end cuts into the part says so** (`fillet.past-edge-end`, decision 87807), as at the
  foot of a round boss that comes to a leaning side at a tangent. The shape is as before, and is wrong at that end.
- **New warning: a fillet at the foot of a round boss flush with a bar's end says so where it runs on over a step beside it** (`fillet.past-edge-end`, decision 87812), where
  the step's side turns away from the foot. The shape is as before, and has too much at that end.
