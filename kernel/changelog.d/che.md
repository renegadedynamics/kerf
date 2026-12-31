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
  whatever the chamfer's lengths. There is no setting for it.
- **Some that were refused now build:** 11 of 206 refused single edges in 80 random bodies. None that built is refused.
- **New warning, `fillet.past-edge-end`** (`FilletDiagnostics.PastEdgeEnd`; decision 87802): the chamfer still runs on past a
  wall its edge ends at, where Kerf can't stop it yet, as at a wall that reaches less far down beside the edge than the
  chamfer does (7 for 4). It was silent. It looks only at edges that end at a wall.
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
- **New warning: a fillet or chamfer whose end cuts into the part says so** (`fillet.past-edge-end`, decision 87807), as at the
  foot of a round boss that comes to a leaning side at a tangent. The shape is as before, and is wrong at that end.
- **Fixed: a fillet at the foot of a boss flush with a bar's end ran on over a step with no warning**, where the step's side turns
  away from the foot's end (decision 87810). It warns now.
