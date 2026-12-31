### Fixed: a chamfer cut past the end of its edge into the wall the edge ends at (lane CHE)

- **Fixed: `Chamfer` stops at its picked edge's end** (kernel decision 87801). Where the edge ran out from an upright at a
  slope, or the upright leaned out over it, the chamfer went on into the upright, valid and without a warning; a concave
  edge's fill ran on in the same way. It now ends in the plane of the upright's side.
  Between two walls it stops at the one the edge runs into most squarely, and between two as square to it, at the one the cut meets.
- **New warning, `fillet.past-edge-end`:** where the chamfer still runs on past a wall its edge ends at, `Chamfer` says so.
- **A chamfer wider than the side of the post its edge ends at goes on to the post's next side** (kernel decision 87808), as in
  0.13.1, or to the end of the face where the post stands over it. Where it is wider than the whole post it stops in the plane of the first side, and `fillet.past-edge-end` says so.
- **Upgrade note: chamfers whose edge ends at a wall can come out smaller** (a slab with cut corners under an upright:
  32607.95 before, 32608.370 now). Chamfers that don't end at a wall are the same, and some that were refused now build.
  Fillets are not changed.
- **Fixed: a small chamfer at a round boss's foot could run on past the foot's end, along a step that begins there, with
  no warning** (decision 87804). It now ends at the boss's end where the boss is flush with the bar's, and warns
  (`fillet.past-edge-end`) where it can't be ended there. The same edge in a pocket of that shape, cut past its end
  at every size, warns too. The same check, and so the same warning, holds for fillets.
- **Fixed: a chamfer or fillet at the foot of a boss that stands on a floor and hangs over its end could run on past the
  foot's end over a step, with no warning**, where the boss's underside is level with the floor (decision 87806). It warns now.
- **Fixed: a fillet at the foot of a boss flush with a bar's end, by a step that begins there, ran on over the step**, with a
  warning (decision 87809); 0.13.1 was right. It ends where the boss does again. A chamfer of such a foot is made faster too.
- **A chamfer at a post with rounded corners is made as at one with sharp corners** (kernel decision 87810). Where the post's side leans over the edge by less than 45
  degrees, the new rule for narrow faces refused it with `fillet.too-large`; 0.13.1 built it right.
- **`fillet.past-edge-end` is no longer given where a blend ends at one face after another at its edge's end, each line of it at just one** (kernel decision 87811), as
  at an edge that ends at a short side with a steeper one behind it. The blends are as they were.
- **New warning: a fillet or chamfer whose end cuts into the part says so** (`fillet.past-edge-end`, decision 87807), as at the
  foot of a round boss that comes to a leaning side at a tangent. The shape is as before, and is wrong at that end.
- **New warning: a fillet at the foot of a round boss flush with a bar's end says so where it runs on over a step beside it** (`fillet.past-edge-end`, kernel decision 87812), where
  the step's side turns away from the foot. The shape is as before, and has too much at that end.
