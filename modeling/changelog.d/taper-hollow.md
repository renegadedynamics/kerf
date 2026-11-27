- **A tapered extrusion is shelled exactly, with no 3D offset** (kernel decisions 3221 to 3223). `Operations.Offset`
  with `Openings` and `Operations.Hollow` (and `Hollow` on a shape) recognise a solid that is a taper along its profile's
  normal, from its geometry alone, wherever it has been moved: two parallel planar caps, every other face a side of the
  one slope, and the taper rebuilt from its near cap lying on its faces within 1e-7 mm, face for face. Its shell's other
  side is the taper's own sides moved by the thickness, which are the taper itself carried on past its ends and moved
  along the extrusion by t / sin α, so the walls are built exactly as the taper's sides are (planes and cones exactly, a
  free-form side ruled to its offset within 1e-7 mm), the floor and roof are planes, and nothing is fitted that the taper
  doesn't fit. Both joins inwards, and the intersection join outwards; the caps may be left open, one or both. The arc
  join rounds a corner concave for the solid with a cylinder of the shell's thickness about the taper's corner edge (the
  exact offset of that edge), where two lines meet there. **Behaviour changes:** decision 3214's two exceptions now
  build: the Bézier arch (0, 0), (10, 20), (30, 20), (40, 0) tapered 20° over 4 and shelled inwards with the
  intersection join (`modeling.offset-failed` before), and the line meeting an arc at 1e-3 rad shelled 0.5 inwards at
  ±5° with either join (`result.invalid` before at 5° with the arc join and at −5° with both), each holding its
  hand-worked volume within 1e-9; the intersection join at 5°, which the kernel built, held 180.59408 where the shell
  holds 180.59661. A solid that is a taper made otherwise is recognised too: the loft of two circles in build123d's
  `test_offset_failure` (a cone's frustum), whose shell the kernel failed and the ported test expected to fail, is
  shelled, within 1e-6 of the exact frustum less its inside. Any other solid, a taper slanted, a side face left open,
  an outward shell with the arc join, or a concave corner the arc join would round about a curved edge, is shelled by
  the kernel's offset as before. **Cost:** more bytes than the kernel's shell (1.6 to 11 times, decision 3224), and
  from a twentieth of the time on free-form sides to some tens of milliseconds more on planar ones.
- **A shell whose other side would cross itself is refused as the taper is**: `modeling.taper-changes-shape` or
  `modeling.taper-corner-unmet`, its words the shell's, with the most thickness that keeps its shape as its
  `DiagnosticValue.Limit` (a hole whose wall, moved by the thickness, meets the outline's is such a change). A shell too
  thick for the taper (its floor and roof meeting, or its walls filling it) fails with the kernel's `offset.too-large`,
  its `bound` the thickness no shell reaches where that is known.
- **A taper whose hole meets its outer outline, or another hole, part way along is warned** (kernel decision 3217,
  amended). It is built as before, as the outer outline's taper less the holes', and now carries the warning
  `modeling.taper-changes-shape` (a warning, not an error), its `bound` the length at which they meet and its words which
  hole meets what. **Behaviour changes:** such a taper was silent; Liberation Sans's O and D taper about 12% and 6% more
  bytes, as their holes' sides are intersected with their outlines'.
- **Every shell the kernel's 3D offset makes is checked** (kernel decision 3225): `Operations.Hollow`, `Hollow` and
  `Operations.Offset` with `Openings` refuse a shell that comes out in more pieces than its input, or whose new faces
  stray from the thickness by more than the tolerance at points inside them (measured by Kerf's proved distances), with
  `modeling.offset-failed` and the values `largest` and `thickness`. The check samples, so a shell it passes isn't proved
  right. **Behaviour changes:** shells the kernel built wrong are now refused: of the 109 kernel-built shells of the K3f sweep, Liberation Sans's h with the arc join (two solids). **Cost:** an ordinary shell
  allocates more: a box 4.8 → 7.4 MB, a filleted box 17 → 44 MB, a cylinder 1.0 → 3.3 MB. With the intersection join a
  point by a corner counts only nearer than the thickness, as the faces' offsets carried on to meet lie further.
- **A tapered extrusion's exact shell keeps its record** (kernel decision 3221, amended): `Select.New` gives the inside's
  walls and floor, `FacesMadeBy` the taper's kept walls and caps; the rim is the opening's own inwards and the shell's
  outwards. `Operations.Hollow` keeps one too where its shell is exact. A taper so slight that its shell would carry it on
  past ten thousand times its size is shelled by the kernel's offset, as a prism.
