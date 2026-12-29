### Fixed: a bent sheet was thickened in pieces (lane THK)

- **Fixed: `Thicken` joins faces that meet at bends** (kernel decision 88801). Each face was thickened by itself, so outside a bend a
  wedge was missing and the solids only touched: two 20 x 30 flats bent by 5° and thickened 1 outwards gave two solids of
  1200.00, not one of 1201.31. The faces of a sheet are now thickened as one, mitred at its bends and at corners where three or more
  faces meet.
- **Fixed: the ends of the slabs stuck out inside some corners, with nothing said:** where a bend isn't square to the sheet's edges, as on
  a pyramid's sides or a hip roof, or where curved faces meet (a dome and its floor).
- **Faces that lie edge to edge at a corner without sharing the edge are joined too** (88804). They need no `Sew` first.
- **Fixed: with `BothDirections`, faces whose normals disagree are joined** (88808). One way, they go to opposite sides of the sheet, and
  `modeling.thicken-corner-not-joined` now says so, of faces that share the edge and of those that only touch along it.
- **New warning, `modeling.thicken-corner-rounded`** (88803): where a mitre can't be built the bend is round outside.
- **`modeling.thicken-corner-not-joined` is now rare.** It says that a wedge is missing, where, and why the sheet couldn't be joined.
- **Upgrade note: results change** for faces thickened together that meet at a corner: one solid where there were several, and larger by
  the wedges. A single face, a smooth sheet and an inward bend that was right give what they did. If you filled the wedges
  yourself, stop: they are there. To keep a slab for each face, thicken the faces one at a time.
