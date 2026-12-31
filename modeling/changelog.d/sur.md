### New: faces split by curves or shapes, a sheet extended, a face untrimmed (lane SUR)

- **New: `SplitFaces(part, faces, by)`**, and the same for a sheet: divides the faces given, and nothing else, by curves
  lying on them or by the faces of another shape where they meet as they stand (they aren't extended). The volume and
  the shape stay, and every piece keeps its face's tags. A curve that ends inside a face, joins its outline to a hole,
  or passes over it without lying on it is refused (`modeling.not-split`), never left out. A given face left whole while
  another is divided has the warning `modeling.face-not-split`.
- **New: `ExtendSheet(sheet, edge, distance)`** moves a free edge of a sheet out along its face's own surface: a straight
  edge of a plane, an edge round the axis of a cylinder, cone, sphere, torus or revolved surface, one along a cylinder,
  and an end or a side of a surface extruded square to its section. Any other edge is refused
  (`construction.extend-failed`), as is a distance past the end of the surface, with the most there is as `limit`, and
  one that would make the sheet meet itself.
- **New: `UntrimFace(sheet, face)`** fills a face's holes along its own surface, all of them or those with an edge given,
  and `UntrimFace(face)` does so on a copy of a face, a solid's as well. Refused (`construction.untrim-failed`) where
  there is no hole, or another face uses the hole's edge, stands in it or touches what would fill it.
- **Where a round surface's seam lies makes no difference** to what is split or filled, but for the limits below.
- **Limits, each refused with a message** (kernel decisions 189501 to 189505): splitting a round face so that a piece winds
  more than once about it (two helices round a tube); a ring through a sphere's pole that runs along the seam there; a
  crossing that all but touches itself (on a part of size 10, within about 1e-2); filling a hole that a seam crosses more
  than once, or a torus's over both its seams; splitting a loft that closes on itself without being periodic, solids of one
  part that share a face, a sheet extended by 5e8 or more, and faces of which part of the crossing isn't found.
- **`Draft` refuses all the pieces of a split face together**, or whole faces beside a split one (`modeling.draft-failed`):
  draft first, and split after. One piece alone, as one side of a parting line, drafts as it should.
- **Limits that aren't refused:** one body that crosses a plane or round face in several places can lose a cut thousands of times
  smaller than the face (a body that cuts nothing of a face it crosses has the warning `modeling.face-not-split`, but not for some very small cuts: up to about 0.00002 across were lost without a word in tests, and up to 0.0012 where only a corner or tip of a body pokes into a round face, growing with the part; the largest found, not bounds); and `limit` can be too long, by the
  distance between them, where a revolved curve meets its axis twice within about a thousandth of its size.
