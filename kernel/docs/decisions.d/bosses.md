## Offsets with an edge off its faces (placeholder 189901)

189901. **An offset or a wall with an edge that really lies off a face it bounds is refused, whatever the edge's own tolerance says**
(`OffsetSeams.Parted`; `kerf.invalid-result`, with the values `gap` and `tolerance`). **What was wrong:** two bosses of radius 10 and height 20,
their centres 15 apart, on a block 100 × 100 × 50, hollowed by 4.9 with mitred joins and the bottom open, gave 148136.2457, valid, where 141290.2163
is right (decision 2893's straight mitre), with only a warning that the tolerance had grown. 0.13.1 refused it.

**Where it came from.** The room of the bosses parts in two there. The offset's own solid has faces whose outlines cross themselves, and is refused
as invalid. `Kerf.Modeling` repairs such a solid, and the repair (`Shape.Fix`) cut four edges short at the crossing, up to 11.9 from the faces they
bound, and gave them that tolerance. The validity check holds an edge to its own tolerance, so it passed. `Fix` does the same on 0.13.1, whose
offset made no solid here for it to repair.

**The rule.** An edge whose tolerance is larger than the distance, and than any edge's or corner's of the input, is measured. The result is refused
only where that edge lies more than a twentieth of the distance off a face it bounds. The tolerance alone refuses nothing: right results have such
edges too, a T-slotted block's hollow among them, with 11 times the wall as tolerance and edges on their faces to rounding. An earlier form of this
rule, by the tolerance alone, refused hollows of that block that are right and that 0.13.1 makes.

**How it is measured.** The edge's own curve and its curve on the face are each followed in 200 equal steps, and at a spline's knots and the
middles between them, and in 3200 before anything is refused, as two curves of different speeds on one line are followed at different
points. The gap is the furthest any point of one is from the other, whichever way round, so a curve cut short shows though its own
points all lie on the face. Every face the edge bounds is asked, and a seam on both its sides. On a plane without a stored curve the edge's
projection stands for it, and on any other face without one the distance to the face's surface is measured. An edge with no curve of its own is
passed over. The limit is a share of the distance, so a part and its scaled copy are judged alike.

**Where it is asked.** Of every checked result of `Offset`, `ThickSolid` and `Hollow`, as a plain failure with no shape, as a repair would only hide
the gap; and in `OffsetVolumes.Check` and `CheckFaces`, which `Kerf.Modeling` asks of a repaired offset, the place that catches the case above.
`Kerf.Modeling`'s hollow without openings, put together from its two shells, asks only this where that was repaired, by the public
`OffsetVolumes.CheckEdges`. It asked `Check` first, whose rules of size are for offsets and for walls with openings, and right hollows were refused: a
closed hollow's room may be as small as it likes, but a wall inwards had to hold at least 1e-4 less than its solid (decision 1939), so that a block
58.5 × 31.5 × 20 hollowed by 9.996 was one. An imported part was refused by the rule on its box.

**What it says.** Where the walls don't close, by how much and at which point. Where the input has a face that meets itself in a sharp corner at its
seam there, and the gap is as wide as that corner's two sides are after the move, it says instead that no join was made at that corner, and to draw
the closed curve as two edges.

**A sharp corner at a seam is refused too, and corrects a figure of decision 2440** (the owner, 29 December 2026: refused for now, the mend is for 0.15.0).
That decision's prism, on a closed B-spline with a corner of 90 degrees at its seam, periodic or clamped, offset by 0.3 with round joins: no face is
made at the corner, and one edge stands for two sides 0.424 apart. The right volume is 60.3085446. Decision 2440 gave 60.1277 for it as the clamped
curve's own result, which was as wrong; it now measures 60.2212130: the right volume less the missing round with its two ends (0.2403318) plus the
flat strip the measure closes the gap with (decision 3407; 0.1530000). 0.13.1 made it. Its side face alone, moved by 0.3 or -0.3, is refused as well.
Moved out, the sheet is open along the corner (an area of 43.844 where 45.258 is right). Moved in, its ends run on past where they cross (35.362 where
33.544 is right). The same curve drawn as two edges gives all of them right, the prism with mitred joins too (60.9445601). Mitred joins on the
one-edge prism, or a fillet of its corner first, make nothing.

**Why a twentieth.** Over 46 families of parts, an edge looser than the distance was either on its faces to about 1e-14 of the distance, or at least 1.4
of the distance off. Imported parts and parts with raised tolerances, in the review, gave edges nearer than that: 0.29 of the distance off at the least,
on a hollow and an offset the other checks refuse too. No edge was refused nearer the limit than that, so the limit lies in empty space.

**What it doesn't do.** It catches this fault, not every wrong hollow: one whose edges lie on its faces, or have tolerances smaller than the
distance, is the other checks' matter. The same block offset whole with mitred joins is one: its volume is right, its corners are 0.45 out at a distance of 0.3,
and it is still only warned of. Thickened sheets and `OffsetFaces` aren't asked. It makes nothing right: the hollow above is refused, not
mended. `Fix` itself, and the validity check that takes an edge's tolerance at its word, are unchanged.
