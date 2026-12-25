## Faces moved through what is in their way (lane OFM, issue 192; placeholders 83101+)

83101. **`OffsetFaces` refuses a result that crosses or touches itself, or another of the shape's solids, where it didn't before.**
**What was wrong** `Validity` looks at each face by itself and never at two together, and the check of volume counts what lies past the
far side as taken away: a slot's floor moved through a plate's bottom gave a valid solid of 8520 where a hole leaves 8640, and one solid's
end moved into another 14400 for 13600, neither with a word. **What is asked** Every two faces of which one changed (it moved, a round was
put back on it, or it shares a vertex with one that did) and whose true bounds meet. Two that share no vertex must lie further apart than
their tolerances: by a plane between them, by one lying wholly inside or outside the cylinder, cone or sphere the other is on, or by the
kernel's proved distance. Nearer than that but measurably apart (more than 1e-8) isn't shown to be a touch: it is warned of, not refused. Two that share one, and each changed face against itself, go
to the Booleans' self-interference check (`CheckerSI`), as they share points already; a crossing it finds counts only where a point of the
curve lies on both faces and away from what they share, as two spline faces are cut along their common edge by a curve fitted beside it. A
vertex or edge where faces meet that no ring of faces joins is a touch too. Against the shape's other solids: every pair of faces, and
whether either lies inside the other. **What was so before isn't the move's fault** Two faces that met already are refused only if they now
cross and didn't, and otherwise warned of; two solids that touched already only if they share a volume they didn't, by their Boolean.
**What can't be decided** is the warning `offset.unverified`, naming the faces. **The error** is `offset.faces-meet`, naming the moved face
and the face reached. It carries `limit` where every face beside the moved ones runs straight along their normals and the least distance,
proved, lies along the normal: half of it for two faces moved towards each other; and only
where the faces, tried, do move a thousandth under it and don't just past it, as a feature that opens, closes or slides past another on
the way can make the distance no limit. **Also refused** a face of the input gone from the result
that is shown not to have been swept over (a block on a plate was left out, 496.75 for 508.75, inside what the areas allow): a point of it
that no moved face's surface passes within the distance; that lies over neither the old nor the new outline of a face whose neighbours run
straight along its normals; or that lies the wrong side of the result's boundary. Where each point lies over a moved face both where it was and
where it is, the face was swept over, on flat and curved faces alike (a boss's wall grown right over a pin: 52523.893). Between the two,
as where slanted sides move an outline along, the result is given with `offset.unverified` if its volume is within what the areas allow. **Refused
too** a face that a round put back covers with no warning from the fillet. **Warned of** a round put back that runs into a face its edge wasn't beside, as two bosses'
feet that overlap: the fillet's join was right in 5 of 7 tried and held more than both alone in 2 (18378.263 for 18378.077). **Not built** the solid with the hole: the lane's handover says what it would take.

83102. **`OffsetFaces` holds the change of volume to the moved faces' areas on the way, not only to those at its two ends** (issues 183 and
199). **What was wrong** The volume swept was held between the areas before and after, times the distance. An area that grows and then
shrinks passes both: a block 10 + 2h by 14 - 2h moved up 2 changes by 285.33 where both areas say 280, and was refused. **Now** Where that
bound fails the faces are moved half way too. With only flat faces beside flat ones each corner moves evenly, so the area is a quadratic in
the distance and Simpson's rule gives its sum exactly: d (before + 4 half way + after) / 6, held to the same slack as before. Beside a curved
face it isn't exact, so the quarters are taken as well, and the change must lie within what they altered the sum by. That second bound is an
estimate, not a proof; it is asked only of a solid that was refused before. **The areas** were measured by a fixed number of points, up to
1.3e-4 out inside a spline of 10 to 15 points, and the right solid refused (issue 199). They are now integrated to 1e-7, a tenth of what the
slack allows for.

83103. **`OffsetFaces` joins corners only within their own tolerances, so a step or slot of a thousandth is kept.** OCCT's loops
(`BRepAlgo_Loop`) take corners within 0.001 of each other for one, and drop pieces of edge that short, whatever the part's size. A top raised to 0.001 under a
boss's gave a solid with the step's four upright edges gone and its corners 0.001 loose: the volume was right, but the step's top and bottom edges then touched
within their tolerances. Below 0.001 round steps came out not valid. **Now** the faces moved are first unwound with corners joined within the sum
of their tolerances, never further than 0.001, and pieces dropped where their ends and middle are; where that makes no valid solid and
kept something apart that OCCT's loops wouldn't have, the faces are moved again as OCCT's do. Offsets, shells and thickenings keep OCCT's distance. **The last review's figures for 83101 to 83103:** of 26 kinds of move
exactly onto another face, 3 are built as before, 13 are refused as before and 10 are newly refused; 0.13.0's solids for those 10 had the right volume but kept
films, and each failed a later cut, join or fillet. Of 17,063 moves of loose parts from STEP none has another volume; in random loose parts two right moves are newly
refused by 83102's exact areas, where 0.13.0 refused the opposite face of each.
