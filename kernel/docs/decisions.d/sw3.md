## Silent wrongs of 0.13.0, third round: the sampled fold check's blind spots (lane SW3, branch fix/silent-wrongs-3; placeholders 93801+)

93801. **The fold test of lofts and sweeps compares each sample with the next one along its row and column that has a normal, so a fold whose vanishing row falls on a row of samples is found** (`SurfaceFolds.PinchProblem`, `Sampled.Fold(pastVanished)`; `construction.loft-folds`, `construction.sweep-folds`, as before). **What was wrong:** a sample whose normal vanished was skipped, and its neighbours either side, facing opposite ways, were never compared. Coplanar triangles never cross, so a flat bow-tie passed the crossing test as well. Two repros, each silent and valid on base, built with `CheckCompatibility = false` (the loft's default matching turns the sections to avoid both):
- A smooth loft of a square at z = 0 and the same square turned 180° at z = 10, matched corner to corner. Every section between is the square scaled by 1 - 2t, a point at z = 5. It is a double pyramid of 333.33 whose four faces pinch at (5, 5, 5), on the sample row v = 1/2 (16 samples to the single span). Its ruled twin was already refused, by the mesh test.
- A smooth loft of a triangle and the next turned 180° about (5, 0). The side between their first edges is a flat bow-tie in y = 0, pinched at (5, 0, 5): 166.67.
**Now:** a second pass, `SurfaceFolds.PinchProblem`, compares each sample only with the next one along its row and column that has a normal, past one or more that have none (as `NetworkSurface`'s check does, decision 92906). The pair is halved as before (`Confirmed`): a vanishing normal between normals turned past a right angle is the pinch. The pass runs **last** in the loft's checks (after validity, encloses-nothing and the mirrored matching) and in the sweep's (after encloses-nothing). That way a result they refuse keeps their reason. Run inside the first pass at first, it took the reason from two loud results in `Kerf.Modeling.Tests`:
- two hexagons half a ring apart in one plane said `loft-folds` for `no-volume`;
- a path in the section's plane lost its "in the section's plane" message.
Both repros are refused "face 1 turns over near (5, 5, 5)" (or (5, 0, 5)). Neighbours that both have a normal are compared exactly as before, by the first pass.
**Not where a sweep's corners were transformed** (the warning `SweepTransformedCorner` given; `Transition = Transformed` along a path with no corner is checked). There the inner side of a sharp corner pinches by design, and decision 3385 makes it a success with the warning `SweepTransformedCorner`, which says the volume is wrong. The pass found that pinch (a disc round an L, at (20, 0.002, -1); `SweepWireKernelTests`). Making it an error would overturn 3385, and the coordinator ruled to leave 3385 as it is. **No sweep repro:** sweeps rematch their sections (a circle, a triangle, a square to the same turned 180° all came out right: 785.40, 416.67, 1000), and the profile flips tried along arcs with a fixed frame were already loud. The pass is shared with sweeps, but nothing shows it refusing one.
**Cost:** measured in Release, the median of 15 runs per case, interleaved in one process against the pass switched off, over ten ordinary lofts and sweeps: spline and circle lofts of 2 to 10 sections, ruled and smooth; sweeps round an arc and along a spline helix; a square swept to a circle. The total of the medians was 1.02x. The worst case was a 4-ring loft at 1.29x (2.1 to 2.7 ms), which samples each face a second time; the rest were 0.96x to 1.11x. (Inside the first pass the comparison cost nothing beyond noise, 0.95x, but it gave the wrong reasons above.)
**First tried, and dropped on cost (strike one):** proving every B-spline face the sampled tests passed with the exact `Surfaces.Folds` (decision 93001), refusing a confirmed `Folds` or `CrossesItself`. It was sound, and caught decision 93802's overshoot too. But on the same ten cases it cost 6.4x in total: a loft through 10 rings took 41x (353 ms against 8.6 ms; its degree-14 closed face ground to `NotProved` near its seam in 561 ms), and a circle swept along a spline helix took 16x (1.7 s against 108 ms; a 6 × 372-pole rational face proved in 2.3 s). The owner's 2x for wrong to loud doesn't cover that.

93802. **A loft's or a sweep's side that passes through a planar face of the result (a cap) inside the cap's outline is refused: faces of a solid meet only along their edges** (`SurfaceFolds.CapProblem`, `SurfaceFolds.Pierced`; `construction.loft-folds`, `construction.sweep-folds`, "face N passes through face M, a plane it meets, inside its outline near (x, y, z)"). The owner's ruling (option P of review 2): this test, with no proof.
**What was wrong:** a smooth loft through closely spaced, uneven rings overshoots. The 12- and 14-ring lofts that `SlenderConesAndClosedLinesTests` and `FeatureVolumeCheckTests` cut and split are examples (radius 10, then 7 + 3|sin 0.9i|, centres wobbling, z from 0 to 20). Each side runs below its first ring, to z = -1.5 and -3.1, comes back up through the cap inside its rim, and dips again near the top ring. Each was made, valid and silent. Review 2 found the same in coaxial rings (wobble 0), the most ordinary loft of this kind.
**The test:**
- Caps: every planar face of the result, its plane placed.
- Sides: every B-spline or Bézier face bounded by its parameter box, sampled on the fold test's grid.
- Along each row and column of the grid, a change of side of a cap's plane is looked for, both samples clear of the plane by 1e-7 of the shape's size (and ten of the side's and the cap's tolerances).
- The crossing is found on the surface by halving to the last bit. Its foot on the plane is classified in the cap face (`FaceClassifier`) with the clearance 1e-3 of the shape's size (or ten of those tolerances); `In` there is inside, clear of every edge.
- Such a crossing is the side passing through the cap, so the solid crosses itself. No proof is run.
- The test is asked last, after `PinchProblem` (93801), so every earlier refusal keeps its reason. It is skipped where a sweep's corners were transformed (decision 3385).

**The clearance:** a swept or lofted side is an approximation, and where it meets a cap's rim it can stray across the plane. A thousandth of the size keeps such a stray from being taken for a pierce. The ring overshoots pierce 0.25 to 0.71 inside rims of radius 10 (size about 25). A pierce nearer the rim than the clearance isn't refused.
**What it catches:** review 2's 96-loft corpus (n in {5, 7, 9, 11, 12, 13, 14, 16}, wobble in {0, 1, 2, 3}, height in {10, 20, 40}) and the closed loft of circles:
- all 51 lofts made with this test off that the full proof (`Surfaces.Folds`) finds crossing themselves, review 2's 8 among them;
- 16 more, which the full proof calls proved or not proved. Their side passes through the cap without crossing itself, and they are confirmed by a dense 201 × 201 sampling: six checked dip 0.016 to 0.34 below the first cap, inside its circle.
- In the Kerf.Modeling suites, `SolidTests.SweepMulti`'s guided sweep (a square to a circle of radius 1, with a rail frame) is refused: its side passes through the circle's face 0.005 deep, 0.03 inside the rim, near (9.07, 0.27, 0). It is a real crossing, refused by the owner's ruling, though the sliver is too thin to move the 23.862 it held.

**Kept:** a flared loft (a mushroom: a ring of 5 at z = 0 out and down to 12 at z = -2, up to 12, in to 5) runs past its first cap's plane only outside the rim, and is made.
**Cost:** Release, median of 5 interleaved runs against the test switched off, over the corpus: 1.03x to 1.07x in total. At worst 1.59x on a loft that is still made (3.2 to 5.2 ms). The test samples each side once more and classifies only the crossings it finds.
**Tried and dropped (two strikes, numbers for the record):**
- The exact proof on every face: 6.4x in total, up to 41x.
- The proof budgeted and triggered by a side past a cap (a2dc092f0: 4,000 leaf steps, 500 pair steps, 150 joined proofs, the joined budget clamping the pair budget) caught 42 of the 51, at 3.2x to 3.4x worst. Without the clamp it caught 43, at 3.2x.
- Larger budgets: 4,000/5,000/unlimited caught 49 at 18x worst. A Newton seek pass before the pair proof caught all 51, at 7.7x to 9.9x worst.

**Known limits:** these are not seen by this test, and are left to the sampled tests:
- a side that crosses itself without passing through a cap. `SolidTests.SweepMulti`'s second sweep is one: its path ends along x, in the circle's plane, so the circle turns edge-on and the side folds through itself near (9.77, -0.98, 0). It holds 6.981 and is made silently, as in 0.12.0, pinned there.
- a cap that isn't planar;
- self-crossings away from any cap;
- a pierce within the clearance of the cap's rim, or smaller than a cell of the grid.

**Tests changed:**
- The 12- and 14-ring lofts in `SlenderConesAndClosedLinesTests` and `FeatureVolumeCheckTests` are built with `CheckResult = false`. Those tests are of the Booleans and splits between such surfaces.
- `SolidTests.SweepMulti` now expects the guided sweep's refusal and pins the edge-on sweep as the known limit.
- `FlatFoldTests`: the four overshooting rings, review 2's coaxial 9 and 16 rings and its 10 rings refused; the 4-ring loft and the mushroom made.

93803. **FillOutline with a curve given more than once (lead A) needed no change: PRF's decision 92204 fixed it, and its neighbours are pinned** (`OutlineDuplicatesTests`). Each was checked against its closed form through both `FillOutline` and `FindRegions`, each one face, valid, silent:
- the same circle twice, and reversed: πr²;
- the circle in two halves (seamed at 0° or 90°) or three thirds, with the whole circle or with the halves again: πr²;
- a square given twice, as edges, one copy reversed, as two wires, and with a side split in two: 100.
Two squares that only overlap are never summed: `FillOutline` leaves the second out (`modeling.curves-left-out`), and `FindRegions` makes the three regions of the union, 150.

93804. **A sweep through closed sections and a point (a vertex section at its start or end) is a solid; Kerf.Modeling's multi-section sweep keeps the point as its tip** (`PipeShell.MakeSolid`, `PipeShell.IsTip`, `Sweeps.SweepInFrame`, `OperationsGeneric.SweepCore`). **What was wrong:** two silent wrongs, on base.
- The kernel's `Sweeps.Sweep([ring, vertex], path)` with `MakeSolid` (the default) came back an open shell, a success. It had no cap, and the divergence theorem gave it half the cone's volume: 130.89969 against 261.79939. A vertex at the start did the same. `Sweeps` asked for a solid only where every section was a closed wire, and OCCT's `MakeSolid` asks both ends to be closed wires to cap them.
- Kerf.Modeling's `Sweep([disc, vertex], path, Multisection = true)` dropped the vertex without a word. It swept the disc alone: a cylinder, 785.398, where the cone, 261.799, was asked. With the ring as a curve it threw the kernel's "The shape is null".

**Now:**
- `Sweeps` asks for a solid when the sections are closed wires and points, with at least one wire.
- In Kerf's sweeps (`OrientsByCaps`), `MakeSolid` takes an end that is a point (a vertex, or a wire of degenerate edges only) as closing the shell by itself, with no cap. Only a wire end is capped.
- With the first end a point there is no first cap to read the solid's orientation from (decision 3389), so the sign of the volume the shell bounds says, as for a closed spine.
- Kerf.Modeling passes a point section, in order, to the kernel's multi-section sweep as its first or last section. A point anywhere else, a point with curve sections, or a point in a sweep that isn't multi-section is refused with an `ArgumentException` saying a point can only be a multi-section sweep's tip.
- `MakeSolid = false` still gives the shell. Lofts to a point were already right (261.79939, kernel and Kerf.Modeling).

**Tested:** `SweepToPointTests` (kernel, 5) checks the cone both ways against π·25·10/3, valid. A point, a ring and a point is solid at π·125·16/15 = 418.879: the section law blends the radius as 5(1 - t²), the sweep's own shape. `SweepTipTests` (Kerf.Modeling, 3) checks the cone both ways and the three refusals.
