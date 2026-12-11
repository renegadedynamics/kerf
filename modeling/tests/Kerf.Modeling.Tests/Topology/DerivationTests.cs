// What each new sub-shape was derived from (K-26; decision 2759): a link from each to the sub-shapes its operation made it
// from, kept as keys and followed back through later steps. Each relation on a real chain, the stability a selection
// "derived from this arc" gives across an edit of the sketch, and the loud answer where an operation didn't say.
using Kerf.Geometry;
using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class DerivationTests
{
    private static bool Near(double a, double b, double tolerance = 1e-6) => Math.Abs(a - b) < tolerance;

    // A 20 × 10 rectangle with a circle of radius 5 at its +X end: its outline's right end is a half-circle arc
    private static Sketch Slot() => (Sketch)(new Rectangle(20, 10) + Placement.Translation(10, 0) * new Circle(5));

    private static Edge ArcOf(Sketch sketch) => sketch.Edges().Single(e => e.GeometryKind == GeometryKind.Circle);

    private static void Succeeds<T>(Result<T> result) => Assert.True(result.IsSuccess, result.Error?.Message);

    // ---- of its own kind: a shell's inner wall from its outer wall ----

    [Fact]
    public void AShellsInnerFrontWallIsDerivedFromTheOuterFrontWall()
    {
        var box = new Box(20, 20, 20);
        var shell = Ops.Offset(box, -2, new ModelOffsetOptions { Openings = [box.Faces().Single(f => Near(f.Center().Z, 10))] }).Value;
        var outerFront = box.Faces().Single(f => Near(f.Center().Y, -10));
        var derived = shell.FacesDerivedFrom([outerFront], box);
        Succeeds(derived);
        var innerFront = Assert.Single(derived.Value);
        Assert.Equal(-8, innerFront.Center().Y, 6);
        // The outer wall the shell kept is the same face, not one derived from it
        Assert.DoesNotContain(derived.Value, f => Near(f.Center().Y, -10));

        var parents = shell.ParentsOf(innerFront, box);
        Succeeds(parents);
        Assert.True(outerFront.AsShape().IsSame(Assert.Single(parents.Value)));
        Assert.Single(shell.ParentsOf(innerFront, box, DerivationKind.FromSameKind).Value);
        Assert.Empty(shell.ParentsOf(innerFront, box, DerivationKind.FromOtherKind).Value);
        // The kept wall wasn't derived: it has no parents
        Assert.Empty(shell.ParentsOf(shell.Faces().Single(f => Near(f.Center().Y, -10)), box).Value);
        // Edges alike: the inner front wall's bottom edge from the box's front bottom edge. Asked the other way about all the
        // edges, the shell's answer is loud: the kernel's shell names nowhere what the 8 edges where its new walls meet the
        // floor and each other were made from
        var outerEdge = box.Edges().Single(e => Near(e.Center().Y, -10) && Near(e.Center().Z, -10));
        var innerEdge = shell.Edges().Single(e => Near(e.Center().Y, -8) && Near(e.Center().Z, -8) && Math.Abs(e.Center().X) < 1e-6);
        var edgeParents = shell.ParentsOf(innerEdge, box);
        if (edgeParents.IsSuccess)
            Assert.True(outerEdge.AsShape().IsSame(Assert.Single(edgeParents.Value)));
        else
            Assert.Equal(ModelingDiagnostics.DerivationUnrecorded, edgeParents.Error!.Code);
        var edges = shell.EdgesDerivedFrom([outerEdge], box);
        if (!edges.IsSuccess)
            Assert.Equal(ModelingDiagnostics.DerivationUnrecorded, edges.Error!.Code);
    }

    [Fact]
    public void ASolidsOffsetFacesAreDerivedFromTheFacesTheyStandFor()
    {
        var box = new Box(20, 20, 20);
        var grown = Ops.Offset(box, 1).Value;
        var top = box.Faces().Single(f => Near(f.Center().Z, 10));
        var derived = grown.FacesDerivedFrom([top], box).Value;
        Assert.Equal(11, Assert.Single(derived).Center().Z, 6);
        // Still the box's, as the face it stands for is gone (rule B); and its parent is that face
        Assert.Contains(grown.FacesMadeBy(box).Value, f => f.IsSame(derived[0]));
        Assert.True(top.AsShape().IsSame(Assert.Single(grown.ParentsOf(derived[0], box).Value)));
    }

    // ---- of another kind: an extrusion's side from the profile's arc ----

    [Fact]
    public void AnExtrudedSketchsSideFaceIsDerivedFromTheArc()
    {
        var sketch = Slot();
        var arc = ArcOf(sketch);
        var part = Ops.Extrude(sketch, 5).Value;
        var derived = part.FacesDerivedFrom([arc], sketch);
        Succeeds(derived);
        var side = Assert.Single(derived.Value);
        Assert.Equal(GeometryKind.Cylinder, side.GeometryKind);
        var parents = part.ParentsOf(side, sketch, DerivationKind.FromOtherKind);
        Succeeds(parents);
        Assert.True(arc.AsShape().IsSame(Assert.Single(parents.Value)));
        // The far cap is derived from the sketch's face, of its own kind; the near cap is that face, kept, so not derived from
        // it (and keyed as it, so a selection of the face finds it); the edge along the far end is derived from the arc too
        var face = sketch.Faces().Single();
        var far = Assert.Single(part.FacesDerivedFrom([face], sketch).Value);
        Assert.Equal(5, far.Center().Z, 6);
        var near = part.Faces().Single(f => Near(f.Center().Z, 0));
        Assert.Empty(part.ParentsOf(near, sketch).Value);
        Assert.Contains(part.EdgesDerivedFrom([arc], sketch).Value, e => e.GeometryKind == GeometryKind.Circle && Near(e.Center().Z, 5, 1e-3));
    }

    [Fact]
    public void ATrimmedEdgeIsTheSameEdgeSoWhatWasDerivedFromItIsFoundFromTheOriginal()
    {
        // The arc is the circle's edge trimmed by the join: the same edge, so the side is derived from the circle's edge too
        var circle = Placement.Translation(10, 0) * new Circle(5);
        var sketch = (Sketch)(new Rectangle(20, 10) + circle);
        var part = Ops.Extrude(sketch, 5).Value;
        var derived = part.FacesDerivedFrom([circle.Edges().Single()], circle);
        Succeeds(derived);
        Assert.Equal(GeometryKind.Cylinder, Assert.Single(derived.Value).GeometryKind);
    }

    [Fact]
    public void ADerivedFaceIsFoundThroughLaterSteps()
    {
        var sketch = Slot();
        var arc = ArcOf(sketch);
        Part part = Ops.Extrude(sketch, 5).Value;
        var rounded = Ops.Fillet(part, part.Edges().Where(e => Near(e.Center().Z, 5, 1e-3)).ToList(), 1).Value;
        var cut = rounded - Placement.Translation(-5, 0, 0) * new Cylinder(2, 20);
        var moved = Placement.Translation(30, 0, 0) * cut;
        var once = moved.FacesDerivedFrom([arc], sketch, directly: true);
        Succeeds(once);
        var side = Assert.Single(once.Value);
        Assert.Equal(GeometryKind.Cylinder, side.GeometryKind);
        Assert.True(side.Center().X > 35, $"{side.Center()}");
        // The fillet's round along the arc's top edge is derived from that edge, which was derived from the arc: so from the
        // arc too, but not in one generation
        var all = moved.FacesDerivedFrom([arc], sketch);
        Succeeds(all);
        Assert.Equal(2, all.Value.Count);
        Assert.Contains(all.Value, f => f.GeometryKind == GeometryKind.Torus);
        // The edge that round came from is traced as its parent in the extrusion, however far the part has moved since
        var round = moved.Faces().Where(f => f.GeometryKind == GeometryKind.Torus).ToList();
        Assert.NotEmpty(round);
        var parent = moved.ParentsOf(round[0], part);
        Succeeds(parent);
        Assert.Equal(GeometryKind.Circle, ((Edge)Assert.Single(parent.Value)).GeometryKind);
    }

    // ---- the stability a derivation gives: the sketch edited ----

    [Fact]
    public void DerivedFromTheArcStillFindsTheSweptFaceAfterALineIsAdded()
    {
        // As a selection is kept: "the face of the part derived from the sketch's arc". The sketch is edited by cutting a
        // notch into its left end, which adds three lines to its outline and changes the order of the part's faces
        Face Selected(Sketch sketch)
        {
            var part = Ops.Extrude(sketch, 5).Value;
            var rounded = Ops.Fillet(part, part.Edges().Where(e => e.GeometryKind == GeometryKind.Line && Near(e.Center().Z, 5, 1e-3) && e.Center().X < 0).ToList(), 0.5).Value;
            var derived = rounded.FacesDerivedFrom([ArcOf(sketch)], sketch, directly: true);
            Succeeds(derived);
            return Assert.Single(derived.Value);
        }
        var before = Slot();
        var after = (Sketch)(Slot() - Placement.Translation(-10, 0) * new Rectangle(4, 4));
        Assert.True(after.Edges().Count > before.Edges().Count);
        var first = Selected(before);
        var second = Selected(after);
        foreach (var face in new[] { first, second })
        {
            Assert.Equal(GeometryKind.Cylinder, face.GeometryKind);
            // The half cylinder of radius 5 and height 5 at the slot's right end
            Assert.Equal(Math.PI * 5 * 5, face.Area, 6);
            Assert.True(face.Center().X > 10, $"{face.Center()}");
        }
        // The face lists differ, so an index into them wouldn't have kept the selection
        var p1 = Ops.Extrude(before, 5).Value;
        var p2 = Ops.Extrude(after, 5).Value;
        Assert.NotEqual(p1.Faces().Count, p2.Faces().Count);
    }

    // ---- a taper's far edges from its profile edges ----

    [Fact]
    public void ATapersFarEdgesAreDerivedFromItsProfileEdges()
    {
        var profile = new Rectangle(10, 20);
        var taper = Ops.Extrude(profile, 5, new ModelExtrudeOptions { Taper = Angle.FromDegrees(5) }).Value;
        foreach (var edge in profile.Edges())
        {
            var derived = taper.EdgesDerivedFrom([edge], profile, directly: true);
            Succeeds(derived);
            // The far edge, of its own kind (the edges up the side come from the profile's vertices)
            var far = Assert.Single(derived.Value, e => Near(e.Center().Z, 5, 1e-6));
            var parents = taper.ParentsOf(far, profile, DerivationKind.FromSameKind);
            Succeeds(parents);
            Assert.True(edge.AsShape().IsSame(Assert.Single(parents.Value)));
            // Its side face from the edge, of another kind
            var side = taper.FacesDerivedFrom([edge], profile, directly: true);
            Succeeds(side);
            Assert.Single(side.Value);
        }
    }

    [Fact]
    public void AThickeningsWallsAreDerivedFromTheFacesEdges()
    {
        // The kernel's record names the far side and far edges; the walls are named from them (decision 2759)
        var face = new Rectangle(10, 20);
        var thick = Ops.Thicken(face, 3).Value;
        foreach (var edge in face.Edges())
        {
            var walls = thick.FacesDerivedFrom([edge], face, directly: true);
            Succeeds(walls);
            var wall = Assert.Single(walls.Value);
            Assert.Equal(GeometryKind.Plane, wall.GeometryKind);
            Assert.True(edge.AsShape().IsSame(Assert.Single(thick.ParentsOf(wall, face, DerivationKind.FromOtherKind).Value)));
        }
        // The far side from the face, and an edge across from each corner
        Assert.Single(thick.FacesDerivedFrom([face.Faces()[0]], face).Value);
        Assert.Equal(4, thick.EdgesDerivedFrom(face.Vertices(), face, directly: true).Value.Count(e => Near(e.Length, 3)));
    }

    [Fact]
    public void AControlledLoftsSidesAreDerivedFromBothSectionsEdges()
    {
        // Kerf's own loft names each side from the edge of each section it joins, and each edge along it from their corners
        static Polyline Square(double half, double z) => Placement.Translation(0, 0, z) * new Polyline(
            [new Point3D(-half, -half, 0), new Point3D(half, -half, 0), new Point3D(half, half, 0), new Point3D(-half, half, 0)], close: true);
        var bottom = Square(5, 0);
        var top = Square(3, 10);
        var loft = Ops.ControlledLoft([bottom, top]).Value.Part;
        var edge = bottom.Edges()[0];
        var side = Assert.Single(loft.FacesDerivedFrom([edge], bottom, directly: true).Value, f => !Near(f.Center().Z, 0));
        var parents = loft.ParentsOf(side, top, DerivationKind.FromOtherKind);
        Succeeds(parents);
        Assert.Single(parents.Value);
        Assert.Single(loft.ParentsOf(side, bottom).Value);
        // An edge along the loft, from a corner of each: not an intersection, as the loft consumed both
        var along = loft.EdgesDerivedFrom([bottom.Vertices()[0]], bottom, directly: true);
        Succeeds(along);
        Assert.Empty(loft.ParentsOf(Assert.Single(along.Value), bottom, DerivationKind.Intersection).Value);
    }

    // ---- a fillet's faces from their edges ----

    [Fact]
    public void AFilletsFacesAreDerivedFromTheEdgesTheyRound()
    {
        var box = new Box(20, 20, 20);
        var top = box.Edges().Where(e => Near(e.Center().Z, 10)).ToList();
        var rounded = Ops.Fillet(box, top, 2).Value;
        foreach (var edge in top)
        {
            var derived = rounded.FacesDerivedFrom([edge], box);
            Succeeds(derived);
            var round = Assert.Single(derived.Value);
            Assert.Equal(GeometryKind.Cylinder, round.GeometryKind);
            var parents = rounded.ParentsOf(round, box, DerivationKind.FromOtherKind);
            Assert.True(edge.AsShape().IsSame(Assert.Single(parents.Value)));
        }
        Assert.Equal(4, rounded.FacesDerivedFrom(top, box).Value.Count);
        // The fillet names its new edges nowhere; each where a round meets an old face is derived from both, but where two
        // rounds meet at a corner the edge bounds two new faces and stays unrecorded, and so do the new vertices
        var vertices = rounded.VerticesDerivedFrom(top, box);
        Assert.False(vertices.IsSuccess);
        Assert.Equal(ModelingDiagnostics.DerivationUnrecorded, vertices.Error!.Code);
        Assert.NotEmpty(vertices.Error.Shapes);
    }

    // ---- an intersection: a join's section edge from the boss's wall and the plate's top ----

    [Fact]
    public void AJoinsIntersectionEdgeIsDerivedFromTheBossWallAndThePlateTop()
    {
        // A boss from z = 0 to 10 through a plate whose top is at z = 5: they meet in a circle at z = 5
        Part plate = new Box(60, 40, 10);
        var boss = Ops.Extrude(new Circle(5), 10).Value;
        var joined = plate + boss;
        var plateTop = plate.Faces().Single(f => Near(f.Center().Z, 5));
        var wall = boss.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
        var fromTop = joined.EdgesDerivedFrom([plateTop], plate);
        Succeeds(fromTop);
        var circle = Assert.Single(fromTop.Value, e => e.GeometryKind == GeometryKind.Circle);
        Assert.Equal(5, circle.Center().Z, 6);
        var fromWall = joined.EdgesDerivedFrom([wall], boss);
        Succeeds(fromWall);
        Assert.Contains(fromWall.Value, e => e.IsSame(circle));
        // Two parents, one from each operand, each an intersection
        var top = joined.ParentsOf(circle, plate, DerivationKind.Intersection);
        Assert.True(plateTop.AsShape().IsSame(Assert.Single(top.Value)));
        var side = joined.ParentsOf(circle, boss, DerivationKind.Intersection);
        Assert.True(wall.AsShape().IsSame(Assert.Single(side.Value)));
        // Whichever operand is which
        var other = boss + plate;
        Assert.Single(other.EdgesDerivedFrom([plateTop], plate).Value, e => e.GeometryKind == GeometryKind.Circle);
    }

    // ---- copies: a mirror and a pattern ----

    [Fact]
    public void AMirrorsAndAPatternsCopiesAreWhatTheyCopyPlacedAgainAsAMovesAre()
    {
        // The owner's image rule (28 November 2026): every kind of copy is what it copies placed again, never derived from
        // it, so no face of a copy is derived from the source's faces, and none has a parent there. (Until then a mirror's
        // and a pattern's copies were derived from what they copied, and a move's weren't.) The copies are still found by who
        // made them, with MadeByIncluding.Copies
        Part box = Placement.Translation(20, 0, 0) * new Box(10, 10, 10);
        var outer = box.Faces().Single(f => Near(f.Center().X, 25));
        var mirrored = Ops.Mirror(box, Frame3D.YZ);
        var image = mirrored.Faces().Single(f => Near(f.Center().X, -25));
        Succeeds(mirrored.FacesDerivedFrom([outer], box));
        Assert.Empty(mirrored.FacesDerivedFrom([outer], box).Value);
        Assert.Empty(mirrored.ParentsOf(image, box).Value);
        Assert.Equal(6, mirrored.FacesMadeBy(box, MadeByIncluding.Copies).Value.Count);

        var copies = new GridPlacements(30, 1, 3, 1) * box;
        foreach (var copy in copies)
        {
            Assert.Empty(copy.FacesDerivedFrom([outer], box).Value);
            Assert.Equal(6, copy.FacesMadeBy(box, MadeByIncluding.Copies).Value.Count);
        }
        Part row = copies[0] + copies[1] + copies[2];
        Assert.Empty(row.FacesDerivedFrom([outer], box).Value);
        Assert.Equal(18, row.FacesMadeBy(box, MadeByIncluding.Copies).Value.Count);
        // The joined copy keeps its face: nothing was derived from it
        var second = copies[1].Faces().Single(f => Near(f.Center().X, copies[1].Faces().Max(g => g.Center().X)));
        var fromSecond = row.FacesDerivedFrom([second], copies[1]);
        Succeeds(fromSecond);
        Assert.Empty(fromSecond.Value);
        // Joined, each copy's sub-shapes are still told apart: each copy's front edge rounded, each round is its own copy's
        // edge's, asked of that copy, and none of another's
        Edge FrontOf(Part p, double x) => p.Edges().Single(e => Near(e.Center().X, x) && Near(e.Center().Y, -5) && Near(e.Center().Z, 5));
        var xs = copies.Select(c => c.Edges().Average(e => e.Center().X)).ToList();
        var rounded = Ops.Fillet(row, xs.Select(x => FrontOf(row, x)), 1).Value;
        for (int i = 0; i < copies.Count; i++)
        {
            var round = rounded.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder && Near(f.Center().X, xs[i], 1));
            Assert.True(round.AsShape().IsSame(Assert.Single(rounded.FacesDerivedFrom([FrontOf(copies[i], xs[i])], copies[i]).Value)));
            for (int j = 0; j < copies.Count; j++)
                if (j != i)
                    Assert.Empty(rounded.ParentsOf(round, copies[j]).Value);
        }
        Assert.Equal(3, rounded.FacesDerivedFrom([FrontOf(box, 20)], box).Value.Count);
        // A move, the same
        var moved = Placement.Translation(0, 50, 0) * box;
        Assert.Empty(moved.FacesDerivedFrom([outer], box).Value);
    }

    [Fact]
    public void ParentsOfIsOneStepAndDerivedFromTheWholeChainSoOfACopysRoundTheyAgree()
    {
        // A round on a mirror's or a pattern's copy, asked of the source: derived from the source's edge, and its parent, one
        // step back, is the copy's edge, which asked of the source stands for the source's edge, so they agree (under the rule
        // before 28 November 2026 the copy's edge was a sub-shape derived from the source's, and ParentsOf found none)
        Part box = Placement.Translation(20, 0, 0) * new Box(10, 10, 10);
        Edge Front(Part p, double x) => p.Edges().Single(e => Near(e.Center().X, x) && Near(e.Center().Y, -5) && Near(e.Center().Z, 5));
        var mirrored = Ops.Mirror(box, Frame3D.YZ);
        var rounded = Ops.Fillet(mirrored, [Front(mirrored, -20)], 1).Value;
        var round = rounded.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
        var derived = rounded.FacesDerivedFrom([Front(box, 20)], box);
        Succeeds(derived);
        Assert.True(round.AsShape().IsSame(Assert.Single(derived.Value)));
        Assert.True(Front(box, 20).AsShape().IsSame(Assert.Single(rounded.ParentsOf(round, box).Value)));
        // Asked of the mirror, its parent is the copy's edge
        Assert.True(Front(mirrored, -20).AsShape().IsSame(Assert.Single(rounded.ParentsOf(round, mirrored).Value)));

        // And a pattern's copy the same: a round on the second copy's edge
        var copies = new GridPlacements(30, 1, 2, 1) * box;
        var second = copies[1];
        double x = second.Edges().Max(e => e.Center().X) - 5;
        var onCopy = Ops.Fillet(second, [Front(second, x)], 1).Value;
        var copyRound = onCopy.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
        Assert.True(copyRound.AsShape().IsSame(Assert.Single(onCopy.FacesDerivedFrom([Front(box, 20)], box).Value)));
        Assert.True(Front(box, 20).AsShape().IsSame(Assert.Single(onCopy.ParentsOf(copyRound, box).Value)));
        Assert.True(Front(second, x).AsShape().IsSame(Assert.Single(onCopy.ParentsOf(copyRound, second).Value)));
        // The other copy's edge is another sub-shape: neither the round's parent nor what it was derived from
        var first = copies[0];
        double x0 = first.Edges().Max(e => e.Center().X) - 5;
        Assert.Empty(onCopy.ParentsOf(copyRound, first).Value);
        Assert.Empty(onCopy.FacesDerivedFrom([Front(first, x0)], first).Value);
    }

    // ---- the image rule, for every kind of copy (the owner, 28 November 2026) ----

    // A 10 mm box centred at x = 20, and a copy of it of each kind: where the image of the box's front top edge, at
    // (20, -5, 5), is in the copy
    private static (Part Copy, double X, double Y) CopyOf(Part box, string kind) => kind switch
    {
        "move" => (Placement.Translation(30, 0, 0) * box, 50, -5),
        "transform" => (box.Mirrored(Frame3D.YZ), -20, -5),
        "rotate" => (box.Rotated(Axis3D.ZAxis, Angle.FromDegrees(180), transformGeometry: true), -20, 5),
        "mirror" => (Ops.Mirror(box, Frame3D.YZ), -20, -5),
        _ => ((new PlacementList(new Point3D(0, 0, 0), new Point3D(30, 0, 0)) * box)[1], 50, -5),
    };

    // The edge along a part's top at (x, y)
    private static Edge TopEdge(Part p, double x, double y) =>
        p.Edges().Single(e => Near(e.Center().X, x) && Near(e.Center().Y, y) && Near(e.Center().Z, 5));

    // The edge along the front of a part's top, at x
    private static Edge FrontTop(Part p, double x) => TopEdge(p, x, -5);

    [Theory]
    [InlineData("move")]
    [InlineData("transform")]
    [InlineData("rotate")]
    [InlineData("mirror")]
    [InlineData("pattern")]
    public void EveryKindOfCopyAskedOfTheEarlierObjectStandsForItsOriginal(string kind)
    {
        // The first half of the rule: asked of the object copied, a round on the copy's edge is derived from the original's
        // edge, through the copy, and its parent is the original's edge; the copy's own faces are the original's placed
        // again, never derived from them, and are found by who made them
        Part box = Placement.Translation(20, 0, 0) * new Box(10, 10, 10);
        var (copy, x, y) = CopyOf(box, kind);
        var edge = FrontTop(box, 20);
        var image = TopEdge(copy, x, y);
        var rounded = Ops.Fillet(copy, [image], 1).Value;
        var round = rounded.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
        Assert.True(round.AsShape().IsSame(Assert.Single(rounded.FacesDerivedFrom([edge], box).Value)));
        Assert.True(round.AsShape().IsSame(Assert.Single(rounded.FacesDerivedFrom([edge], box, directly: true).Value)));
        Assert.True(edge.AsShape().IsSame(Assert.Single(rounded.ParentsOf(round, box).Value)));
        Assert.True(image.AsShape().IsSame(Assert.Single(rounded.ParentsOf(round, copy).Value)));
        // Trace finds the image's original where the copy is still the box's step's (a move or a transformation); a pattern
        // and Ops.Mirror made their copies, which are found by who made them instead
        var traced = copy.Trace(image, box);
        Succeeds(traced);
        if (kind is "pattern" or "mirror")
            Assert.Empty(traced.Value);
        else
            Assert.True(edge.AsShape().IsSame(Assert.Single(traced.Value)));
        foreach (var face in box.Faces())
            Assert.Empty(copy.FacesDerivedFrom([face], box).Value);
        foreach (var face in copy.Faces())
            Assert.Empty(copy.ParentsOf(face, box).Value);
        Assert.Equal(6, copy.FacesMadeBy(box, MadeByIncluding.Copies).Value.Count);
    }

    [Theory]
    [InlineData("move")]
    [InlineData("transform")]
    [InlineData("rotate")]
    [InlineData("mirror")]
    [InlineData("pattern")]
    public void EveryKindOfCopyAskedOfAJoinWithItsOriginalIsItsOwn(string kind)
    {
        // The second half: asked of the join that holds the box and its copy, the copy's sub-shapes are its own, so a round
        // on the copy's edge is the copy's edge's, not the box's; and asked of the box, made before the copy, it is still on
        // the box's edge placed again. Each edge of the join rounded, both rounds are told apart
        Part box = Placement.Translation(20, 0, 0) * new Box(10, 10, 10);
        var (copy, x, y) = CopyOf(box, kind);
        Part joined = box + copy;
        var onCopy = Ops.Fillet(joined, [TopEdge(joined, x, y)], 1).Value;
        var round = onCopy.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
        Assert.Empty(onCopy.FacesDerivedFrom([FrontTop(joined, 20)], joined).Value);
        Assert.True(round.AsShape().IsSame(Assert.Single(onCopy.FacesDerivedFrom([TopEdge(joined, x, y)], joined).Value)));
        Assert.True(TopEdge(joined, x, y).AsShape().IsSame(Assert.Single(onCopy.ParentsOf(round, joined).Value)));
        Assert.True(round.AsShape().IsSame(Assert.Single(onCopy.FacesDerivedFrom([FrontTop(box, 20)], box).Value)));
        Assert.True(FrontTop(box, 20).AsShape().IsSame(Assert.Single(onCopy.ParentsOf(round, box).Value)));
        Assert.True(TopEdge(copy, x, y).AsShape().IsSame(Assert.Single(onCopy.ParentsOf(round, copy).Value)));
        // The join's own edges are the box's and the copy's: none derived from the other
        foreach (var e in joined.Edges())
            Assert.Empty(joined.ParentsOf(e, joined).Value);

        var both = Ops.Fillet(joined, [FrontTop(joined, 20), TopEdge(joined, x, y)], 1).Value;
        var rounds = both.Faces().Where(f => f.GeometryKind == GeometryKind.Cylinder).ToList();
        var mine = rounds.Single(f => Near(f.Center().X, 20, 1));
        var theirs = rounds.Single(f => Near(f.Center().X, x, 1));
        Assert.True(mine.AsShape().IsSame(Assert.Single(both.FacesDerivedFrom([FrontTop(joined, 20)], joined).Value)));
        Assert.True(theirs.AsShape().IsSame(Assert.Single(both.FacesDerivedFrom([TopEdge(joined, x, y)], joined).Value)));
        Assert.Equal(2, both.FacesDerivedFrom([FrontTop(box, 20)], box).Value.Count);
        // Asked of the copy, only its own round. A move keeps its original's lineage, so which of the two the join was made
        // through isn't kept, and asked of the moved copy, the box's own round is loud, never taken for the copy's or left
        // out quietly (decision 2759); every other copy has a lineage of its own
        var ofCopy = both.FacesDerivedFrom([TopEdge(copy, x, y)], copy);
        if (kind == "move")
            Assert.Equal(ModelingDiagnostics.DerivationAmbiguous, ofCopy.Error!.Code);
        else
            Assert.True(theirs.AsShape().IsSame(Assert.Single(ofCopy.Value)));
    }

    [Fact]
    public void APatternOfAPatternsCopiesIsAnImageThroughEach()
    {
        // A row of two boxes, joined, then that row patterned again and joined: a round on the copy of the copy is on the box's
        // edge, asked of the box; on the row's second box's edge, asked of the row; and on its own edge, asked of the last
        // join. Asked of the first copy of either pattern, it is another copy's, so none
        Part box = new Box(10, 10, 10);
        var row = new PlacementList(new Point3D(0, 0, 0), new Point3D(30, 0, 0)) * box;
        Part joinedRow = row[0] + row[1];
        var rows = new PlacementList(new Point3D(0, 0, 0), new Point3D(0, 30, 0)) * joinedRow;
        Part grid = rows[0] + rows[1];
        Edge FrontAt(Part p, double x, double y) =>
            p.Edges().Single(e => Near(e.Center().X, x) && Near(e.Center().Y, y - 5) && Near(e.Center().Z, 5));
        var f = Ops.Fillet(grid, [FrontAt(grid, 30, 30)], 1).Value;
        var round = f.Faces().Single(face => face.GeometryKind == GeometryKind.Cylinder);
        Assert.True(round.AsShape().IsSame(Assert.Single(f.FacesDerivedFrom([FrontAt(box, 0, 0)], box).Value)));
        Assert.True(FrontAt(box, 0, 0).AsShape().IsSame(Assert.Single(f.ParentsOf(round, box).Value)));
        Assert.True(FrontAt(row[1], 30, 0).AsShape().IsSame(Assert.Single(f.ParentsOf(round, row[1]).Value)));
        Assert.Empty(f.ParentsOf(round, row[0]).Value);
        Assert.True(FrontAt(joinedRow, 30, 0).AsShape().IsSame(Assert.Single(f.ParentsOf(round, joinedRow).Value)));
        Assert.Empty(f.FacesDerivedFrom([FrontAt(joinedRow, 0, 0)], joinedRow).Value);
        Assert.True(FrontAt(rows[1], 30, 30).AsShape().IsSame(Assert.Single(f.ParentsOf(round, rows[1]).Value)));
        Assert.Empty(f.ParentsOf(round, rows[0]).Value);
        Assert.True(FrontAt(grid, 30, 30).AsShape().IsSame(Assert.Single(f.ParentsOf(round, grid).Value)));
        foreach (var (x, y) in new[] { (0.0, 0.0), (30.0, 0.0), (0.0, 30.0) })
            Assert.Empty(f.FacesDerivedFrom([FrontAt(grid, x, y)], grid).Value);
        // Every box of the grid is a copy of the box, found by who made it; none of its faces is derived from the box's
        Assert.Equal(24, grid.FacesMadeBy(box, MadeByIncluding.Copies).Value.Count);
        Assert.Empty(grid.FacesDerivedFrom(box.Faces(), box).Value);
    }

    [Fact]
    public void AMirrorOfAPatternsCopyIsAnImageThroughBoth()
    {
        // A pattern's second copy mirrored by Ops.Mirror and rounded, then joined beside the pattern's copies: asked of the box,
        // of the copy mirrored or of the mirror, the round is on that object's edge; asked of the other copy or of the join
        // holding the copy beside its mirror, the round is the mirror's alone
        Part box = new Box(10, 10, 10);
        var copies = new PlacementList(new Point3D(0, 0, 0), new Point3D(30, 0, 0)) * box;
        var mirrored = Ops.Mirror(copies[1], Frame3D.YZ);
        Edge FrontAt(Part p, double x) => p.Edges().Single(e => Near(e.Center().X, x) && Near(e.Center().Y, -5) && Near(e.Center().Z, 5));
        Part all = copies[0] + copies[1] + mirrored;
        var f = Ops.Fillet(all, [FrontAt(all, -30)], 1).Value;
        var round = f.Faces().Single(face => face.GeometryKind == GeometryKind.Cylinder);
        Assert.True(FrontAt(box, 0).AsShape().IsSame(Assert.Single(f.ParentsOf(round, box).Value)));
        Assert.True(FrontAt(copies[1], 30).AsShape().IsSame(Assert.Single(f.ParentsOf(round, copies[1]).Value)));
        Assert.True(FrontAt(mirrored, -30).AsShape().IsSame(Assert.Single(f.ParentsOf(round, mirrored).Value)));
        Assert.Empty(f.ParentsOf(round, copies[0]).Value);
        Assert.True(FrontAt(all, -30).AsShape().IsSame(Assert.Single(f.ParentsOf(round, all).Value)));
        Assert.Empty(f.FacesDerivedFrom([FrontAt(all, 30)], all).Value);
        Assert.Empty(f.FacesDerivedFrom([FrontAt(all, 0)], all).Value);
        Assert.True(round.AsShape().IsSame(Assert.Single(f.FacesDerivedFrom([FrontAt(copies[1], 30)], copies[1]).Value)));
        // And a pattern of the mirror: each copy of it an image of the box's, through the mirror and the first pattern
        var again = new PlacementList(new Point3D(0, 0, 0), new Point3D(0, 30, 0)) * mirrored;
        var g = Ops.Fillet(again[1], [again[1].Edges().Single(e => Near(e.Center().X, -30) && Near(e.Center().Y, 25) && Near(e.Center().Z, 5))], 1).Value;
        var gRound = g.Faces().Single(face => face.GeometryKind == GeometryKind.Cylinder);
        Assert.True(FrontAt(box, 0).AsShape().IsSame(Assert.Single(g.ParentsOf(gRound, box).Value)));
        Assert.True(FrontAt(mirrored, -30).AsShape().IsSame(Assert.Single(g.ParentsOf(gRound, mirrored).Value)));
        Assert.Empty(g.ParentsOf(gRound, again[0]).Value);
    }

    [Fact]
    public void CopiesFusedSoOneSubShapeIsTheImageOfSeveralOriginalsNameThemAll()
    {
        // A box mirrored about its own middle and joined with its mirror: the two are the same solid, so every face and edge
        // of the join is the box's and the image of the box's opposite one, fused. A round on the fused right top edge was
        // made from the box's right edge and from the mirror's copy of its left edge: asked of the box, it is derived from
        // both, and both are its parents, never one of them chosen. Asked of the mirror, only the mirror's edge there
        Part box = new Box(10, 10, 10);
        var mirrored = Ops.Mirror(box, Frame3D.YZ);
        Part fused = box + mirrored;
        Edge TopAt(Part p, double x) => p.Edges().Single(e => Near(e.Center().X, x) && Near(e.Center().Y, 0) && Near(e.Center().Z, 5));
        var f = Ops.Fillet(fused, [TopAt(fused, 5)], 1).Value;
        var round = f.Faces().Single(face => face.GeometryKind == GeometryKind.Cylinder);
        var parents = f.ParentsOf(round, box);
        Succeeds(parents);
        Assert.Equal(2, parents.Value.Count);
        Assert.Contains(parents.Value, p => p.IsSame(TopAt(box, 5)));
        Assert.Contains(parents.Value, p => p.IsSame(TopAt(box, -5)));
        Assert.True(round.AsShape().IsSame(Assert.Single(f.FacesDerivedFrom([TopAt(box, 5)], box).Value)));
        Assert.True(round.AsShape().IsSame(Assert.Single(f.FacesDerivedFrom([TopAt(box, -5)], box).Value)));
        Assert.True(TopAt(mirrored, 5).AsShape().IsSame(Assert.Single(f.ParentsOf(round, mirrored).Value)));
        Assert.Empty(f.FacesDerivedFrom([TopAt(mirrored, -5)], mirrored).Value);
        Assert.True(TopAt(fused, 5).AsShape().IsSame(Assert.Single(f.ParentsOf(round, fused).Value)));
    }

    [Theory]
    [InlineData("mirror")]
    [InlineData("pattern")]
    public void AnEdgeFusedFromACopyAndItsOriginalIsLoudAskedOfTheCopy(string how)
    {
        // A box's two top side edges rounded, then copied onto itself (mirrored about its middle, or a pattern's copy where it
        // stands) and joined with the copy: each spring edge (where a round meets the top) is the rounded box's fused with the
        // copy's. Its links say what each was derived from, but not which link came with which of the two placements fused, so
        // asked of the copy about the copy's top, the answer is ambiguous, naming what it might be, never one chosen. Asked of
        // the rounded box, or of the box, made before the copy, every parent is named
        Part box = new Box(10, 10, 10);
        Edge TopAt(Part p, double x) => p.Edges().Single(e => Near(e.Center().X, x) && Near(e.Center().Y, 0) && Near(e.Center().Z, 5));
        Face Top(Part p) => p.Faces().Single(f => f.GeometryKind == GeometryKind.Plane && Near(f.Center().Z, 5));
        var rounded = Ops.Fillet(box, [TopAt(box, 5), TopAt(box, -5)], 1).Value;
        Part copy = how == "mirror" ? Ops.Mirror(rounded, Frame3D.YZ) : (new PlacementList(new Point3D(0, 0, 0), new Point3D(0, 0, 0)) * rounded)[1];
        Part fused = rounded + copy;
        var springs = fused.Edges().Where(e => e.GeometryKind == GeometryKind.Line && Near(e.Center().Z, 5) && Near(Math.Abs(e.Center().X), 4)).ToList();
        Assert.Equal(2, springs.Count);

        var ofCopy = fused.EdgesDerivedFrom([Top(copy)], copy);
        Assert.Equal(ModelingDiagnostics.DerivationAmbiguous, ofCopy.Error!.Code);
        Assert.All(springs, e => Assert.Contains(ofCopy.Error.Shapes, x => x.IsSame(e)));
        foreach (var spring in springs)
        {
            Assert.Equal(ModelingDiagnostics.DerivationAmbiguous, fused.ParentsOf(spring, copy).Error!.Code);
            Assert.True(Top(box).AsShape().IsSame(Assert.Single(fused.ParentsOf(spring, box).Value)));
            // The rounded box's round beside it and its top; mirrored, the round on the other side too, as the mirror's copy
            // of the other spring edge stands for that one
            var parents = fused.ParentsOf(spring, rounded).Value;
            Assert.Contains(parents, x => x.IsSame(Top(rounded)));
            Assert.Equal(how == "mirror" ? 3 : 2, parents.Count);
        }
        Assert.Equal(2, fused.EdgesDerivedFrom([Top(rounded)], rounded).Value.Count);
        Assert.Equal(2, fused.EdgesDerivedFrom([Top(box)], box).Value.Count);
    }

    // ---- through transformations of a step, and copies of derived sub-shapes ----

    [Theory]
    [InlineData("mirror")]
    [InlineData("clean")]
    [InlineData("rotate")]
    public void ARoundOnATransformedPartIsDerivedFromTheEdgeBeforeTheTransformation(string how)
    {
        // A transformation keeps the step, and each sub-shape the same one, so what is made from its edge after is derived
        // from the edge as it was before
        Part box = new Box(20, 10, 10);
        Part moved = how switch
        {
            "mirror" => box.Mirrored(Frame3D.YZ.Offset(30)),
            "clean" => box.Clean(),
            _ => box.Rotated(Axis3D.ZAxis, Angle.FromDegrees(30), transformGeometry: true),
        };
        var edge = box.Edges().First(e => Near(e.Center().Z, 5));
        // Its image after the transformation, found as Trace finds it
        var image = moved.Edges().Single(e => moved.Trace(e, box).Value.Any(b => b.IsSame(edge)));
        var rounded = Ops.Fillet(moved, [image], 1).Value;
        var derived = rounded.FacesDerivedFrom([edge], box);
        Succeeds(derived);
        Assert.Single(derived.Value);
        // The transformed object's edge is the box's: none derived from it there
        Assert.Empty(moved.FacesDerivedFrom([edge], box).Value);
    }

    [Fact]
    public void APatternsCopiesOfAnExtrusionAreDerivedFromTheSketchAsTheExtrusionIs()
    {
        // Each copy's side face is the extrusion's side placed again, so it is derived from the arc as the extrusion's is,
        // in one generation; it isn't derived from the extrusion's side (until 28 November 2026 it was, and from the arc only
        // two generations back)
        var sketch = Slot();
        var arc = ArcOf(sketch);
        Part part = Ops.Extrude(sketch, 5).Value;
        var copies = new GridPlacements(40, 1, 2, 1) * part;
        Part both = copies[0] + copies[1];
        var direct = both.FacesDerivedFrom([arc], sketch, directly: true);
        Succeeds(direct);
        Assert.Equal(2, direct.Value.Count);
        Assert.All(direct.Value, f => Assert.Equal(GeometryKind.Cylinder, f.GeometryKind));
        Assert.Equal(2, both.FacesDerivedFrom([arc], sketch).Value.Count);
        var side = part.FacesDerivedFrom([arc], sketch).Value.Single();
        Assert.Empty(both.FacesDerivedFrom([side], part).Value);
        // Each copy's side has the arc for its parent, asked of the sketch
        foreach (var face in direct.Value)
            Assert.True(arc.AsShape().IsSame(Assert.Single(both.ParentsOf(face, sketch).Value)));
    }

    [Fact]
    public void ARevolvedAndASweptSketchsFacesAreDerivedFromItsEdges()
    {
        var profile = Placement.Translation(10, 0) * new Rectangle(4, 6);
        var revolved = Ops.Revolve(profile, Axis3D.YAxis, Angle.FromDegrees(360)).Value;
        foreach (var edge in profile.Edges())
            Assert.Single(revolved.FacesDerivedFrom([edge], profile, directly: true).Value);
        var square = new Rectangle(4, 4);
        var swept = Ops.Sweep(square, new Line(new Point3D(0, 0, 0), new Point3D(0, 0, 12))).Value.Shape;
        foreach (var edge in square.Edges())
            Assert.Single(swept.FacesDerivedFrom([edge], square, directly: true).Value);
    }

    [Fact]
    public void AStepMadeAfterOneThatDidntSayIsntHiddenByIt()
    {
        // The fillet's new edges are named nowhere, so they hide what was made before the fillet; a boss made after it, and
        // joined on, can't be among what the fillet was given, so its edges are answered for
        Part box = new Box(40, 40, 10);
        var rounded = Ops.Fillet(box, box.Edges().Where(e => Near(e.Center().Z, 5)).ToList(), 1).Value;
        var sketch = Placement.Translation(0, 0, 5) * new Rectangle(10, 10);
        var boss = Ops.Extrude(sketch, 5).Value;
        var joined = rounded + boss;
        var fromSketch = joined.EdgesDerivedFrom(sketch.Edges(), sketch, directly: true);
        Succeeds(fromSketch);
        Assert.Equal(4, fromSketch.Value.Count);   // each edge's far edge; the near edges are the sketch's own, kept
        Assert.False(joined.EdgesDerivedFrom([box.Edges()[0]], box).IsSuccess);
    }

    [Fact]
    public void OfTwoMovedCopiesJoinedOnlyTheOneRoundedIsItsParent()
    {
        // A move makes a copy, told apart from the original by its own mark (decision 2759, round 4): only one copy's edge
        // is rounded, and asked of the join or of either copy, the round is that one's and never the other's
        Part a = new Box(10, 10, 10);
        var b = Placement.Translation(30, 0, 0) * a;
        Part joined = a + b;
        var edgeA = joined.Edges().Single(e => Near(e.Center().X, 0) && Near(e.Center().Y, -5) && Near(e.Center().Z, 5));
        var edgeB = joined.Edges().Single(e => Near(e.Center().X, 30) && Near(e.Center().Y, -5) && Near(e.Center().Z, 5));
        var rounded = Ops.Fillet(joined, [edgeA], 1).Value;
        var round = Assert.Single(rounded.FacesDerivedFrom([edgeA], joined).Value);
        Assert.Empty(rounded.FacesDerivedFrom([edgeB], joined).Value);
        Assert.True(edgeA.AsShape().IsSame(Assert.Single(rounded.ParentsOf(round, joined).Value)));
        var aEdge = a.Edges().Single(e => Near(e.Center().Y, -5) && Near(e.Center().Z, 5));
        var bEdge = b.Edges().Single(e => Near(e.Center().Y, -5) && Near(e.Center().Z, 5));
        Assert.True(aEdge.AsShape().IsSame(Assert.Single(rounded.ParentsOf(round, a).Value)));
        Assert.Empty(rounded.ParentsOf(round, b).Value);
        Assert.Single(rounded.FacesDerivedFrom([aEdge], a).Value);
        Assert.Empty(rounded.FacesDerivedFrom([bEdge], b).Value);
    }

    [Fact]
    public void OfAnEdgeSplitInTwoOnlyThePieceRoundedIsItsParent()
    {
        // The reviewer's case: a slot cut across a block splits its top front edge in two; only one piece is rounded
        Part block = new Box(40, 20, 10);
        var cut = block - Placement.Translation(0, 0, 5) * new Box(4, 40, 4);
        var pieces = cut.Edges().Where(e => Near(e.Center().Y, -10) && Near(e.Center().Z, 5)).OrderBy(e => e.Center().X).ToList();
        Assert.Equal(2, pieces.Count);
        var rounded = Ops.Fillet(cut, [pieces[0]], 1).Value;
        var round = Assert.Single(rounded.FacesDerivedFrom([pieces[0]], cut).Value);
        Assert.Empty(rounded.FacesDerivedFrom([pieces[1]], cut).Value);
        Assert.True(pieces[0].AsShape().IsSame(Assert.Single(rounded.ParentsOf(round, cut).Value)));
        // Asked of the block, whose edge both pieces are, the round on a piece of it is derived from it
        var whole = block.Edges().Single(e => Near(e.Center().Y, -10) && Near(e.Center().Z, 5));
        Assert.True(round.AsShape().IsSame(Assert.Single(rounded.FacesDerivedFrom([whole], block).Value)));
        Assert.True(whole.AsShape().IsSame(Assert.Single(rounded.ParentsOf(round, block).Value)));
        // And through a step between (an unrelated hole), and a clean, the pieces are still told apart
        var holed = cut - Placement.Translation(15, 0, 0) * new Cylinder(2, 20);
        var later = Ops.Fillet(holed, [holed.Edges().Single(e => Near(e.Center().Y, -10) && Near(e.Center().Z, 5) && e.Center().X < 0)], 1).Value.Clean();
        Assert.Single(later.FacesDerivedFrom([pieces[0]], cut).Value);
        Assert.Empty(later.FacesDerivedFrom([pieces[1]], cut).Value);
    }

    [Fact]
    public void AChamfersAndAShellsNewEdgesBesideOldFacesAreWhereTheyMeet()
    {
        // The rule's neighbours: each edge of exactly two faces, one new and one not, from both; one of two new faces, loud
        var box = new Box(20, 20, 20);
        var edge = box.Edges().First(e => Near(e.Center().Z, 10));
        var chamfered = Ops.Chamfer(box, [edge], 2).Value;
        var face = chamfered.FacesDerivedFrom([edge], box).Value.Single();
        foreach (var e in face.Edges().Where(e => e.GeometryKind == GeometryKind.Line && Near(e.Length, edge.Length)))
        {
            var parents = chamfered.ParentsOf(e, chamfered, DerivationKind.BetweenShapes);
            Succeeds(parents);
            Assert.Equal(2, parents.Value.Count);
            Assert.Contains(parents.Value, p => p.IsSame(face));
        }
        var shell = Ops.Offset(box, -2, new ModelOffsetOptions { Openings = [box.Faces().Single(f => Near(f.Center().Z, 10))] }).Value;
        // Where the inner front wall meets the rim, the kernel names the edge as made from the box's top front edge, so the
        // rule isn't needed there: what the kernel says comes first
        var rimEdge = shell.Edges().Single(e => Near(e.Center().Z, 10) && Near(e.Center().Y, -8));
        var topFront = box.Edges().Single(e => Near(e.Center().Z, 10) && Near(e.Center().Y, -10));
        var atRim = shell.ParentsOf(rimEdge, box);
        Succeeds(atRim);
        Assert.True(topFront.AsShape().IsSame(Assert.Single(atRim.Value)));
        // Where it meets the floor, both new: unrecorded
        var floorEdge = shell.Edges().Single(e => Near(e.Center().Z, -8) && Near(e.Center().Y, -8));
        var atFloor = shell.ParentsOf(floorEdge, box);
        if (!atFloor.IsSuccess)
            Assert.Equal(ModelingDiagnostics.DerivationUnrecorded, atFloor.Error!.Code);
    }

    [Theory]
    [InlineData(-1.0)]
    [InlineData(1.0)]
    public void AnExactTaperShellsMakersAreRecordedAndItsNewWallsDerivationIsLoud(double thickness)
    {
        // K3f's exact shell of a tapered extrusion (the taper less, or more, its sides moved by the thickness, by a Boolean):
        // its record names the taper's walls and caps it keeps, so made-by answers, the shell's new walls its own; they come
        // from a region the record has as no input, so what each was derived from isn't said, and asked, the answer is loud
        // (decision 2760)
        var taper = Ops.Extrude(new Rectangle(20, 10), 10, new ModelExtrudeOptions { Taper = Angle.FromDegrees(5) }).Value;
        var top = taper.Faces().Single(f => Near(f.Center().Z, 10, 1e-6));
        var shell = Ops.Offset(taper, thickness, new ModelOffsetOptions { Openings = [top] }).Value;
        var own = shell.FacesMadeBy(shell);
        Succeeds(own);
        var walls = taper.Faces().Where(f => !Near(f.Center().Z, 10, 1e-6)).ToList();
        var derived = shell.FacesDerivedFrom(walls, taper, directly: true);
        if (thickness < 0)
        {
            // Inwards, built exactly: the four inner walls and the floor
            Assert.Equal(5, own.Value.Count);
            Assert.False(derived.IsSuccess);
            Assert.Equal(ModelingDiagnostics.DerivationUnrecorded, derived.Error!.Code);
        }
        else
        {
            // Outwards with the arc join, the kernel's offset builds it (K3f leaves that to it): every new face named, the
            // rim the shell's and derived from the opening (decision 2758)
            Succeeds(derived);
            Assert.Contains(own.Value, f => Near(f.Center().Z, 10, 1e-6));
            Assert.Contains(shell.FacesDerivedFrom([top], taper, directly: true).Value, f => Near(f.Center().Z, 10, 1e-6));
        }
    }

    [Fact]
    public void APatternKeepsNothingOfItsSourceOnceOnlyItsResultIsHeld()
    {
        // A pattern's copies keep their source's keys and derivations as a move does, nothing of the source's lineage, so a
        // part made from the copies, held alone, lets the source's lineage and the copies' go (decision 2761)
        // Made on a thread of its own, started and joined in a method of its own, so neither this one's stack nor the thread,
        // nor what flowed into it, can keep what it made
        var (lineages, final) = OnAThreadOfItsOwn();
        for (int i = 0; i < 3; i++)
        {
            GC.Collect();
            GC.WaitForPendingFinalizers();
        }
        Assert.All(lineages, l => Assert.False(l.IsAlive));
        Succeeds(final.FacesMadeBy(final));
        Assert.Equal(12, final.Faces().Count);
    }

    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    private static (WeakReference[] Lineages, Part Final) OnAThreadOfItsOwn()
    {
        (WeakReference[] Lineages, Part Final) made = default;
        var thread = new Thread(() => made = Patterned());
        thread.Start();
        thread.Join();
        return made;
    }

    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    private static (WeakReference[] Lineages, Part Final) Patterned()
    {
        Part box = new Box(10, 10, 10);
        var copies = new GridPlacements(30, 1, 2, 1) * box;
        Part final = copies[0] + copies[1];
        // Asked once while the source is held, so whatever the copies read of it has been read
        Assert.Empty(final.FacesDerivedFrom([box.Faces()[0]], box).Value);
        Assert.Equal(12, final.FacesMadeBy(box, MadeByIncluding.Copies).Value.Count);
        return ([new WeakReference(box.Lineage), new WeakReference(copies[0].Lineage), new WeakReference(copies[1].Lineage)], final);
    }

    [Fact]
    public void ACopiedPartWithAHistoryKeepsNothingOfItOnceOnlyTheJoinIsHeld()
    {
        // The case the primitive above can't test: a source with a history of its own (a holed box, rounded), patterned,
        // one copy mirrored by Ops.Mirror and moved, and joined. A copy keeps its source's keys and derivations, never its
        // lineage or its geometry, so with only the join held, the source's lineage, the raw part's, the copies' and the
        // mirror's go, and so does the geometry each held (decision 2761)
        var (lineages, shapes, final) = APartWithAHistoryCopiedOnAThreadOfItsOwn();
        for (int i = 0; i < 3; i++)
        {
            GC.Collect();
            GC.WaitForPendingFinalizers();
        }
        Assert.All(lineages, l => Assert.False(l.Ref.IsAlive, $"{l.Name}'s lineage is still held"));
        Assert.All(shapes, s => Assert.False(s.Ref.TryGetShape(out _), $"{s.Name}'s geometry is still held"));
        Succeeds(final.FacesMadeBy(final));
        Assert.NotEmpty(final.Faces());
    }

    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    private static ((string Name, WeakReference Ref)[] Lineages, (string Name, WeakShape Ref)[] Shapes, Part Final) APartWithAHistoryCopiedOnAThreadOfItsOwn()
    {
        ((string, WeakReference)[], (string, WeakShape)[], Part) made = default;
        var thread = new Thread(() => made = APartWithAHistoryCopied());
        thread.Start();
        thread.Join();
        return made;
    }

    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.NoInlining)]
    private static ((string, WeakReference)[], (string, WeakShape)[], Part) APartWithAHistoryCopied()
    {
        Part raw = new Box(10, 10, 10) - new Cylinder(1, 20);
        Part source = Ops.Fillet(raw, [raw.Edges().Single(e => Near(e.Center().Y, -5) && Near(e.Center().Z, 5) && e.GeometryKind == GeometryKind.Line)], 1).Value;
        var copies = new GridPlacements(30, 1, 2, 1) * source;
        var mirrored = Ops.Mirror(copies[1], Frame3D.XZ);
        var moved = Placement.Translation(0, 40, 0) * mirrored;
        Part final = copies[0] + moved;
        // Asked while all are held, so whatever is read when asked has been read
        Succeeds(final.FacesDerivedFrom(source.Edges(), source));
        Succeeds(final.FacesDerivedFrom(raw.Edges(), raw));
        Succeeds(final.FacesMadeBy(source, MadeByIncluding.Copies | MadeByIncluding.Generated));
        Succeeds(final.ParentsOf(final.Faces()[0], source));
        return ([("raw", new WeakReference(raw.Lineage)), ("source", new WeakReference(source.Lineage)),
                 ("first copy", new WeakReference(copies[0].Lineage)), ("second copy", new WeakReference(copies[1].Lineage)),
                 ("mirror", new WeakReference(mirrored.Lineage))],
                [("raw", new WeakShape(raw.Shape)), ("source", new WeakShape(source.Shape)), ("second copy", new WeakShape(copies[1].Shape)),
                 ("mirror", new WeakShape(mirrored.Shape))],
                final);
    }

    [Fact]
    public void ACopyRoundedFirstThenJoinedBesideTheOriginalIsNotTheOriginal()
    {
        // The reviewer's R1: b, a moved copy of a, has its edge rounded, then is joined beside a, whose own edge is rounded
        // too. Each round is its own copy's, asked of the join or the copies; asked of a, made before the copy, b's round is
        // on a's edge moved, an image of it, as a pattern's copy's would be (decision 2759, round 6)
        Part a = new Box(10, 10, 10);
        var b = Placement.Translation(30, 0, 0) * a;
        Edge Front(Part p) => p.Edges().Single(e => Near(e.Center().Y, -5) && Near(e.Center().Z, 5));
        var fb = Ops.Fillet(b, [Front(b)], 1).Value;
        Part j = a + fb;
        var roundB = j.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
        Assert.Empty(j.ParentsOf(roundB, j).Value);
        Assert.Empty(j.FacesDerivedFrom([j.Edges().Single(e => Near(e.Center().X, 0) && Near(e.Center().Y, -5) && Near(e.Center().Z, 5))], j).Value);
        Assert.True(Front(b).AsShape().IsSame(Assert.Single(j.ParentsOf(roundB, b).Value)));
        Assert.True(Front(a).AsShape().IsSame(Assert.Single(j.ParentsOf(roundB, a).Value)));
        // a's own edge rounded too
        var aEdgeInJ = j.Edges().Single(e => Near(e.Center().X, 0) && Near(e.Center().Y, -5) && Near(e.Center().Z, 5));
        var both = Ops.Fillet(j, [aEdgeInJ], 1).Value;
        var roundA = both.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder && f.Center().X < 15);
        var roundB2 = both.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder && f.Center().X > 15);
        Assert.Equal(2, both.FacesDerivedFrom([Front(a)], a).Value.Count);
        Assert.True(roundA.AsShape().IsSame(Assert.Single(both.FacesDerivedFrom([aEdgeInJ], j).Value)));
        Assert.True(roundB2.AsShape().IsSame(Assert.Single(both.FacesDerivedFrom([Front(b)], b).Value)));
        Assert.True(aEdgeInJ.AsShape().IsSame(Assert.Single(both.ParentsOf(roundA, j).Value)));
        Assert.True(Front(a).AsShape().IsSame(Assert.Single(both.ParentsOf(roundA, a).Value)));
        Assert.Empty(both.ParentsOf(roundA, b).Value);
    }

    [Fact]
    public void ACopyOnceBesideItsOriginalIsNotItThoughTheOriginalIsCutAway()
    {
        // The reviewer's R8: a box and its moved copy joined, the copy's edge rounded, then a's half cut away. Asked of the
        // join, the round is the copy's, never a's, whatever is cut later; asked of a, made before the copy, it is on a's edge
        // moved
        Part a = new Box(10, 10, 10);
        Part b = Placement.Translation(30, 0, 0) * a;
        Part j = a + b;
        Edge FrontAt(Part p, double x) => p.Edges().Single(e => Near(e.Center().X, x) && Near(e.Center().Y, -5) && Near(e.Center().Z, 5));
        var f = Ops.Fillet(j, [FrontAt(j, 30)], 1).Value;
        Part j2 = f - new Box(14, 14, 14);
        var round = j2.Faces().Single(face => face.GeometryKind == GeometryKind.Cylinder);
        Assert.Empty(j2.FacesDerivedFrom([FrontAt(j, 0)], j).Value);
        Assert.True(round.AsShape().IsSame(Assert.Single(j2.FacesDerivedFrom([FrontAt(j, 30)], j).Value)));
        Assert.True(FrontAt(j, 30).AsShape().IsSame(Assert.Single(j2.ParentsOf(round, j).Value)));
        Assert.True(round.AsShape().IsSame(Assert.Single(j2.FacesDerivedFrom([FrontAt(a, 0)], a).Value)));
        Assert.True(FrontAt(b, 30).AsShape().IsSame(Assert.Single(j2.ParentsOf(round, b).Value)));
    }

    [Fact]
    public void APieceIsNotTakenForTheWholeItWasSplitFrom()
    {
        // The reviewer's R9: the boss's section circle is derived from the plate's whole top; a later slot splits the top, so
        // asked about either piece, which one it lies on isn't recorded: loud, never the circle given as the right piece's
        Part plate = new Box(60, 40, 10);
        var boss = Placement.Translation(-15, 0, 0) * Ops.Extrude(new Circle(4), 10).Value;
        Part joined = plate + boss;
        Part cut = joined - Placement.Translation(10, 0, 5) * new Box(4, 60, 4);
        var tops = cut.Faces().Where(face => Near(face.Center().Z, 5) && face.GeometryKind == GeometryKind.Plane).OrderBy(face => face.Center().X).ToList();
        Assert.Equal(2, tops.Count);
        var circle = cut.Edges().Single(e => e.GeometryKind == GeometryKind.Circle && Near(e.Center().Z, 5));
        foreach (var top in tops)
            Assert.Equal(ModelingDiagnostics.DerivationAmbiguous, cut.EdgesDerivedFrom([top], cut).Error!.Code);
        Assert.Equal(ModelingDiagnostics.DerivationAmbiguous, cut.ParentsOf(circle, cut).Error!.Code);
        var rounded = Ops.Fillet(cut, [circle], 1).Value;
        Assert.Equal(ModelingDiagnostics.DerivationAmbiguous, rounded.FacesDerivedFrom([tops[^1]], cut).Error!.Code);
        // Asked of the object before the split, the whole: derived
        var wholeTop = joined.Faces().Single(face => Near(face.Center().Z, 5) && face.GeometryKind == GeometryKind.Plane);
        Assert.Contains(cut.EdgesDerivedFrom([wholeTop], joined).Value, e => e.AsShape().IsSame(circle));
        // And a piece's child asked of the whole it was split from is the whole's
        Part box = new Box(40, 20, 10);
        Part slotted = box - Placement.Translation(0, 0, 5) * new Box(4, 40, 4);
        var piece = slotted.Edges().Where(e => Near(e.Center().Y, -10) && Near(e.Center().Z, 5)).OrderBy(e => e.Center().X).First();
        var onePiece = Ops.Fillet(slotted, [piece], 1).Value;
        var whole = box.Edges().Single(e => Near(e.Center().Y, -10) && Near(e.Center().Z, 5));
        Assert.Single(onePiece.FacesDerivedFrom([whole], box).Value);
        Assert.True(whole.AsShape().IsSame(Assert.Single(onePiece.ParentsOf(onePiece.Faces().Single(face => face.GeometryKind == GeometryKind.Cylinder), box).Value)));
    }

    [Fact]
    public void WhatWasDerivedMovesWithItsParents()
    {
        // A boss joined on a plate, then the whole joined beside a moved copy of itself: each section circle is derived from
        // its own plate's top, the copy's moved with it, not from the original's
        Part plate = new Box(40, 40, 10);
        Part x = plate + Ops.Extrude(new Circle(4), 10).Value;
        Part j = x + Placement.Translation(100, 0, 0) * x;
        var tops = j.Faces().Where(face => Near(face.Center().Z, 5) && face.GeometryKind == GeometryKind.Plane).OrderBy(face => face.Center().X).ToList();
        var circles = j.Edges().Where(e => e.GeometryKind == GeometryKind.Circle && Near(e.Center().Z, 5)).OrderBy(e => e.Center().X).ToList();
        Assert.True(circles[0].AsShape().IsSame(Assert.Single(j.EdgesDerivedFrom([tops[0]], j).Value)));
        Assert.True(circles[1].AsShape().IsSame(Assert.Single(j.EdgesDerivedFrom([tops[1]], j).Value)));
        Assert.Contains(j.ParentsOf(circles[1], j).Value, p => p.IsSame(tops[1]));
        Assert.DoesNotContain(j.ParentsOf(circles[1], j).Value, p => p.IsSame(tops[0]));
        // A rounded box's copies, with the original or without: asked of the box, each round is on its edge or an image of it.
        // Asked of the rounded box, joined with its copy, only its own round
        Part a = new Box(10, 10, 10);
        var edge = a.Edges().Single(e => Near(e.Center().X, 0) && Near(e.Center().Y, -5) && Near(e.Center().Z, 5));
        var rounded = Ops.Fillet(a, [edge], 1).Value;
        Part twoCopies = Placement.Translation(30, 0, 0) * rounded + Placement.Translation(60, 0, 0) * rounded;
        Assert.Equal(2, twoCopies.FacesDerivedFrom([edge], a).Value.Count);
        Part beside = rounded + Placement.Translation(30, 0, 0) * rounded;
        Assert.Equal(2, beside.FacesDerivedFrom([edge], a).Value.Count);
        var inJoin = beside.Faces().Where(f => f.GeometryKind == GeometryKind.Cylinder).OrderBy(f => f.Center().X).ToList();
        Assert.True(edge.AsShape().IsSame(Assert.Single(beside.ParentsOf(inJoin[1], a).Value)));
    }

    [Fact]
    public void CopiesThatMeetOnlyThroughWhatWasMadeFromThemAnswerAsThoughTheyMet()
    {
        // The reviewer's R13: a sketch and its moved copy each extruded, their caps cut away so no key of either is left in
        // the other's, then joined. Asked of the sketch, both sides are on its edge, the copy's moved, whether the caps were
        // cut or not: nothing depends on what met in the join (decision 2759, round 6)
        var s = new Rectangle(10, 10);
        var s2 = Placement.Translation(30, 0, 0) * s;
        var edge = s.Edges().OrderBy(e => e.Center().Y).First();
        Part e1 = Ops.Extrude(s, 5).Value;
        Part e2 = Ops.Extrude(s2, 5).Value;
        Part kept = e1 + e2;
        Part cut = (e1 - new Box(20, 20, 2)) + (e2 - Placement.Translation(30, 0, 0) * new Box(20, 20, 2));
        Assert.Equal(2, kept.FacesDerivedFrom([edge], s).Value.Count);
        Assert.Equal(2, cut.FacesDerivedFrom([edge], s).Value.Count);
        var upper = cut.Faces().Single(f => Near(f.Center().X, 30) && Near(f.Center().Y, -5));
        Assert.True(edge.AsShape().IsSame(Assert.Single(cut.ParentsOf(upper, s).Value)));
        Assert.True(Near(Assert.Single(cut.ParentsOf(upper, s2).Value).Center().X, 30));
        // Asked of the copy, only its own side
        var copyEdge = s2.Edges().OrderBy(e => e.Center().Y).First();
        Assert.True(upper.AsShape().IsSame(Assert.Single(cut.FacesDerivedFrom([copyEdge], s2).Value)));
    }

    [Fact]
    public void ACopyOfACopyIsAnImageOfEachItWasCopiedThrough()
    {
        // The reviewer's R14: b a copy of a, c a copy of b, b and c joined, c's edge rounded. Asked of a or of b, both made
        // before c, the round is on their edge moved; asked of the join, which held b and c apart, it is c's and not b's
        Part a = new Box(10, 10, 10);
        Part b = Placement.Translation(30, 0, 0) * a;
        Part c = Placement.Translation(30, 0, 0) * b;
        Part j = b + c;
        Edge FrontAt(Part p, double x) => p.Edges().Single(e => Near(e.Center().X, x) && Near(e.Center().Y, -5) && Near(e.Center().Z, 5));
        var f = Ops.Fillet(j, [FrontAt(j, 60)], 1).Value;
        var round = f.Faces().Single(face => face.GeometryKind == GeometryKind.Cylinder);
        Assert.True(round.AsShape().IsSame(Assert.Single(f.FacesDerivedFrom([FrontAt(a, 0)], a).Value)));
        Assert.True(FrontAt(a, 0).AsShape().IsSame(Assert.Single(f.ParentsOf(round, a).Value)));
        Assert.True(round.AsShape().IsSame(Assert.Single(f.FacesDerivedFrom([FrontAt(b, 30)], b).Value)));
        Assert.Empty(f.FacesDerivedFrom([FrontAt(j, 30)], j).Value);
        Assert.True(round.AsShape().IsSame(Assert.Single(f.FacesDerivedFrom([FrontAt(j, 60)], j).Value)));
        // Three deep, and moved after: the same
        Part d = Placement.Translation(0, 30, 0) * c;
        Part high = Placement.Translation(0, 0, 50) * (a + d);
        var g = Ops.Fillet(high, [high.Edges().Single(e => Near(e.Center().X, 60) && Near(e.Center().Y, 25) && Near(e.Center().Z, 55))], 1);
        Succeeds(g);
        var gRound = g.Value.Faces().Single(face => face.GeometryKind == GeometryKind.Cylinder);
        Assert.True(gRound.AsShape().IsSame(Assert.Single(g.Value.FacesDerivedFrom([FrontAt(a, 0)], a).Value)));
        Assert.True(gRound.AsShape().IsSame(Assert.Single(g.Value.FacesDerivedFrom([FrontAt(b, 30)], b).Value)));
    }

    [Fact]
    public void ASourceMovedByItsOwnMoveIsNeverTakenForItsOriginalQuietly()
    {
        // A part moved as a whole keeps its original's lineage, so asked of the moved one about what was made from the
        // original, which of the two it was made through isn't kept: loud. Asked of the original, the answer
        Part box = new Box(40, 20, 10);
        Part cut = box - Placement.Translation(0, 0, 5) * new Box(4, 40, 4);
        var piece = cut.Edges().Where(e => Near(e.Center().Y, -10) && Near(e.Center().Z, 5)).OrderBy(e => e.Center().X).Last();
        var f = Ops.Fillet(cut, [piece], 1).Value;
        Part moved = Placement.Translation(7, 0, 0) * cut;
        var movedPiece = moved.Edges().Where(e => Near(e.Center().Y, -10) && Near(e.Center().Z, 5)).OrderBy(e => e.Center().X).Last();
        Assert.Equal(ModelingDiagnostics.DerivationAmbiguous, f.FacesDerivedFrom([movedPiece], moved).Error!.Code);
        Assert.Single(f.FacesDerivedFrom([piece], cut).Value);
    }

    [Theory]
    [InlineData("box")]
    [InlineData("holed")]
    [InlineData("placed")]
    public void APatternsCopyBesideItsSourceIsTheCopysWhateverTheSourceIs(string kind)
    {
        // The reviewer's R22, under the image rule (28 November 2026): asked of the join holding the source and its copy, the
        // copy's sub-shapes are its own, so the round on the copy's edge is the copy's edge's, not the source's, and the
        // copy's edge has no parent in the source; asked of the source, made before the copy, the round is on its edge placed
        // again. The same for a primitive, whose placement is keyed by a move step of its own, as for a part with a history.
        // (Until then the copy's edge was derived from the source's, and so was the round, asked of the join.)
        Part a = kind switch
        {
            "box" => new Box(10, 10, 10),
            "holed" => new Box(10, 10, 10) - Placement.Translation(0, 0, 0) * new Cylinder(1, 20),
            _ => Placement.Translation(0, 0, 0) * new Box(10, 10, 10),
        };
        var copies = new PlacementList(new Point3D(0, 0, 0), new Point3D(30, 0, 0)) * a;
        Part pj = a + copies[1];
        Edge FrontAt(Part p, double x) => p.Edges().Single(e => Near(e.Center().X, x) && Near(e.Center().Y, -5) && Near(e.Center().Z, 5));
        var pf = Ops.Fillet(pj, [FrontAt(pj, 30)], 1).Value;
        // The round, not the hole's wall
        var round = pf.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder && f.Center().Y < -3);
        Assert.Empty(pf.FacesDerivedFrom([FrontAt(pj, 0)], pj).Value);
        Assert.True(round.AsShape().IsSame(Assert.Single(pf.FacesDerivedFrom([FrontAt(pj, 30)], pj).Value)));
        Assert.True(FrontAt(pj, 30).AsShape().IsSame(Assert.Single(pf.ParentsOf(round, pj).Value)));
        Assert.Empty(pj.ParentsOf(FrontAt(pj, 30), pj).Value);
        Assert.Empty(pj.ParentsOf(FrontAt(pj, 30), a).Value);
        Assert.True(round.AsShape().IsSame(Assert.Single(pf.FacesDerivedFrom([FrontAt(a, 0)], a).Value)));
        Assert.True(FrontAt(a, 0).AsShape().IsSame(Assert.Single(pf.ParentsOf(round, a).Value)));
    }

    [Fact]
    public void AFaceMergedFromAPartAndItsCopyHasEachForAParent()
    {
        // The reviewer's R16: a box and its copy, flush, joined, their tops merged, then shelled: the inner top is from
        // each, asked of either, and from the merged top asked of the join
        Part a = new Box(10, 10, 10);
        Part b = Placement.Translation(10, 0, 0) * a;
        Part j = a + b;
        var sh = Ops.Offset(j, -1, new ModelOffsetOptions { Openings = [.. j.Faces().Where(x => Near(x.Center().Z, -5))] }).Value;
        var inner = sh.Faces().Single(x => Near(x.Center().Z, 4));
        Assert.True(a.Faces().Single(x => Near(x.Center().Z, 5)).AsShape().IsSame(Assert.Single(sh.ParentsOf(inner, a).Value)));
        Assert.True(b.Faces().Single(x => Near(x.Center().Z, 5)).AsShape().IsSame(Assert.Single(sh.ParentsOf(inner, b).Value)));
        Assert.Single(sh.FacesDerivedFrom([j.Faces().Single(x => Near(x.Center().Z, 5))], j).Value);
    }

    [Fact]
    public void APatternsHalvesJoinedBesideEachOtherAreToldApart()
    {
        // Two copies of a pattern, one rounded before they are joined: the round is that copy's
        Part box = new Box(10, 10, 10);
        var copies = new GridPlacements(30, 1, 2, 1) * box;
        Edge Front(Part p) => p.Edges().Single(e => Near(e.Center().Y, -5) && Near(e.Center().Z, 5));
        var rounded = Ops.Fillet(copies[0], [Front(copies[0])], 1).Value;
        Part joined = rounded + copies[1];
        var round = joined.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
        Assert.True(Front(copies[0]).AsShape().IsSame(Assert.Single(joined.ParentsOf(round, copies[0]).Value)));
        Assert.Empty(joined.ParentsOf(round, copies[1]).Value);
        Assert.Empty(joined.FacesDerivedFrom([Front(copies[1])], copies[1]).Value);
        // Asked of the pattern's source, the round is derived from its edge, through the copy
        Assert.Single(joined.FacesDerivedFrom([Front(box)], box).Value);
    }

    [Fact]
    public void AMirroredCopyChangedThenJoinedBesideTheOriginalIsToldApart()
    {
        // A part's own transformation (part.Mirror) makes a copy too: changed (rounded) and joined beside the original, the
        // round is the copy's, and asked of the original, made before the copy, on its edge mirrored
        Part a = Placement.Translation(10, 0, 0) * new Box(10, 10, 10);
        var m = a.Mirrored(Frame3D.YZ);
        Edge Front(Part p, double x) => p.Edges().Single(e => Near(e.Center().X, x) && Near(e.Center().Y, -5) && Near(e.Center().Z, 5));
        var rm = Ops.Fillet(m, [Front(m, -10)], 1).Value;
        Part j = a + rm;
        var round = j.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
        Assert.True(round.AsShape().IsSame(Assert.Single(j.FacesDerivedFrom([Front(a, 10)], a).Value)));
        Assert.Single(j.FacesDerivedFrom([Front(m, -10)], m).Value);
        Assert.Empty(j.FacesDerivedFrom([j.Edges().Single(e => Near(e.Center().X, 10) && Near(e.Center().Y, -5) && Near(e.Center().Z, 5))], j).Value);
        Assert.True(Front(a, 10).AsShape().IsSame(Assert.Single(j.ParentsOf(round, a).Value)));
        Assert.True(Front(m, -10).AsShape().IsSame(Assert.Single(j.ParentsOf(round, m).Value)));
    }

    // ---- loud where an operation didn't say ----

    // ---- a loft's own naming (decision 2762) ----

    [Fact]
    public void ALoftsSidesAreDerivedFromEachSectionsEdgeAndItsCapsAreTheEndFaces()
    {
        var a = new Rectangle(10, 10);
        var b = Placement.Translation(0, 0, 10) * new Rectangle(6, 6);
        var loft = Ops.Loft([a, b]).Value;
        Assert.NotNull(loft.History);
        foreach (var edge in a.Edges())
        {
            var side = loft.FacesDerivedFrom([edge], a, directly: true);
            Succeeds(side);
            var face = Assert.Single(side.Value);
            // One parent in each section, of another kind
            Assert.True(edge.AsShape().IsSame(Assert.Single(loft.ParentsOf(face, a, DerivationKind.FromOtherKind).Value)));
            Assert.Single(loft.ParentsOf(face, b, DerivationKind.FromOtherKind).Value);
        }
        // Each section's edges and corners are kept, rebuilt, as the caps' edges: the same sub-shapes, not new
        Assert.Equal(4, loft.Faces(Select.New).Value.Count);
        Assert.Equal(4, loft.Edges(Select.New).Value.Count);
        Assert.Empty(loft.Vertices(Select.New).Value);
        // The caps are the end faces: kept, so derived from nothing new, and found as them
        var bottom = loft.Faces().Single(f => Near(f.Center().Z, 0));
        Assert.Empty(loft.ParentsOf(bottom, a).Value);
        Assert.Empty(loft.FacesDerivedFrom(a.Faces(), a).Value);
        // An edge along the loft from a corner of each section
        var along = loft.EdgesDerivedFrom([a.Vertices()[0]], a, directly: true);
        Succeeds(along);
        Assert.Single(loft.ParentsOf(Assert.Single(along.Value), b).Value);
    }

    [Fact]
    public void ALoftOfACircleToASquareNamesTheSplitEdgesAndIsLoudOnlyAboutTheNewCorners()
    {
        var a = new Rectangle(10, 10);
        var b = Placement.Translation(0, 0, 10) * new Circle(4);
        var loft = Ops.Loft([a, b]).Value;
        var circle = b.Edges().Single();
        // The circle, split to match the square's corners, made all five sides, one with each piece
        var sides = loft.FacesDerivedFrom([circle], b, directly: true);
        Succeeds(sides);
        Assert.Equal(loft.Faces().Count - 2, sides.Value.Count);
        // The split points are named nowhere: asked about vertices, it can't say
        var corners = loft.VerticesDerivedFrom(b.Vertices(), b);
        Assert.False(corners.IsSuccess);
        Assert.Equal(ModelingDiagnostics.DerivationUnrecorded, corners.Error!.Code);
    }

    // ---- faces made from curves (decision 2762) ----

    [Fact]
    public void MakeRegionsAndMakeFaceFacesAreDerivedFromTheEdgesThatBoundThem()
    {
        var edges = new[]
        {
            global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value,
            global::Kerf.Construction.ShapeFactory.Line(new Point3D(10, 0, 0), new Point3D(10, 10, 0)).Value,
            global::Kerf.Construction.ShapeFactory.Line(new Point3D(10, 10, 0), new Point3D(0, 10, 0)).Value,
            global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 10, 0), new Point3D(0, 0, 0)).Value,
        };
        foreach (var sketch in new[] { Ops.FindRegions(edges).Value, Ops.FillOutline(edges.Select(e => (Shape)e)).Value })
        {
            // A sketch's face isn't made from its edges in a maker's sense: it is the sketch's own, derived from nothing
            var face = Assert.Single(sketch.Faces());
            var parents = sketch.ParentsOf(face, sketch);
            Succeeds(parents);
            Assert.Empty(parents.Value);
            // All of it the step's own; no record, so Select.New is still unknown
            Assert.Single(sketch.FacesMadeBy(sketch).Value);
            Assert.Equal(4, sketch.EdgesMadeBy(sketch).Value.Count);
            Assert.Equal(ModelingDiagnostics.NoHistory, sketch.Faces(Select.New).Error!.Code);
            // The sketch's edge, selected in it, finds the extrusion's side, and only that
            var part = Ops.Extrude(sketch, 5).Value;
            var fromEdge = part.FacesDerivedFrom([sketch.Edges()[0]], sketch).Value;
            Assert.Equal(2.5, Assert.Single(fromEdge).Center().Z, 6);
        }
    }

    [Theory]
    [InlineData("regions")]
    [InlineData("face")]
    public void DerivedFromTheArcOfASketchMadeFromCurvesSurvivesItsEdits(string how)
    {
        // A sketch made as Swarf makes one, from curves: a line, a three-point arc and two more lines. Edited by adding a
        // line (a notch in the far end), by splitting the bottom line in two and deleting that line again, and by giving the
        // curves in another order,
        // "derived from the arc" gives exactly the side face swept from it, each time
        var arc = new ThreePointArc(new Point3D(10, 0, 0), new Point3D(15, 5, 0), new Point3D(10, 10, 0)).Edge;
        Edge L(double x0, double y0, double x1, double y1) => global::Kerf.Construction.ShapeFactory.Line(new Point3D(x0, y0, 0), new Point3D(x1, y1, 0)).Value;
        var plain = new Shape[] { L(0, 0, 10, 0), arc, L(10, 10, 0, 10), L(0, 10, 0, 0) };
        var notched = new Shape[] { L(0, 0, 10, 0), arc, L(10, 10, 0, 10), L(0, 10, 0, 7), L(0, 7, 2, 5), L(2, 5, 0, 3), L(0, 3, 0, 0) };
        var split = new Shape[] { L(0, 0, 5, 0), L(5, 0, 10, 0), arc, L(10, 10, 0, 10), L(0, 10, 0, 0) };
        var reordered = new Shape[] { L(0, 10, 0, 0), L(10, 10, 0, 10), arc, L(0, 0, 10, 0) };
        foreach (var curves in new[] { plain, notched, split, reordered })
        {
            var sketch = how == "regions" ? Ops.FindRegions(curves).Value : Ops.FillOutline(curves).Value;
            var sketchArc = sketch.Edges().Single(e => e.GeometryKind == GeometryKind.Circle);
            var part = Ops.Extrude(sketch, 5).Value;
            foreach (var directly in new[] { true, false })
            {
                var derived = part.FacesDerivedFrom([sketchArc], sketch, directly);
                Succeeds(derived);
                var side = Assert.Single(derived.Value);
                Assert.Equal(GeometryKind.Cylinder, side.GeometryKind);
            }
        }
    }

    // ---- new edges where a new face meets an old one (decision 2760) ----

    [Fact]
    public void AFilletsSpringEdgesAreWhereItsRoundMeetsTheFaceBeside()
    {
        var box = new Box(20, 20, 20);
        var edge = box.Edges().First(e => Near(e.Center().Z, 10));
        var rounded = Ops.Fillet(box, [edge], 2).Value;
        var round = rounded.FacesDerivedFrom([edge], box).Value.Single();
        var top = box.Faces().Single(f => Near(f.Center().Z, 10));
        // The edge where the round meets the top: from both, an intersection
        var spring = rounded.Edges().Where(e => Near(e.Center().Z, 10) && round.Edges().Any(r => r.IsSame(e))).ToList();
        var springEdge = Assert.Single(spring);
        var parents = rounded.ParentsOf(springEdge, rounded, DerivationKind.BetweenShapes);
        Succeeds(parents);
        Assert.Equal(2, parents.Value.Count);
        Assert.Contains(parents.Value, p => p.IsSame(round));
        Assert.True(top.AsShape().IsSame(Assert.Single(rounded.ParentsOf(springEdge, box).Value)));
        // So asked what edges came from the box's top, the spring edge is among them
        var fromTop = rounded.EdgesDerivedFrom([top], box, directly: true);
        Succeeds(fromTop);
        Assert.Contains(fromTop.Value, e => e.IsSame(springEdge));
    }

    [Fact]
    public void AShapeTakenInWithNoRecordIsUnknown()
    {
        Part plate = new Box(60, 40, 10);
        var boss = Ops.Extrude(Placement.Translation(0, 0, 5) * new Rectangle(10, 10), 5).Value;
        var joined = plate + (Shape)boss.Shape;
        var top = plate.Faces().Single(f => Near(f.Center().Z, 5));
        // The boss's faces came from a shape with no record: they might have been derived from the plate's top
        var asked = joined.FacesDerivedFrom([top], plate);
        Assert.False(asked.IsSuccess);
        Assert.Equal(ModelingDiagnostics.DerivationUnrecorded, asked.Error!.Code);
        // And what came through the plate can't be asked of the boss, which this object wasn't known to be made through
        Assert.False(joined.FacesDerivedFrom([boss.Faces()[0]], boss).IsSuccess);
    }

    [Fact]
    public void WhatIsAskedMustBeTheSourcesOwn()
    {
        var box = new Box(10, 10, 10);
        var other = new Box(10, 10, 10);
        var rounded = Ops.Fillet(box, box.Edges().Take(1).ToList(), 1).Value;
        Assert.Equal(ModelingDiagnostics.ForeignSelection, rounded.FacesDerivedFrom([other.Edges()[0]], box).Error!.Code);
        Assert.Equal(ModelingDiagnostics.NotInHistory, rounded.FacesDerivedFrom([other.Edges()[0]], other).Error!.Code);
        Assert.Equal(ModelingDiagnostics.NoHistory, rounded.FacesDerivedFrom([box.Edges()[0]], new Part(box.Shape)).Error!.Code);
        Assert.Throws<ArgumentException>(() => rounded.FacesDerivedFrom(Array.Empty<Edge>(), box));
        Assert.Throws<ArgumentException>(() => rounded.FacesDerivedFrom(box.Solids(), box));
        Assert.Equal(ModelingDiagnostics.ForeignSelection, rounded.ParentsOf(other.Faces()[0], box).Error!.Code);
    }
}
