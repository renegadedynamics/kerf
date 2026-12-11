// The records of the four operations that kept none (Swarf's request 27(a), the rest; decision 2763): a shell, a
// thickening, a sweep and a tapered extrusion. Each count below is worked out by hand from the shape, then asked of
// Select.New, Select.Last and "made by", alone and in a chain.
using Kerf.Geometry;
using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

public class HistoryRecordsTests
{
    private static bool Near(double a, double b) => Math.Abs(a - b) < 1e-6;

    private static readonly Rectangle Profile = new(10, 20);

    private static readonly Line Path = new(new Point3D(0, 0, 0), new Point3D(0, 0, 30));

    // A 20 mm box, z from -10 to 10, shelled 2 mm inwards with its top open
    private static (Box Box, Part Shell) Shelled()
    {
        var box = new Box(20, 20, 20);
        var shell = (Part)Ops.Offset(box, -2, new ModelOffsetOptions { Openings = [box.Faces().Single(f => Near(f.Center().Z, 10))] }).Value;
        return (box, shell);
    }

    // Inside the walls: within 8 of the axis and above the inner floor at z = -8
    private static bool Inner(Shape s) => s.Center() is var c && Math.Abs(c.X) < 8 + 1e-6 && Math.Abs(c.Y) < 8 + 1e-6 && c.Z > -8 - 1e-6;

    // ---- the shell ----

    [Fact]
    public void AShellsNewFacesAreItsInnerWallsAndFloor()
    {
        var (_, shell) = Shelled();
        Assert.NotNull(shell.History);
        // Five walls kept outside (four sides and the bottom), five offset inside, and the rim round the opening
        Assert.Equal(11, shell.Faces().Count);
        var made = shell.Faces(Select.New).Value;
        Assert.Equal(5, made.Count);
        Assert.All(made, f => Assert.True(Inner(f), $"{f.Center()}"));
        Assert.Single(made, f => Near(f.Center().Z, -8));
        // Nothing was brought in, so what is last is what is new
        Assert.Equal(made.Count, shell.Faces(Select.Last).Value.Count);
        // The outside's 12 edges and 8 corners are the box's; the inside's are new
        Assert.Equal(24, shell.Edges().Count);
        Assert.Equal(12, shell.Edges(Select.New).Value.Count);
        Assert.All(shell.Edges(Select.New).Value, e => Assert.True(Inner(e), $"{e.Center()}"));
        Assert.Equal(16, shell.Vertices().Count);
        Assert.Equal(8, shell.Vertices(Select.New).Value.Count);
    }

    [Fact]
    public void AShellOutwardsMakesItsWallsAndTheirRounds()
    {
        var box = new Box(20, 20, 20);
        var shell = Ops.Offset(box, 2, new ModelOffsetOptions { Openings = [box.Faces().Single(f => Near(f.Center().Z, 10))] }).Value;
        // The box's five faces kept inside, five offset outside, the rim, and a round at each of the 8 edges and 4 corners
        // that the five faces outside meet at below the rim. The rim lies beside the opening, not on it, so it is new too
        // (the owner's ruling, decision 2758)
        Assert.Equal(23, shell.Faces().Count);
        Assert.Equal(5 + 8 + 4 + 1, shell.Faces(Select.New).Value.Count);
        Assert.DoesNotContain(shell.Faces(Select.New).Value, f => Inner(f) && f.GeometryKind == GeometryKind.Plane && !Near(f.Center().Z, 10));
    }

    [Fact]
    public void WhatCameThroughAShellIsItsMakers()
    {
        // The owner's rule B (27 November 2026): a sub-shape made from one of its own kind whose source is still in the
        // result is the step's. So the inner walls and floor, offset from the walls the shell keeps outside, are the shell's,
        // as Select.Last says; the walls kept and the rim (the opening's face trimmed) are the box's
        var (box, shell) = Shelled();
        var boxes = shell.FacesMadeBy(box);
        Assert.True(boxes.IsSuccess, boxes.Error?.Message);
        Assert.Equal(6, boxes.Value.Count);
        Assert.All(boxes.Value, f => Assert.True(!Inner(f) || Near(f.Center().Z, 10), $"{f.Center()}"));
        var own = shell.FacesMadeBy(shell);
        Assert.True(own.IsSuccess, own.Error?.Message);
        Assert.Equal(5, own.Value.Count);
        Assert.All(own.Value, f => Assert.True(Inner(f), $"{f.Center()}"));
        var last = shell.Faces(Select.Last).Value;
        Assert.Equal(last.Count, own.Value.Count);
        Assert.All(own.Value, f => Assert.Contains(last, l => l.IsSame(f)));
        // With what it generated, the box answers for the inner walls too: 6 and 5
        Assert.Equal(11, shell.FacesMadeBy(box, MadeByIncluding.Generated).Value.Count);
        // Edges and corners alike: the 12 inside and the 8 inner corners are the shell's
        Assert.Equal(12, shell.EdgesMadeBy(shell).Value.Count);
        Assert.All(shell.EdgesMadeBy(shell).Value, e => Assert.True(Inner(e), $"{e.Center()}"));
        Assert.Equal(12, shell.EdgesMadeBy(box).Value.Count);
        Assert.Equal(8, shell.VerticesMadeBy(shell).Value.Count);
        Assert.All(shell.VerticesMadeBy(shell).Value, v => Assert.True(Inner(v), $"{v.Center()}"));
        Assert.Equal(8, shell.VerticesMadeBy(box).Value.Count);
        // An outer corner traced back to the box is the box's own corner
        var corner = shell.Vertices().Single(v => Near(v.Center().X, 10) && Near(v.Center().Y, 10) && Near(v.Center().Z, -10));
        var traced = shell.Trace(corner, box);
        Assert.True(traced.IsSuccess, traced.Error?.Message);
        Assert.Single(traced.Value);
        Assert.Contains(box.Vertices(), v => v.IsSame(traced.Value[0]));
    }

    [Fact]
    public void AShellOutwardsMakesItsOuterWallsRoundsAndRim()
    {
        // Outwards, the box's five faces are kept inside and the shell's walls are offset from them outside: the shell's
        // (rule B), with the rounds at the 8 edges and 4 corners below the rim. The rim lies wholly beside the opening, and
        // the owner ruled it the shell's, derived from the opening, an exception to rule B keyed on the shell growing
        // outwards (decision 2758): 18, as Select.Last says
        var box = new Box(20, 20, 20);
        var top = box.Faces().Single(f => Near(f.Center().Z, 10));
        var shell = Ops.Offset(box, 2, new ModelOffsetOptions { Openings = [top] }).Value;
        var own = shell.FacesMadeBy(shell).Value;
        Assert.Equal(18, own.Count);
        var rim = Assert.Single(own, f => Near(f.Center().Z, 10));
        Assert.Equal(18, shell.Faces(Select.Last).Value.Count);
        var boxes = shell.FacesMadeBy(box).Value;
        Assert.Equal(5, boxes.Count);
        Assert.DoesNotContain(boxes, f => Near(f.Center().Z, 10));
        // With what it generated, all of it: the outer walls from its faces, the rim from its top, the rounds from its edges
        // and corners
        Assert.Equal(5 + 18, shell.FacesMadeBy(box, MadeByIncluding.Generated).Value.Count);
        // And the rim is derived from the box's top, of its own kind
        var fromTop = shell.FacesDerivedFrom([top], box, directly: true).Value;
        Assert.Contains(fromTop, f => f.IsSame(rim));
        Assert.True(top.AsShape().IsSame(Assert.Single(shell.ParentsOf(rim, box, DerivationKind.FromSameKind).Value)));
    }

    [Fact]
    public void AShellOutwardsWithASideOpenMakesTheBandRoundIt()
    {
        // The +X side open, shelled 2 mm outwards: the band round the opening, in its plane, is the shell's and derived from
        // the side; inwards, the band is the side trimmed, and stays the box's
        var box = new Box(20, 20, 20);
        var side = box.Faces().Single(f => Near(f.Center().X, 10));
        var outwards = Ops.Offset(box, 2, new ModelOffsetOptions { Openings = [side] }).Value;
        var band = Assert.Single(outwards.Faces(), f => f.GeometryKind == GeometryKind.Plane && Near(f.Center().X, 10));
        Assert.Contains(outwards.FacesMadeBy(outwards).Value, f => f.IsSame(band));
        Assert.DoesNotContain(outwards.FacesMadeBy(box).Value, f => f.IsSame(band));
        Assert.Contains(outwards.FacesDerivedFrom([side], box, directly: true).Value, f => f.IsSame(band));
        var inwards = Ops.Offset(box, -2, new ModelOffsetOptions { Openings = [side] }).Value;
        var inBand = Assert.Single(inwards.Faces(), f => f.GeometryKind == GeometryKind.Plane && Near(f.Center().X, 10));
        Assert.Contains(inwards.FacesMadeBy(box).Value, f => f.IsSame(inBand));
        Assert.DoesNotContain(inwards.FacesDerivedFrom([side], box).Value, f => f.IsSame(inBand));
    }

    [Fact]
    public void AShellThenAFilletAnswersForBoth()
    {
        var (box, shell) = Shelled();
        // The four upright inside corners, rounded
        var corners = shell.Edges().Where(e => Inner(e) && e.GeometryKind == GeometryKind.Line && Near(Math.Abs(e.Center().X), 8) && Near(Math.Abs(e.Center().Y), 8));
        Assert.Equal(4, corners.Count);
        var rounded = Ops.Fillet(shell, corners, 1).Value;
        Assert.Equal(4, rounded.Faces(Select.New).Value.Count);
        Assert.All(rounded.Faces(Select.New).Value, f => Assert.Equal(GeometryKind.Cylinder, f.GeometryKind));
        Assert.Equal(4, rounded.FacesMadeBy(rounded).Value.Count);
        // The box's outer walls and rim; the shell's inner walls and floor, trimmed by the rounds
        Assert.Equal(6, rounded.FacesMadeBy(box).Value.Count);
        Assert.Equal(5, rounded.FacesMadeBy(shell).Value.Count);
        // The inside corners are where two of the shell's walls met: the shell made them, so the rounds made from them are
        // generated from the shell, not the box
        Assert.All(corners, e => Assert.Contains(shell.EdgesMadeBy(shell).Value, m => m.IsSame(e)));
        Assert.Equal(5 + 4, rounded.FacesMadeBy(shell, MadeByIncluding.Generated).Value.Count);
        Assert.Equal(11, rounded.FacesMadeBy(box, MadeByIncluding.Generated).Value.Count);
    }

    // ---- a shell with openings side by side ----

    // The box's face with its centre at the given coordinate, by axis: (0, 10) is +X, (1, -10) is -Y, (2, 10) the top
    private static Face FaceAt(Box box, int axis, double at) =>
        box.Faces().Single(f => Near(axis == 0 ? f.Center().X : axis == 1 ? f.Center().Y : f.Center().Z, at));

    // Whether the result's edge lies along one of the box's, whole or a piece of it: by hand, those are the box's edges, old
    private static bool OnABoxEdge(Box box, Edge e) =>
        box.Edges().Any(b => new[] { 0, 0.25, 0.5, 0.75, 1 }.All(t => b.DistanceTo(e.PositionAt(t)) < 1e-6));

    [Theory]
    // The top and +X open, 2 mm: the box's edge between them is left as two 2 mm pieces, under the walls at y = -10 and 10
    [InlineData(0, 10.0, -2.0)]
    // The top and -Y open, 3 mm: the pieces are 3 mm, under the walls at x = -10 and 10
    [InlineData(1, -10.0, -3.0)]
    public void AShellOpenOnTwoSidesSideBySideKeepsTheBoxsEdgeBetweenThemInPieces(int axis, double at, double thickness)
    {
        var box = new Box(20, 20, 20);
        var top = FaceAt(box, 2, 10);
        var side = FaceAt(box, axis, at);
        var shell = (Part)Ops.Offset(box, thickness, new ModelOffsetOptions { Openings = [top, side] }).Value;
        Assert.NotNull(shell.History);
        // By hand: four walls kept outside, four offset inside, and the two rims. Of the box's 12 edges, the one between the
        // openings is left in two pieces and the other 11 whole, so 13 of the 24 edges are old and the 11 inside new; the 8
        // corners are the box's, and the 8 inside new (two of them where the pieces end)
        Assert.Equal(10, shell.Faces().Count);
        Assert.Equal(4, shell.Faces(Select.New).Value.Count);
        Assert.Equal(24, shell.Edges().Count);
        var made = shell.Edges(Select.New).Value;
        Assert.Equal(11, made.Count);
        // Edge by edge: new exactly where it lies on none of the box's edges
        foreach (var e in shell.Edges())
            Assert.True(OnABoxEdge(box, e) != made.Any(m => m.IsSame(e)), $"{e.Center()}, length {e.Length}");
        Assert.Equal(16, shell.Vertices().Count);
        Assert.Equal(8, shell.Vertices(Select.New).Value.Count);
        // The pieces are the box's edge: made by the box, not the shell, and traced back to it
        var between = box.Edges().Single(e => top.Edges().Any(t => t.IsSame(e)) && side.Edges().Any(s => s.IsSame(e)));
        var pieces = shell.Edges().Where(e => between.DistanceTo(e.PositionAt(0.5)) < 1e-6).ToList();
        Assert.Equal(2, pieces.Count);
        Assert.All(pieces, p => Assert.Equal(-thickness, p.Length, 6));
        var byBox = shell.EdgesMadeBy(box).Value;
        var byShell = shell.EdgesMadeBy(shell).Value;
        foreach (var piece in pieces)
        {
            Assert.Contains(byBox, e => e.IsSame(piece));
            Assert.DoesNotContain(byShell, e => e.IsSame(piece));
            var traced = shell.Trace(piece, box);
            Assert.True(traced.IsSuccess, traced.Error?.Message);
            Assert.True(between.IsSame(Assert.Single(traced.Value)));
        }
    }

    [Fact]
    public void AShellOpenOnThreeSidesAtACornerKeepsThreeEdgesInPieces()
    {
        // The top, +X and +Y open, 2 mm. By hand: the walls at x = -10, y = -10 and the floor kept, three offset inside,
        // three rims. Each of the three edges between two openings is left as one 2 mm piece, under the kept wall that crosses
        // it; the other 9 of the box's edges are whole, so 12 are old. Inside, the three inner walls meet each other in 3
        // edges and the rims in 6, all new: 21 edges. The corner where the openings meet is gone; the other 7 are the box's,
        // and 7 inside are new (three where the pieces end)
        var box = new Box(20, 20, 20);
        var shell = (Part)Ops.Offset(box, -2, new ModelOffsetOptions { Openings = [FaceAt(box, 2, 10), FaceAt(box, 0, 10), FaceAt(box, 1, 10)] }).Value;
        Assert.NotNull(shell.History);
        Assert.Equal(9, shell.Faces().Count);
        Assert.Equal(3, shell.Faces(Select.New).Value.Count);
        Assert.Equal(21, shell.Edges().Count);
        var made = shell.Edges(Select.New).Value;
        Assert.Equal(9, made.Count);
        foreach (var e in shell.Edges())
            Assert.True(OnABoxEdge(box, e) != made.Any(m => m.IsSame(e)), $"{e.Center()}, length {e.Length}");
        Assert.Equal(3, shell.Edges().Count(e => OnABoxEdge(box, e) && Near(e.Length, 2)));
        Assert.Equal(14, shell.Vertices().Count);
        Assert.Equal(7, shell.Vertices(Select.New).Value.Count);
        // The pieces are the box's, not the shell's
        var byBox = shell.EdgesMadeBy(box).Value;
        Assert.Equal(21, byBox.Count + shell.EdgesMadeBy(shell).Value.Count);
        Assert.All(shell.Edges().Where(e => OnABoxEdge(box, e)), e => Assert.Contains(byBox, b => b.IsSame(e)));
    }

    [Fact]
    public void ACylinderShelledWithItsTopAndSideOpenKeepsItsRecord()
    {
        // Left is a 2 mm disc: the cylinder's bottom kept, the floor offset inside from it, and the band of its side round
        // them. The floor's rim lies on the open side, but the floor isn't a piece of it (its middle isn't on it), so the
        // record stands. By hand: of 3 faces the floor is new; of 3 edges (the bottom's rim, the floor's, and the piece of
        // the side's seam between them) the floor's rim is new; of 2 vertices, the one where the seam's piece meets it
        var cylinder = new Cylinder(10, 20);
        var top = cylinder.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MaxBy(f => f.Center().Z)!;
        var side = cylinder.Faces().Single(f => f.GeometryKind == GeometryKind.Cylinder);
        var bottomZ = cylinder.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).Min(f => f.Center().Z);
        var shell = (Part)Ops.Offset(cylinder, -2, new ModelOffsetOptions { Openings = [top, side] }).Value;
        Assert.NotNull(shell.History);
        Assert.Equal(3, shell.Faces().Count);
        var floor = Assert.Single(shell.Faces(Select.New).Value);
        Assert.Equal(GeometryKind.Plane, floor.GeometryKind);
        Assert.Equal(bottomZ + 2, floor.Center().Z, 6);
        Assert.Equal(3, shell.Edges().Count);
        var rim = Assert.Single(shell.Edges(Select.New).Value);
        Assert.Equal(bottomZ + 2, rim.Center().Z, 6);
        Assert.Equal(GeometryKind.Circle, rim.GeometryKind);
        Assert.Equal(2, shell.Vertices().Count);
        Assert.Equal(bottomZ + 2, Assert.Single(shell.Vertices(Select.New).Value).Center().Z, 6);
        // The side's band is the side, trimmed: the cylinder's
        Assert.Contains(shell.FacesMadeBy(cylinder).Value, f => f.GeometryKind == GeometryKind.Cylinder);
        // Even with the floor named nowhere (the bottom's "generated" taken out of the record), it isn't taken for a piece of
        // the side its rim lies on: a point inside it is off the side
        var bottom = cylinder.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).MinBy(f => f.Center().Z)!;
        var record = shell.History!;
        var without = ModelHistory.FromHistory(
            ShapeHistory.Create(record.ToHistory().Entries.Where(entry => !(entry.Initial.IsSame(bottom) && entry.Kind == ShapeHistoryKind.Generated))),
            record.ExistingInputs, record.AddedInputs);
        Assert.Empty(without.Generated(bottom));
        var given = ModelHistory.TrackedSubshapes([cylinder.Shape]);
        Assert.DoesNotContain(given, g => without.Modified(g).Concat(without.Generated(g)).Any(m => m.IsSame(floor)));
        Assert.True(without.NamesEveryPieceOf(cylinder.Faces().Select(f => (Shape)f), shell.Shape));
    }

    [Fact]
    public void AShellsRecordThatLeavesAPieceUnnamedIsDropped()
    {
        // The guard Operations.Offset puts on a shell's record: the record without the pieces of the edge between the two
        // openings still says where each kept wall went (KeepsAllOf), but the pieces it now names nowhere would be called
        // new and the shell's, so NamesEveryPieceOf refuses it, and the shell would answer modeling.no-history
        var box = new Box(20, 20, 20);
        var top = FaceAt(box, 2, 10);
        var side = FaceAt(box, 0, 10);
        var shell = (Part)Ops.Offset(box, -2, new ModelOffsetOptions { Openings = [top, side] }).Value;
        var between = box.Edges().Single(e => top.Edges().Any(t => t.IsSame(e)) && side.Edges().Any(s => s.IsSame(e)));
        var record = shell.History!;
        Assert.NotEmpty(record.Modified(between));
        var without = ModelHistory.FromHistory(ShapeHistory.Create(record.ToHistory().Entries.Where(entry => !entry.Initial.IsSame(between))),
                                               record.ExistingInputs, record.AddedInputs);
        Assert.Empty(without.Modified(between));
        var walls = box.Faces().Where(f => !f.IsSame(top) && !f.IsSame(side)).Select(f => (Shape)f).ToList();
        var given = box.Faces().Select(f => (Shape)f).ToList();
        Assert.True(without.KeepsAllOf(walls, shell.Shape));
        Assert.False(without.NamesEveryPieceOf(given, shell.Shape));
        Assert.True(record.NamesEveryPieceOf(given, shell.Shape));
        // Unnamed, the pieces would be new: what the guard keeps from being said
        Assert.Equal(13, shell.Edges().Count(e => without.IsNew(e)));
    }

    // ---- the thickening ----

    [Fact]
    public void AThickeningsNewFacesAreAllButTheFaceItStartedFrom()
    {
        var thick = Ops.Thicken(Profile, 2).Value;
        Assert.NotNull(thick.History);
        Assert.Equal(6, thick.Faces().Count);
        // The far side and the four walls; the near side is the rectangle, kept
        var made = thick.Faces(Select.New).Value;
        Assert.Equal(5, made.Count);
        Assert.DoesNotContain(made, f => Near(f.Center().Z, 0));
        Assert.Equal(5, thick.Faces(Select.Last).Value.Count);
        Assert.Equal(8, thick.Edges(Select.New).Value.Count);
        Assert.All(thick.Edges(Select.New).Value, e => Assert.True(e.Center().Z > 1e-6));
        Assert.Equal(4, thick.Vertices(Select.New).Value.Count);
        // All of it is the thickening's, as before
        Assert.Equal(6, thick.FacesMadeBy(thick).Value.Count);
    }

    [Fact]
    public void AThickeningThenAJoinAnswersForBoth()
    {
        var thick = Ops.Thicken(Profile, 2).Value;
        var block = Placement.Translation(0, 0, 3) * new Box(4, 4, 4);
        var joined = thick + block;
        // The plate's six (its top with a hole where the block stands) and the block's four walls and top; the join makes none
        Assert.Equal(6, joined.FacesMadeBy(thick).Value.Count);
        Assert.Equal(5, joined.FacesMadeBy(block).Value.Count);
        Assert.Empty(joined.FacesMadeBy(joined).Value);
        Assert.Equal(11, joined.Faces().Count);
        // The join brought the block: its five faces are last, and none is new
        Assert.Equal(5, joined.Faces(Select.Last).Value.Count);
        Assert.Empty(joined.Faces(Select.New).Value);
    }

    [Fact]
    public void AFaceThickenedBothWaysIsUnknownNotNone()
    {
        // The face is inside the result and goes: the record can't say where it went, so it is dropped, loudly
        var thick = Ops.Thicken(Profile, 2, new ModelThickenOptions { BothDirections = true }).Value;
        Assert.Null(thick.History);
        Assert.Equal(ModelingDiagnostics.NoHistory, thick.Faces(Select.New).Error!.Code);
        Assert.Equal(6, thick.FacesMadeBy(thick).Value.Count);
    }

    // ---- the sweep ----

    [Fact]
    public void ASweepsNewFacesAreAllButTheFaceItStartedFrom()
    {
        var swept = Ops.Sweep(Profile, Path).Value.Shape;
        Assert.NotNull(swept.History);
        Assert.Equal(6, swept.Faces().Count);
        // The far end and the four walls; the cap at the start is the rectangle
        var made = swept.Faces(Select.New).Value;
        Assert.Equal(5, made.Count);
        Assert.DoesNotContain(made, f => Near(f.Center().Z, 0));
        Assert.Equal(8, swept.Edges(Select.New).Value.Count);
        Assert.All(swept.Edges(Select.New).Value, e => Assert.True(e.Center().Z > 1e-6));
        Assert.Equal(4, swept.Vertices(Select.New).Value.Count);
        // The rectangle's face is modified into the cap at the start, and generates the one at the end
        var face = Profile.Faces()[0];
        Assert.Single(swept.History!.Modified(face), f => Near(f.Center().Z, 0));
        Assert.Single(swept.History!.Generated(face), f => Near(f.Center().Z, 30));
        Assert.Equal(6, swept.FacesMadeBy(swept).Value.Count);
    }

    [Fact]
    public void ASweptFaceWithAHoleRecordsItsHoleToo()
    {
        var ring = Ops.Sweep(new Circle(5) - new Circle(2), Path).Value.Shape;
        Assert.NotNull(ring.History);
        // Outside, inside, the far end; the start is the ring itself
        Assert.Equal(4, ring.Faces().Count);
        Assert.Equal(3, ring.Faces(Select.New).Value.Count);
        Assert.DoesNotContain(ring.Faces(Select.New).Value, f => Near(f.Center().Z, 0));
    }

    [Fact]
    public void ASweepThenACutAnswersForBoth()
    {
        var swept = Ops.Sweep(Profile, Path).Value.Shape;
        var drilled = swept - Placement.Translation(0, 0, 15) * new Cylinder(2, 40);
        Assert.Equal(6, drilled.FacesMadeBy(swept).Value.Count);
        // The hole's wall is the cut's
        var own = drilled.FacesMadeBy(drilled).Value;
        Assert.Single(own);
        Assert.Equal(GeometryKind.Cylinder, own[0].GeometryKind);
        Assert.Single(drilled.Faces(Select.Last).Value);
    }

    [Fact]
    public void ASweepThatRecordsNothingSaysSo()
    {
        // Several sections, and curves, are still swept without a record: unknown, never "none"
        var multi = Ops.Sweep([Profile, Placement.Translation(0, 0, 30) * new Rectangle(6, 12)], Path, new ModelSweepOptions { Multisection = true }).Value.Shape;
        Assert.Equal(ModelingDiagnostics.NoHistory, multi.Faces(Select.New).Error!.Code);
        var curve = Ops.Sweep(new Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)), Path).Value.Shape;
        Assert.Equal(ModelingDiagnostics.NoHistory, curve.Faces(Select.New).Error!.Code);
    }

    // ---- the taper ----

    [Theory]
    [InlineData(5.0)]
    [InlineData(-5.0)]
    public void ATapersNewFacesAreAllButTheProfile(double taper)
    {
        var tapered = Ops.Extrude(Profile, 5, new ModelExtrudeOptions { Taper = Angle.FromDegrees(taper) }).Value;
        Assert.NotNull(tapered.History);
        Assert.Equal(6, tapered.Faces().Count);
        var made = tapered.Faces(Select.New).Value;
        Assert.Equal(5, made.Count);
        Assert.DoesNotContain(made, f => Near(f.Center().Z, 0));
        Assert.Equal(8, tapered.Edges(Select.New).Value.Count);
        Assert.All(tapered.Edges(Select.New).Value, e => Assert.True(e.Center().Z > 1e-6));
        Assert.Equal(4, tapered.Vertices(Select.New).Value.Count);
        // The profile's edges are the bottom's, rebuilt by the draft and named
        foreach (var edge in Profile.Edges())
            Assert.Single(tapered.History!.Modified(edge), e => Near(e.Center().Z, 0));
    }

    [Fact]
    public void ATaperedHoleAndCircleAreRecordedToo()
    {
        var holed = Ops.Extrude(Profile - new Circle(2), 5, new ModelExtrudeOptions { Taper = Angle.FromDegrees(5) }).Value;
        Assert.NotNull(holed.History);
        // The four walls, the hole's wall, the top; the bottom is the profile
        Assert.Equal(7, holed.Faces().Count);
        Assert.Equal(6, holed.Faces(Select.New).Value.Count);
        var cone = Ops.Extrude(new Circle(4), 5, new ModelExtrudeOptions { Taper = Angle.FromDegrees(10) }).Value;
        Assert.NotNull(cone.History);
        Assert.Equal(2, cone.Faces(Select.New).Value.Count);
    }

    [Fact]
    public void ATaperThenAFilletAnswersForBoth()
    {
        var tapered = Ops.Extrude(Profile, 5, new ModelExtrudeOptions { Taper = Angle.FromDegrees(5) }).Value;
        var top = tapered.Edges().Where(e => Near(e.Center().Z, 5));
        Assert.Equal(4, top.Count);
        var rounded = Ops.Fillet(tapered, top, 0.5).Value;
        Assert.Equal(4, rounded.Faces(Select.New).Value.Count);
        Assert.Equal(4, rounded.FacesMadeBy(rounded).Value.Count);
        Assert.Equal(6, rounded.FacesMadeBy(tapered).Value.Count);
        Assert.Equal(10, rounded.FacesMadeBy(tapered, MadeByIncluding.Generated).Value.Count);
    }

    // ---- the guard ----

    [Fact]
    public void ARecordThatLosesAKeptFaceIsDropped()
    {
        // The check each of the four makes: everything kept is still there or named as rebuilt
        var thick = Ops.Thicken(Profile, 2).Value;
        var face = Profile.Faces()[0];
        var record = thick.History!;
        var result = thick.Shape;
        Assert.True(record.KeepsAllOf([face], result));
        // The same record asked of another face it says nothing of
        Assert.False(record.KeepsAllOf([new Rectangle(3, 3).Faces()[0]], result));
    }
}
