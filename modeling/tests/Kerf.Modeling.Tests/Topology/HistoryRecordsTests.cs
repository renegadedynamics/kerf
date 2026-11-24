// The records of the four operations that kept none (Swarf's request 27(a), the rest; decision 32710): a shell, a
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
        var shell = (Part)Ops.Offset(box, -2, new Ops.OffsetOptions { Openings = [box.Faces().Single(f => Near(f.Center().Z, 10))] }).Value;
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
        var shell = Ops.Offset(box, 2, new Ops.OffsetOptions { Openings = [box.Faces().Single(f => Near(f.Center().Z, 10))] }).Value;
        // The box's five faces kept inside, five offset outside, the rim, and a round at each of the 8 edges and 4 corners
        // that the five faces outside meet at below the rim
        Assert.Equal(23, shell.Faces().Count);
        Assert.Equal(5 + 8 + 4, shell.Faces(Select.New).Value.Count);
        Assert.DoesNotContain(shell.Faces(Select.New).Value, f => Inner(f) && f.GeomType == GeomType.Plane);
    }

    [Fact]
    public void WhatCameThroughAShellIsItsMakers()
    {
        // As for a solid's offset (decision 32703): the walls it keeps are the box's, and so are those offset from them, and
        // the rim, the opening's face trimmed
        var (box, shell) = Shelled();
        var boxes = shell.FacesMadeBy(box);
        Assert.True(boxes.IsSuccess, boxes.Error?.Message);
        Assert.Equal(11, boxes.Value.Count);
        var own = shell.FacesMadeBy(shell);
        Assert.True(own.IsSuccess, own.Error?.Message);
        Assert.Empty(own.Value);
        Assert.Equal(shell.Edges().Count, shell.EdgesMadeBy(box).Value.Count + shell.EdgesMadeBy(shell).Value.Count);
        // An outer corner traced back to the box is the box's own corner
        var corner = shell.Vertices().Single(v => Near(v.Center().X, 10) && Near(v.Center().Y, 10) && Near(v.Center().Z, -10));
        var traced = shell.Trace(corner, box);
        Assert.True(traced.IsSuccess, traced.Error?.Message);
        Assert.Single(traced.Value);
        Assert.Contains(box.Vertices(), v => v.IsSame(traced.Value[0]));
    }

    [Fact]
    public void AShellThenAFilletAnswersForBoth()
    {
        var (box, shell) = Shelled();
        // The four upright inside corners, rounded
        var corners = shell.Edges().Where(e => Inner(e) && e.GeomType == GeomType.Line && Near(Math.Abs(e.Center().X), 8) && Near(Math.Abs(e.Center().Y), 8));
        Assert.Equal(4, corners.Count);
        var rounded = Ops.Fillet(shell, corners, 1).Value;
        Assert.Equal(4, rounded.Faces(Select.New).Value.Count);
        Assert.All(rounded.Faces(Select.New).Value, f => Assert.Equal(GeomType.Cylinder, f.GeomType));
        Assert.Equal(4, rounded.FacesMadeBy(rounded).Value.Count);
        Assert.Equal(11, rounded.FacesMadeBy(box).Value.Count);
        Assert.Empty(rounded.FacesMadeBy(shell).Value);
        // The inside corners are where two walls offset from the box's met: the shell made them, so the rounds made from
        // them are generated from the shell, not the box
        Assert.All(corners, e => Assert.Contains(shell.EdgesMadeBy(shell).Value, m => m.IsSame(e)));
        Assert.Equal(4, rounded.FacesMadeBy(shell, MadeByIncluding.Generated).Value.Count);
        Assert.Equal(11, rounded.FacesMadeBy(box, MadeByIncluding.Generated).Value.Count);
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
        var block = new Pos(0, 0, 3) * new Box(4, 4, 4);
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
        var thick = Ops.Thicken(Profile, 2, new Ops.ThickenOptions { Both = true }).Value;
        Assert.Null(thick.History);
        Assert.Equal(ModelingDiagnostics.NoHistory, thick.Faces(Select.New).Error!.Code);
        Assert.Equal(6, thick.FacesMadeBy(thick).Value.Count);
    }

    // ---- the sweep ----

    [Fact]
    public void ASweepsNewFacesAreAllButTheFaceItStartedFrom()
    {
        var swept = Ops.Sweep(Profile, Path).Value;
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
        var ring = Ops.Sweep(new Circle(5) - new Circle(2), Path).Value;
        Assert.NotNull(ring.History);
        // Outside, inside, the far end; the start is the ring itself
        Assert.Equal(4, ring.Faces().Count);
        Assert.Equal(3, ring.Faces(Select.New).Value.Count);
        Assert.DoesNotContain(ring.Faces(Select.New).Value, f => Near(f.Center().Z, 0));
    }

    [Fact]
    public void ASweepThenACutAnswersForBoth()
    {
        var swept = Ops.Sweep(Profile, Path).Value;
        var drilled = swept - new Pos(0, 0, 15) * new Cylinder(2, 40);
        Assert.Equal(6, drilled.FacesMadeBy(swept).Value.Count);
        // The hole's wall is the cut's
        var own = drilled.FacesMadeBy(drilled).Value;
        Assert.Single(own);
        Assert.Equal(GeomType.Cylinder, own[0].GeomType);
        Assert.Single(drilled.Faces(Select.Last).Value);
    }

    [Fact]
    public void ASweepThatRecordsNothingSaysSo()
    {
        // Several sections, and curves, are still swept without a record: unknown, never "none"
        var multi = Ops.Sweep([Profile, new Pos(0, 0, 30) * new Rectangle(6, 12)], Path, new Ops.SweepOptions { Multisection = true }).Value;
        Assert.Equal(ModelingDiagnostics.NoHistory, multi.Faces(Select.New).Error!.Code);
        var curve = Ops.Sweep(new Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)), Path).Value;
        Assert.Equal(ModelingDiagnostics.NoHistory, curve.Faces(Select.New).Error!.Code);
    }

    // ---- the taper ----

    [Theory]
    [InlineData(5.0)]
    [InlineData(-5.0)]
    public void ATapersNewFacesAreAllButTheProfile(double taper)
    {
        var tapered = Ops.Extrude(Profile, 5, new Ops.ExtrudeOptions { Taper = taper }).Value;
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
        var holed = Ops.Extrude(Profile - new Circle(2), 5, new Ops.ExtrudeOptions { Taper = 5 }).Value;
        Assert.NotNull(holed.History);
        // The four walls, the hole's wall, the top; the bottom is the profile
        Assert.Equal(7, holed.Faces().Count);
        Assert.Equal(6, holed.Faces(Select.New).Value.Count);
        var cone = Ops.Extrude(new Circle(4), 5, new Ops.ExtrudeOptions { Taper = 10 }).Value;
        Assert.NotNull(cone.History);
        Assert.Equal(2, cone.Faces(Select.New).Value.Count);
    }

    [Fact]
    public void ATaperThenAFilletAnswersForBoth()
    {
        var tapered = Ops.Extrude(Profile, 5, new Ops.ExtrudeOptions { Taper = 5 }).Value;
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
