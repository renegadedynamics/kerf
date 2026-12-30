// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology;
using Kerf.Geometry;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>A face whose bends couldn't be bounded, and whose offset the result has no record of (decision 87501): said unless its offset
/// has no place there.</summary>
public class OffsetFoldsTests
{
    // A face extruded from a curve offset from a spline, whose bends aren't bounded; 6 long, 0 at its ends and about 0.2 high
    private static Face Unbounded()
    {
        BSplineCurve3D spline = BSplineCurve3D.Interpolate([new Point3D(0, 0, 0), new Point3D(3, 0.2, 0), new Point3D(6, 0, 0)]).Value;
        var curve = new OffsetCurve3D(spline, 0.01, Direction3D.UnitZ);
        return Face.FromSurface(new ExtrusionSurface(curve, Direction3D.UnitZ), (new Interval(0, spline.LastParameter), new Interval(0, 4))).Value;
    }

    private static Face Plate(double y) =>
        Face.FromSurface(new PlaneSurface(new Point3D(0, y, 0), Direction3D.UnitY), (new Interval(-20, 20), new Interval(-20, 20))).Value;

    private static Diagnostic? Told(Shape input, Shape result, double distance, Func<Shape, IEnumerable<Shape>> images) =>
        OffsetFolds.Untold(new OffsetFolds.Known(input, distance, [], default), 1e-6, result, images, "It");

    [Theory]
    [InlineData(1)]
    [InlineData(-1)]
    public void One_that_was_lost_or_not_recorded_is_said(double distance)
    {
        Face face = Unbounded(), far = Plate(40);
        Shape input = Builder.MakeCompound(face, far);
        Shape moved = ((Shape)face).Offset(distance).Value.Shape, plate = ((Shape)far).Offset(distance).Value.Shape;
        // Lost: nothing is where it should be. Not recorded: it is, but as nothing's image
        foreach (Shape result in new[] { plate, Builder.MakeCompound(moved, plate) })
        {
            Diagnostic? told = Told(input, result, distance, s => s.IsSame(far) ? [plate] : []);
            Assert.Equal(OffsetDiagnostics.Unverified, told?.Code);
            Assert.True(Assert.Single(told!.Shapes).IsSame(face));
        }
        // There and recorded, it may fold
        Assert.NotNull(Told(input, Builder.MakeCompound(moved, plate), distance, s => s.IsSame(far) ? [plate] : s.IsSame(face) ? [moved] : []));
    }

    [Fact]
    public void One_whose_offset_has_no_place_is_not()
    {
        // Moved 1 either way, every point of it is nearer than 1 to one of the plates
        Face face = Unbounded(), above = Plate(1.1), below = Plate(-0.9);
        Shape input = Builder.MakeCompound(face, above, below);
        Assert.Null(Told(input, above, 1, static _ => []));
        Assert.Null(Told(input, above, -1, static _ => []));
        // With one plate, one way still has a place for it
        Shape one = Builder.MakeCompound(face, above);
        Assert.Single(new[] { 1.0, -1 }, d => Told(one, above, d, static _ => []) is null);
    }

    [Fact]
    public void One_that_lies_on_another_faces_offset_is_not()
    {
        // As a rounding moved in by its radius itself: its offset is an edge of its neighbours'
        Face face = Unbounded();
        Shape moved = ((Shape)face).Offset(1).Value.Shape;
        Shape input = Builder.MakeCompound(face, Plate(40));
        Assert.Null(Told(input, moved, 1, s => s.IsSame(face) ? [] : [moved]));
        Assert.NotNull(Told(input, moved, -1, s => s.IsSame(face) ? [] : [moved]));
    }

    // A block with a boss 4.25 high on its top, moved in by more than the boss's radius with round joins. The join along the boss's foot goes past
    // the boss's axis, and the part past it that the boss's own top leaves is a band: from 28.8 to 37.6 degrees across the join in the first,
    // from 24.6 to 26.8 in the second and from 24.2 to 33.6 in the third. The five ways tried across a join are 22.5 apart, and none has one of them in its band, so all were returned
    // too large, by 0.284, 0.0038 and 0.38, with nothing said; 0.13.1 refused the first two, for an area it couldn't confirm. The last two are the same where the
    // block's own sides, or the hole, take away the part past the axis, which are right
    [Theory]
    [InlineData(17.5, 19.9, 6.5, 8.2, 1.2, 7.4, false)]
    [InlineData(17.5, 19.9, 6.5, 7.28, 1.2, 4, false)]
    [InlineData(13.5, 14.2, 6, 7.2, 0, 0, false)]
    [InlineData(20.2, 17.15, 6.5, 8.19, 1.2, 4, true)]
    [InlineData(17.5, 19.9, 6.5, 8.775, 1.2, 7.4, true)]
    public void A_join_moved_past_its_middle_is_refused_wherever_what_is_left_of_it_lies(double x, double y, double radius, double distance, double hole, double deep, bool right)
    {
        var made = MovedIn(new Vector3D(26.95, 28.4, 29.5), x, y, radius, distance, hole, deep);
        if (right)
        {
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.DoesNotContain(made.Diagnostics, static d => d.Code == OffsetDiagnostics.TooLarge);
            return;
        }
        Assert.True(made.IsFailure);
        Assert.Equal(OffsetDiagnostics.TooLarge, made.Error!.Code);
        Assert.True(made.Error.TryGetValue("radius", out double bend));
        Assert.Equal(radius, bend, 1e-6);
    }

    // Just past the radius the piece past the axis is next to nothing: 0.000139 of the 5,915 made here, which is right but for it. That is said, not refused,
    // up to a part of the distance cubed, so it is the same at any size and in a wide plate: the second, 0.0038 in a plate of 52,000, isn't let through by the
    // plate's own volume
    [Theory]
    [InlineData(1, 27, 5, 5.1, true)]
    [InlineData(0.1, 27, 5, 5.1, true)]
    [InlineData(10, 27, 5, 5.1, true)]
    [InlineData(1, 300, 5, 5.1, true)]
    [InlineData(1, 27, 6.5, 7.28, false)]
    [InlineData(0.1, 27, 6.5, 7.28, false)]
    [InlineData(10, 27, 6.5, 7.28, false)]
    [InlineData(1, 300, 6.5, 7.28, false)]
    public void A_piece_past_its_middle_that_holds_next_to_nothing_is_said(double scale, double side, double radius, double distance, bool said)
    {
        var made = MovedIn(new Vector3D(side, side, 29.5), side / 2, side / 2, radius, distance, 0, 0, scale);
        Assert.Equal(said, made.IsSuccess);
        Diagnostic told = Assert.Single(made.Diagnostics, static d => d.Code == OffsetDiagnostics.TooLarge);
        Assert.Equal(said ? Severity.Warning : Severity.Error, told.Severity);
        if (said)
        {
            Assert.Contains("still holds a piece of a round join, of up to", told.Message);
            Assert.DoesNotContain("too large", told.Message);
            // What the ring's spindle holds from the boss's moved top to its point: the integral of π (√(t² − s²) − R)², s from 0.85 to 1.00499
            Assert.True(told.TryGetValue("volume", out double held));
            Assert.InRange(held / (scale * scale * scale), 0.000138, 0.000146);
        }
    }

    // What couldn't be checked is said beside the piece, not instead of it or lost to it: a side of the block whose bends can't be bounded, or faces with
    // tolerances too large for a face left out to be looked for
    [Theory]
    [InlineData(true, "wasn't checked for folds everywhere")]
    [InlineData(false, "wasn't checked for a face whose offset was left out")]
    public void A_piece_past_its_middle_is_said_beside_what_couldnt_be_checked(bool wavy, string unchecked_)
    {
        Shape part;
        if (wavy)
        {
            BSplineCurve3D spline = BSplineCurve3D.Interpolate([new Point3D(27, 27, 0), new Point3D(13.5, 27.2, 0), new Point3D(0, 27, 0)]).Value;
            Edge wave = Edge.FromCurve(new OffsetCurve3D(spline, 0.01, Direction3D.UnitZ), new Interval(0, spline.LastParameter)).Value;
            Point3D[] ends = [.. wave.AllVertices().Select(static v => v.Point)];
            Point3D right = ends.MaxBy(static e => e.X), left = ends.MinBy(static e => e.X), a = new(0, 0, 0), b = new(27, 0, 0);
            Shape block = Face.FromWire(Wire.FromEdgesInAnyOrder([wave, Edge.Line(left, a).Value, Edge.Line(a, b).Value, Edge.Line(b, right).Value]).Value).Value
                              .Extrude(new Vector3D(0, 0, 29.5)).Value.Shape;
            part = WithBoss(block);
        }
        else
        {
            // 120 times 0.043 is more than the 5.1 asked
            part = new Kerf.Engine.Healing.Fixes.ShapeToleranceFixer().WithTolerance(WithBoss(Solid.Box(new Point3D(0, 0, 0), new Point3D(27, 27, 29.5)).Value.Shape), 0.043, ShapeKind.Face);
        }
        var made = part.ThickSolid([], -5.1, OffsetOptions.Default with { Tolerance = 1e-4, IntersectAllFaces = true, Join = JoinKind.Arc });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Contains(unchecked_, Assert.Single(made.Diagnostics, static d => d.Code == OffsetDiagnostics.Unverified).Message);
        Diagnostic piece = Assert.Single(made.Diagnostics, static d => d.Code == OffsetDiagnostics.TooLarge);
        Assert.Equal(Severity.Warning, piece.Severity);
        Assert.Contains("still holds a piece of a round join", piece.Message);

        static Shape WithBoss(Shape block) => Assert.Single(
            block.Fuse(Solid.Cylinder(5, 5.25, new Frame3D(new Point3D(13.5, 13.5, 28.5), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape).Value.Shape.AllSolids());
    }

    // A side bulging out to a radius of 5.30, moved in by 5.353, folds no deeper than the engine's fit, which is a warning. It hid what was looked for after it:
    // the piece of a boss's join, 72 times what is let through for a radius of 5. With 5.2 the piece is let through and said beside the fold, each boss's counted;
    // with 6 there is none
    [Theory]
    [InlineData(5, 1, 0)]
    [InlineData(5.2, 1, 1)]
    [InlineData(5.2, 2, 2)]
    [InlineData(6, 1, 0)]
    public void A_fold_within_the_engines_fit_hides_no_piece(double radius, int bosses, int pieces)
    {
        Edge bulge = Edge.FromCurve(BSplineCurve3D.Interpolate([new Point3D(40, 34, 0), new Point3D(28, 34, 0), new Point3D(20, 37.435, 0), new Point3D(12, 34, 0), new Point3D(0, 34, 0)]).Value).Value;
        Point3D a = new(0, 34, 0), b = new(0, 0, 0), c = new(40, 0, 0), d = new(40, 34, 0);
        Shape part = Face.FromWire(Wire.FromEdges([bulge, Edge.Line(a, b).Value, Edge.Line(b, c).Value, Edge.Line(c, d).Value]).Value, true).Value.Extrude(new Vector3D(0, 0, 29.5)).Value.Shape;
        foreach (double x in bosses == 1 ? new[] { 20.0 } : [10, 30])
        {
            part = part.Fuse(Solid.Cylinder(radius, 5.25, new Frame3D(new Point3D(x, 14, 28.5), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape).Value.Shape;
        }
        var made = Assert.Single(part.AllSolids()).ThickSolid([], -5.353, OffsetOptions.Default with { Tolerance = 1e-5, IntersectAllFaces = true, Join = JoinKind.Arc });
        if (radius == 5)
        {
            // The build fails at the part's own size, which stands as the error; what the copy made at another scale is refused for the piece
            Assert.True(made.IsFailure);
            Diagnostic refused = Assert.Single(made.Diagnostics, static d => d.Code == OffsetDiagnostics.TooLarge && d.IsError);
            Assert.Contains("the round join along an edge was moved 5.353 into a hollow bend of radius 5,", refused.Message);
            return;
        }
        Assert.True(made.IsSuccess, made.Error?.Message);
        Diagnostic[] told = [.. made.Diagnostics.Where(static d => d.Code == OffsetDiagnostics.TooLarge)];
        Assert.All(told, static d => Assert.Equal(Severity.Warning, d.Severity));
        Assert.Single(told, static d => d.Message.Contains("folds over itself slightly", StringComparison.Ordinal));
        Assert.Equal(pieces, told.Sum(static d => d.TryGetValue("pieces", out double held) ? (int)held : 0));
        Assert.Equal(pieces == 0 ? 1 : 2, told.Length);
    }

    private static Result<ShapeWithHistory<Shape>> MovedIn(Vector3D size, double x, double y, double radius, double distance, double hole, double deep, double scale = 1)
    {
        Shape block = Solid.Box(new Point3D(0, 0, 0), new Point3D(size.X * scale, size.Y * scale, size.Z * scale)).Value.Shape;
        block = block.Fuse(Post(x, y, radius, size.Z - 1, size.Z + 4.25)).Value.Shape;
        if (hole > 0)
        {
            block = block.Cut(Post(13.65, 11.2, hole, size.Z - deep, size.Z + 10)).Value.Shape;
        }
        return Assert.Single(block.AllSolids()).ThickSolid([], -distance * scale, OffsetOptions.Default with { Tolerance = 1e-4 * Math.Min(1, scale), IntersectAllFaces = true, Join = JoinKind.Arc });

        Shape Post(double px, double py, double r, double from, double to) =>
            Solid.Cylinder(r * scale, (to - from) * scale, new Frame3D(new Point3D(px * scale, py * scale, from * scale), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
    }
}
