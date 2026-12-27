// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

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
}
