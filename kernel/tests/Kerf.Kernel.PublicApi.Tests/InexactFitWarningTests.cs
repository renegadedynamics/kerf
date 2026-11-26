// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// An approximation the engine keeps further off than its tolerance, with no exact form to fall back on, is said by the
/// operation that made it: <c>geometry.conversion-inexact</c>, with <c>largest</c> and <c>tolerance</c> (decision 11303).
/// </summary>
public class InexactFitWarningTests
{
    private static (Wire Profile, Wire Spine) Bend()
    {
        Wire profile = Wire.FromEdges([Edge.Circle(new Circle3D(Frame3D.World, 1)).Value]).Value;
        Curve3D cubic = new BezierCurve3D([new Point3D(0, 0, 0), new Point3D(0, 0, 15), new Point3D(15, 15, 15), new Point3D(15, 15, 0)]);
        return (profile, Wire.FromEdges([Edge.FromCurve(cubic).Value]).Value);
    }

    [Theory]
    [InlineData(1e-4)]
    [InlineData(1e-9)]
    public void A_sweep_within_its_tolerance_says_nothing_of_it(double tolerance)
    {
        // The swept surface is OCCT's approximation, kept whatever its error, which the sweep now says where it's past the
        // tolerance asked; this one comes within it, even at 1e-9 (3.7e-10)
        var (profile, spine) = Bend();
        Result<Built<Shape>> swept = Sweeps.Sweep(profile, spine, new SweepOptions { Tolerance = tolerance });
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.DoesNotContain(swept.Diagnostics, d => d.Code == GeometryOperations.ConversionInexact);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void A_spindle_torus_less_than_a_whole_turn_of_its_tube_is_written_to_STEP_on_its_surface(bool offset)
    {
        // The STEP writer turns a torus whose tube passes through its axis, or an offset of one, into a surface of
        // revolution of the tube's circle, converted to a B-spline where the face is less than a whole turn of the tube:
        // the review's case through ShapeConstruct's conversion (decision 11303). A circle's approximation is kept only
        // within its tolerance, and the circle converts exactly otherwise, so the surface read back is the face's, at the
        // same parameters, with nothing said. (The face's boundary read back isn't checked here: see decision 11303.)
        var torus = new ToroidalSurface(new CoordinateSystem(Point3D.Origin, Direction3D.UnitZ, Direction3D.UnitX), 2, 3);
        Surface surface = offset ? new OffsetSurface(torus, 0.5) : torus;
        var face = ShapeFactory.FromSurface(surface, (new Interval(0, Math.PI), new Interval(0.5, 2.5))).Value;
        var stream = new MemoryStream();
        Result written = Step.Write(face, stream);
        Assert.True(written.IsSuccess, written.Error?.Message);
        Assert.Empty(written.Diagnostics);
        Face read = Assert.Single(Step.Read(new MemoryStream(stream.ToArray())).Value.ToShape().AllFaces());
        Assert.True(read.TryGetSurface(out Surface? back));
        double worst = 0;
        for (int i = 0; i <= 10; i++)
        {
            for (int j = 0; j <= 10; j++)
            {
                double u = Math.PI * i / 10, v = 0.5 + 2.0 * j / 10;
                worst = Math.Max(worst, surface.Evaluate(u, v).DistanceTo(back!.Evaluate(u, v)));
            }
        }

        Assert.True(worst < 1e-6, $"{worst} off");
    }
}
