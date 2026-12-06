// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Booleans of a solid and its copy moved a little (decision 5602; OCCT #1766): right, or refused, never an empty cut or a
/// common of the whole first solid passed as a success. Exact figures: two spheres of radius r, d apart, differ by
/// π r² d − π d³ / 12; a box moved along its diagonal keeps a cube of its side less the move along each axis; tori moved
/// along their axis keep, by Pappus, their circle's lens with its copy times 2π R.
/// </summary>
public class NearCoincidentBooleanTests
{
    private static Shape Sphere(double r, Vector3D at) => Solid.Sphere(r, new Frame3D(new Point3D(at.X, at.Y, at.Z), Direction3D.UnitZ)).Value.Shape;

    private static double SphereCut(double r, double d) => Math.PI * r * r * d - Math.PI * d * d * d / 12;

    private static double Lens(double r, double d) => 2 * r * r * Math.Acos(d / (2 * r)) - d / 2 * Math.Sqrt(4 * r * r - d * d);

    private static double Volume(Result<Built<Shape>> made) => made.Value.Shape.Children.Any() ? made.Value.Shape.IntegrateVolume() : 0;

    // Spheres of radius 100 moved along x: the circle where they cross passes within d / 2 of both spheres' poles, which
    // OCCT can't split by, and the cut came back empty, the common the whole first sphere, the fuse short by 0.14 at 1e-3
    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e-4)]
    [InlineData(1e-5)]
    public void Spheres_moved_past_their_poles_are_cut_loudly_and_their_common_and_fuse_kept_to_their_tolerance(double d)
    {
        Shape a = Sphere(100, new Vector3D(0, 0, 0)), b = Sphere(100, new Vector3D(d, 0, 0));
        double cut = SphereCut(100, d), whole = 4.0 / 3 * Math.PI * 1e6;

        Result<Built<Shape>> cutMade = BooleanOperations.Cut([a], [b]);
        Assert.True(cutMade.IsFailure);
        Assert.Equal(DiagnosticCode.InvalidResult, cutMade.Error!.Code);
        Assert.Contains("it's empty", cutMade.Error.Message, StringComparison.Ordinal);

        // Made the other way round, the common is the lens: the section's edges, grown to d / 2 over the poles, leave its
        // volume 4.5e-3 of the crescent off, within that tolerance; no point of a 90 by 90 grid through the crescent is
        // on the wrong side
        Result<Built<Shape>> common = BooleanOperations.Common([a], [b]);
        Assert.True(common.IsSuccess, common.Error?.Message);
        Assert.Equal(whole - cut, Volume(common), 0.01 * cut);
        Result<Built<Shape>> fuse = BooleanOperations.Fuse([a], [b]);
        Assert.True(fuse.IsSuccess, fuse.Error?.Message);
        Assert.Equal(whole + cut, Volume(fuse), 0.01 * cut);
        // Each says its section circles' tolerance grew from the inputs' 1e-7 (decision 5605): to d / 2 at 1e-3 and 1e-4,
        // 5000 and 500 times; at 1e-5, 50 times, it isn't said
        if (d >= 1e-4)
        {
            Assert.Contains(common.Diagnostics, w => w.Code == BooleanOperations.ToleranceGrown && !w.IsError);
            Assert.Contains(fuse.Diagnostics, w => w.Code == BooleanOperations.ToleranceGrown && !w.IsError);
        }
    }

    // Of radius 1, 1e-4 apart, the check's refusal makes it again with its crossings held apart, which is right
    [Fact]
    public void Small_spheres_moved_past_their_poles_are_made_right_again()
    {
        Shape a = Sphere(1, new Vector3D(0, 0, 0)), b = Sphere(1, new Vector3D(1e-4, 0, 0));
        double cut = SphereCut(1, 1e-4), whole = 4.0 / 3 * Math.PI;
        Assert.Equal(cut, Volume(BooleanOperations.Cut([a], [b])), 1e-3 * cut);
        Assert.Equal(whole - cut, Volume(BooleanOperations.Common([a], [b])), 1e-3 * cut);
        Assert.Equal(whole + cut, Volume(BooleanOperations.Fuse([a], [b])), 1e-3 * cut);
    }

    // Moved along their diagonal, the circle keeps clear of the poles, and every Boolean is right down to 1e-6
    [Theory]
    [InlineData(1e-2)]
    [InlineData(1e-3)]
    [InlineData(1e-4)]
    [InlineData(1e-5)]
    [InlineData(1e-6)]
    public void Spheres_moved_along_their_diagonal_are_right(double d)
    {
        double s = d / Math.Sqrt(3);
        Shape a = Sphere(100, new Vector3D(0, 0, 0)), b = Sphere(100, new Vector3D(s, s, s));
        double cut = SphereCut(100, d), whole = 4.0 / 3 * Math.PI * 1e6;
        Assert.Equal(cut, Volume(BooleanOperations.Cut([a], [b])), 2e-3 * cut);
        Assert.Equal(whole - cut, Volume(BooleanOperations.Common([a], [b])), 2e-3 * cut);
        Assert.Equal(whole + cut, Volume(BooleanOperations.Fuse([a], [b])), 2e-3 * cut);
    }

    [Theory]
    [InlineData(1e-2)]
    [InlineData(1e-3)]
    [InlineData(1e-4)]
    [InlineData(1e-5)]
    public void Boxes_moved_along_their_diagonal_are_right(double d)
    {
        double s = d / Math.Sqrt(3);
        Shape a = Solid.Box(10, 10, 10).Value.Shape;
        Shape b = Solid.Box(10, 10, 10, new Frame3D(new Point3D(s, s, s), Direction3D.UnitZ)).Value.Shape;
        double common = Math.Pow(10 - s, 3);
        Assert.Equal(1000 - common, Volume(BooleanOperations.Cut([a], [b])), 1e-9);
        Assert.Equal(common, Volume(BooleanOperations.Common([a], [b])), 1e-9);
        Assert.Equal(2000 - common, Volume(BooleanOperations.Fuse([a], [b])), 1e-9);
    }

    [Theory]
    [InlineData(1e-2)]
    [InlineData(1e-4)]
    [InlineData(1e-5)]
    [InlineData(1e-6)]
    public void Tori_moved_along_their_axis_are_right(double d)
    {
        Shape a = Solid.Torus(20, 5).Value.Shape;
        Shape b = Solid.Torus(20, 5, new Frame3D(new Point3D(0, 0, d), Direction3D.UnitZ)).Value.Shape;
        double common = 2 * Math.PI * 20 * Lens(5, d), whole = 2 * Math.PI * 20 * Math.PI * 25;
        Assert.Equal(whole - common, Volume(BooleanOperations.Cut([a], [b])), 1e-3 * (whole - common));
        Assert.Equal(common, Volume(BooleanOperations.Common([a], [b])), 1e-3 * (whole - common));
        Assert.Equal(2 * whole - common, Volume(BooleanOperations.Fuse([a], [b])), 1e-3 * (whole - common));
    }

    [Theory]
    [InlineData(1e-2)]
    [InlineData(1e-3)]
    [InlineData(1e-4)]
    [InlineData(1e-5)]
    public void Cylinders_moved_across_and_along_their_axis_are_right(double d)
    {
        double s = d / Math.Sqrt(2);
        Shape a = Solid.Cylinder(10, 50).Value.Shape;
        Shape b = Solid.Cylinder(10, 50, new Frame3D(new Point3D(s, 0, s), Direction3D.UnitZ)).Value.Shape;
        double common = Lens(10, s) * (50 - s), whole = Math.PI * 100 * 50;
        Assert.Equal(whole - common, Volume(BooleanOperations.Cut([a], [b])), 1e-3 * (whole - common));
        Assert.Equal(common, Volume(BooleanOperations.Common([a], [b])), 1e-3 * (whole - common));
        Assert.Equal(2 * whole - common, Volume(BooleanOperations.Fuse([a], [b])), 1e-3 * (whole - common));
    }

    // Within ten times their tolerances (1e-7) the inputs are the same solid to every rule, and an empty cut stands: the
    // check says nothing there, as the margin of tolerance says nothing
    [Fact]
    public void Inputs_within_ten_times_their_tolerances_are_one_solid()
    {
        Shape a = Sphere(100, new Vector3D(0, 0, 0)), b = Sphere(100, new Vector3D(1e-7, 0, 0));
        Result<Built<Shape>> cut = BooleanOperations.Cut([a], [b]);
        Assert.True(cut.IsSuccess);
        Assert.Equal(0, Volume(cut));
    }

    // An ordinary Boolean says nothing of its tolerance (decision 5605): a T of two cylinders grows a vertex to 5.3e-4 where
    // its crossings meet, which says only where that point is, and a hole widened from a tube's bore has B-spline sections
    // approximated to 1.3e-4, their approximation's error, not a growth
    [Fact]
    public void An_ordinary_cut_and_fuse_say_nothing_of_their_tolerance()
    {
        Shape block = Solid.Box(100, 60, 20).Value.Shape;
        Shape hole = Solid.Cylinder(5, 40, new Frame3D(new Point3D(30, 30, -10), Direction3D.UnitZ)).Value.Shape;
        Shape boss = Solid.Cylinder(3, 5, new Frame3D(new Point3D(70, 30, 20), Direction3D.UnitZ)).Value.Shape;
        Shape ball = Solid.Sphere(8, new Frame3D(new Point3D(100, 60, 20), Direction3D.UnitZ)).Value.Shape;
        Shape rod = Solid.Cylinder(10, 100).Value.Shape;
        Shape branch = Solid.Cylinder(6, 50, new Frame3D(new Point3D(0, -40, 50), Direction3D.UnitY)).Value.Shape;
        Shape tube = BooleanOperations.Cut([Solid.Cylinder(20, 60).Value.Shape], [Solid.Cylinder(15, 80, new Frame3D(new Point3D(0, 0, -10), Direction3D.UnitZ)).Value.Shape]).Value.Shape;
        Shape radial = Solid.Cylinder(3, 30, new Frame3D(new Point3D(0, 0, 30), Direction3D.UnitY)).Value.Shape;
        foreach (Result<Built<Shape>> made in new[] { BooleanOperations.Cut([block], [hole]), BooleanOperations.Fuse([block], [boss]),
                                                       BooleanOperations.Cut([block], [ball]), BooleanOperations.Fuse([rod], [branch]),
                                                       BooleanOperations.Cut([tube], [radial]) })
        {
            Assert.True(made.IsSuccess);
            Assert.DoesNotContain(made.Diagnostics, w => w.Code == BooleanOperations.ToleranceGrown);
        }
    }
}
