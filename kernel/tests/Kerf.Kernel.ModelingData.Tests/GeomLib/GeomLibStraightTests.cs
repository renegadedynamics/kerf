// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// GeomLib.ExtendSurfStraight (decision 2893, the owner's decision 9): past the bound, every iso across it goes on along its
/// tangent line there; inside, the surface is unchanged; the join is C1; the caller's surface is never changed.
/// </summary>
public class GeomLibStraightTests
{
    private static NCollection_Array1<double> Reals(params double[] theValues)
    {
        NCollection_Array1<double> anArray = new(1, theValues.Length);
        for (int i = 0; i < theValues.Length; i++)
        {
            anArray[i + 1] = theValues[i];
        }
        return anArray;
    }

    private static BSplineSurface Sheet(bool theRational)
    {
        NCollection_Array2<Point3D> aPoles = new(1, 5, 1, 4);
        NCollection_Array2<double> aWeights = new(1, 5, 1, 4);
        for (int i = 1; i <= 5; i++)
        {
            for (int j = 1; j <= 4; j++)
            {
                aPoles[i, j] = new Point3D(i + 0.3 * j, j, 0.4 * Math.Sin(i + 2.0 * j) + 0.1 * i * i);
                aWeights[i, j] = theRational ? 1.0 + 0.2 * ((i + 2 * j) % 3) : 1.0;
            }
        }
        NCollection_Array1<int> aUMults = new(1, 3);
        aUMults[1] = 4;
        aUMults[2] = 1;
        aUMults[3] = 4;
        NCollection_Array1<int> aVMults = new(1, 2);
        aVMults.Init(4);
        return theRational
            ? new BSplineSurface(aPoles, aWeights, Reals(0, 0.4, 1), Reals(0, 1), aUMults, aVMults, 3, 3)
            : new BSplineSurface(aPoles, Reals(0, 0.4, 1), Reals(0, 1), aUMults, aVMults, 3, 3);
    }

    // The largest distance of the extension's points from the tangent lines of the isos across the bound, and of the surface
    // inside from the original, and the jump of the derivative across the bound (as a part of its size)
    private static (double OffLine, double Inside, double Jump) Measure(Surface theOriginal, Surface theExtended, bool theInU,
                                                                         bool theAfter, double theBound, double theW0, double theW1)
    {
        theExtended.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        double aFar = theInU ? (theAfter ? u2 : u1) : (theAfter ? v2 : v1);
        double anOff = 0, anInside = 0, aJump = 0;
        for (int k = 0; k <= 20; k++)
        {
            double w = theW0 + (theW1 - theW0) * k / 20.0;
            (double, double) Uv(double t) => theInU ? (t, w) : (w, t);
            var (bu, bv) = Uv(theBound);
            theOriginal.D1(bu, bv, out Point3D p, out Vector3D du, out Vector3D dv);
            Vector3D d = theInU ? du : dv;
            Direction3D tangent = new(d);
            for (int m = 1; m <= 10; m++)
            {
                var (eu, ev) = Uv(theBound + (aFar - theBound) * m / 10.0);
                Vector3D r = new(p, theExtended.Value(eu, ev));
                anOff = Math.Max(anOff, r.Crossed(new Vector3D(tangent)).Magnitude);
                var (iu, iv) = Uv(theBound - (aFar - theBound) * m / 40.0);
                anInside = Math.Max(anInside, theOriginal.Value(iu, iv).DistanceTo(theExtended.Value(iu, iv)));
            }
            const double h = 1e-7;
            var (au, av) = Uv(theBound - h * Math.Sign(aFar - theBound));
            var (cu, cv) = Uv(theBound + h * Math.Sign(aFar - theBound));
            theExtended.D1(au, av, out _, out Vector3D eu1, out Vector3D ev1);
            theExtended.D1(cu, cv, out _, out Vector3D eu2, out Vector3D ev2);
            aJump = Math.Max(aJump, (theInU ? eu2 - eu1 : ev2 - ev1).Magnitude / d.Magnitude);
        }
        return (anOff, anInside, aJump);
    }

    [Theory]
    [InlineData(false, true, true)]
    [InlineData(false, true, false)]
    [InlineData(false, false, true)]
    [InlineData(true, true, true)]
    [InlineData(true, false, false)]
    public void A_B_spline_goes_on_along_its_tangents(bool theRational, bool theInU, bool theAfter)
    {
        BSplineSurface aSheet = Sheet(theRational);
        aSheet.Freeze();
        Surface aSurface = aSheet;
        global::Kerf.Engine.Geometry.Library.GeomLib.ExtendSurfStraight(ref aSurface, 2.0, theInU, theAfter);
        BSplineSurface anExt = Assert.IsType<BSplineSurface>(aSurface);
        Assert.NotSame(aSheet, anExt);
        aSheet.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        Assert.Equal((0.0, 1.0, 0.0, 1.0), (u1, u2, v1, v2));
        double aBound = theInU ? (theAfter ? u2 : u1) : (theAfter ? v2 : v1);
        var (anOff, anInside, aJump) = Measure(aSheet, anExt, theInU, theAfter, aBound, 0, 1);
        Assert.True(anOff < (theRational ? 1e-8 : 1e-12), $"off its tangent lines by {anOff:E3}");
        Assert.True(anInside < 1e-12, $"changed inside by {anInside:E3}");
        Assert.True(aJump < 1e-5, $"derivative jumps by {aJump:E3}");
        // C1 by its knots too (an offset surface of it needs that)
        Assert.True((theInU ? anExt.UMultiplicities : anExt.VMultiplicities).Skip(1).SkipLast(1).All(m => m <= 2));
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_cylinder_goes_on_along_its_tangent_plane(bool theAfter)
    {
        CylindricalSurface aCylinder = new(new CoordinateSystem(), 11);
        Surface aSurface = new TrimmedSurface(aCylinder, 0, Math.PI / 2, 0, 10);
        global::Kerf.Engine.Geometry.Library.GeomLib.ExtendSurfStraight(ref aSurface, 5.0, true, theAfter);
        Assert.IsType<BSplineSurface>(aSurface);
        var (anOff, anInside, aJump) = Measure(aCylinder, aSurface, true, theAfter, theAfter ? Math.PI / 2 : 0, 0, 10);
        Assert.True(anOff < 1e-8, $"off its tangent plane by {anOff:E3}");
        Assert.True(anInside < 1e-8, $"off the cylinder by {anInside:E3}");
        Assert.True(aJump < 1e-5, $"derivative jumps by {aJump:E3}");
    }

    [Fact]
    public void A_cylinder_along_its_lines_is_trimmed_further()
    {
        Surface aSurface = new TrimmedSurface(new CylindricalSurface(new CoordinateSystem(), 11), 0, 1, 0, 10);
        global::Kerf.Engine.Geometry.Library.GeomLib.ExtendSurfStraight(ref aSurface, 5.0, false, true);
        TrimmedSurface aTrimmed = Assert.IsType<TrimmedSurface>(aSurface);
        aTrimmed.ParameterBounds(out _, out _, out _, out double v2);
        Assert.Equal(15.0, v2);
    }

    // The ogive (0, 10), (6, 6), (10, 0) revolved about z, as Revolve makes it, and its offset by d
    private static RevolutionSurface Ogive()
    {
        NCollection_Array1<Point3D> aPoles = new(1, 3);
        aPoles[1] = new Point3D(0, 0, 10);
        aPoles[2] = new Point3D(6, 0, 6);
        aPoles[3] = new Point3D(10, 0, 0);
        return new RevolutionSurface(new BezierCurve3D(aPoles), new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(0.3)]
    [InlineData(-0.3)]
    public void A_whole_turn_of_an_offset_surface_of_revolution_goes_on_as_a_surface_of_revolution(double theOffset)
    {
        OffsetSurface anOffset = new(Ogive(), theOffset);
        Surface aSurface = new TrimmedSurface(anOffset, 0, 2 * Math.PI, 0, 1);
        global::Kerf.Engine.Geometry.Library.GeomLib.ExtendSurfStraight(ref aSurface, 1.0, false, false);
        RevolutionSurface aTurn = Assert.IsType<RevolutionSurface>(aSurface);
        aTurn.ParameterBounds(out _, out _, out double v1, out double v2);
        Assert.Equal(1.0, v2, 12);
        // Inside: the offset surface; past the pole: its tangent line there, for a length of 1
        foreach (double u in new[] { 0.0, 1.0, 4.0 })
        {
            foreach (double v in new[] { 0.2, 0.5, 0.9 })
            {
                Assert.True(aTurn.Value(u, v).DistanceTo(anOffset.Value(u, v)) < 1e-9);
            }
            anOffset.D1(u, 0, out Point3D aP, out _, out Vector3D aDv);
            Point3D aFar = aTurn.Value(u, v1);
            Assert.Equal(1.0, aFar.DistanceTo(aP), 9);
            Assert.True(new Vector3D(aP, aFar).Crossed(aDv).Magnitude / aDv.Magnitude < 1e-9);
        }
    }

    // Decision 2898: the offset of an extrusion of a degree-2 B-spline with a C1 knot (its speed jumps there, and an approximation
    // of the offset surface was 3.4e-3 out in a volume, unsaid) is carried on as the offset of its basis carried on: exact
    // inside, on the tangent lines past the bound
    [Theory]
    [InlineData(1.0, true)]
    [InlineData(-0.3, false)]
    public void An_offset_of_an_extrusion_with_a_C1_knot_goes_on_exactly(double theOffset, bool theAfter)
    {
        NCollection_Array1<Point3D> aPoles = new(1, 5);
        (double, double)[] aXy = [(0, 0), (2, 10), (5, 7), (8, 3), (10, 0)];
        for (int i = 0; i < 5; i++)
        {
            aPoles[i + 1] = new Point3D(aXy[i].Item1, aXy[i].Item2, 0);
        }
        NCollection_Array1<int> aMults = new(1, 4);
        aMults[1] = 3;
        aMults[2] = 1;
        aMults[3] = 1;
        aMults[4] = 3;
        BSplineCurve3D aCurve = new(aPoles, Reals(0, 0.5, 0.98, 1), aMults, 2);
        OffsetSurface anOffset = new(new TrimmedSurface(new ExtrusionSurface(aCurve, new Direction3D(0, 0, 1)), 0, 1, 0, 10), theOffset);
        Surface aSurface = new TrimmedSurface(anOffset, 0, 1, 0, 10);
        global::Kerf.Engine.Geometry.Library.GeomLib.ExtendSurfStraight(ref aSurface, 2.0, true, theAfter);
        Assert.IsType<OffsetSurface>(aSurface);
        var (anOff, anInside, _) = Measure(anOffset, aSurface, true, theAfter, theAfter ? 1 : 0, 0, 10);
        Assert.True(anOff < 1e-10, $"off the tangent lines by {anOff}");
        Assert.True(anInside < 1e-10, $"inside, off the offset by {anInside}");
    }

    // Decision 2898: a quarter of a sphere is made a B-spline over its own parameters (cos u and sin u to 1e-12, its meridian
    // circle so too) before it is carried on straight: inside, the sphere to a few 1e-9, where an approximation within the
    // confusion tolerance was taken before
    [Fact]
    public void A_sector_of_a_sphere_goes_on_over_its_own_parameters()
    {
        SphericalSurface aSphere = new(new CoordinateSystem(new Point3D(1, 2, 3), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 10);
        Surface aSurface = new TrimmedSurface(aSphere, 0.2, 0.2 + Math.PI / 2, -0.5, 0.7);
        global::Kerf.Engine.Geometry.Library.GeomLib.ExtendSurfStraight(ref aSurface, 3.0, true, true);
        var (anOff, anInside, aJump) = Measure(aSphere, aSurface, true, true, 0.2 + Math.PI / 2, -0.5, 0.7);
        // (the tangent read from the turn's polynomial, within 1e-12 of cos and sin: a few 1e-9 over the length of 3)
        Assert.True(anOff < 1e-8, $"off the tangent lines by {anOff}");
        Assert.True(anInside < 1e-8, $"inside, off the sphere by {anInside}");
        Assert.True(aJump < 1e-5, $"its derivative jumps by {aJump}");
    }
}
