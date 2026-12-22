// Port of: src/FoundationClasses/TKMath/GTests/Convert_CompBezierCurvesToBSplineCurve_Test.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 2025-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Conversion;

using Kerf.Geometry;

namespace Kerf.Kernel.Foundation.Tests;

public class Convert_CompBezierCurvesToBSplineCurveTest
{
    [Fact]
    public void SingleLinearBezier()
    {
        CompBezierCurvesToBSplineCurve aConv = new();

        NCollection_Array1<Point3D> aPoles = new(1, 2);
        aPoles[1] = new Point3D(0.0, 0.0, 0.0);
        aPoles[2] = new Point3D(1.0, 1.0, 0.0);

        aConv.AddCurve(aPoles);
        aConv.Perform();

        Assert.True(aConv.Degree() >= 1);
        Assert.Equal(2, aConv.PoleCount);
        Assert.Equal(2, aConv.KnotCount);

        NCollection_Array1<Point3D> aResPoles = new(1, aConv.PoleCount);
        aConv.Poles(aResPoles);
        Assert.Equal(0.0, aResPoles[1].X, 1.0e-15);
        Assert.Equal(1.0, aResPoles[2].X, 1.0e-15);
    }

    [Fact]
    public void SingleCubicBezier()
    {
        CompBezierCurvesToBSplineCurve aConv = new();

        NCollection_Array1<Point3D> aPoles = new(1, 4);
        aPoles[1] = new Point3D(0.0, 0.0, 0.0);
        aPoles[2] = new Point3D(1.0, 2.0, 0.0);
        aPoles[3] = new Point3D(3.0, 2.0, 0.0);
        aPoles[4] = new Point3D(4.0, 0.0, 0.0);

        aConv.AddCurve(aPoles);
        aConv.Perform();

        Assert.Equal(3, aConv.Degree());
        Assert.Equal(4, aConv.PoleCount);
        Assert.Equal(2, aConv.KnotCount);
    }

    [Fact]
    public void TwoAdjacentBeziers_C0()
    {
        CompBezierCurvesToBSplineCurve aConv = new();

        // First linear segment
        NCollection_Array1<Point3D> aPoles1 = new(1, 2);
        aPoles1[1] = new Point3D(0.0, 0.0, 0.0);
        aPoles1[2] = new Point3D(1.0, 1.0, 0.0);

        // Second linear segment, adjacent but not tangent
        NCollection_Array1<Point3D> aPoles2 = new(1, 2);
        aPoles2[1] = new Point3D(1.0, 1.0, 0.0);
        aPoles2[2] = new Point3D(2.0, 0.0, 0.0);

        aConv.AddCurve(aPoles1);
        aConv.AddCurve(aPoles2);
        aConv.Perform();

        Assert.True(aConv.Degree() >= 1);
        Assert.Equal(3, aConv.KnotCount);

        NCollection_Array1<Point3D> aResPoles = new(1, aConv.PoleCount);
        NCollection_Array1<double> aKnots = new(1, aConv.KnotCount);
        NCollection_Array1<int> aMults = new(1, aConv.KnotCount);
        aConv.Poles(aResPoles);
        aConv.KnotsAndMults(aKnots, aMults);

        // First and last knot multiplicities should be degree+1
        Assert.Equal(aConv.Degree() + 1, aMults[1]);
        Assert.Equal(aConv.Degree() + 1, aMults[aConv.KnotCount]);
    }

    [Fact]
    public void TwoAdjacentBeziers_C1()
    {
        CompBezierCurvesToBSplineCurve aConv = new();

        // Two cubic Beziers with parallel tangent at junction
        NCollection_Array1<Point3D> aPoles1 = new(1, 4);
        aPoles1[1] = new Point3D(0.0, 0.0, 0.0);
        aPoles1[2] = new Point3D(1.0, 1.0, 0.0);
        aPoles1[3] = new Point3D(2.0, 1.0, 0.0);
        aPoles1[4] = new Point3D(3.0, 0.0, 0.0);

        NCollection_Array1<Point3D> aPoles2 = new(1, 4);
        aPoles2[1] = new Point3D(3.0, 0.0, 0.0);
        aPoles2[2] = new Point3D(4.0, -1.0, 0.0);
        aPoles2[3] = new Point3D(5.0, -1.0, 0.0);
        aPoles2[4] = new Point3D(6.0, 0.0, 0.0);

        aConv.AddCurve(aPoles1);
        aConv.AddCurve(aPoles2);
        aConv.Perform();

        Assert.Equal(3, aConv.Degree());
        Assert.Equal(3, aConv.KnotCount);

        // Check that junction has multiplicity Degree-1 (C1)
        NCollection_Array1<int> aMults = new(1, aConv.KnotCount);
        NCollection_Array1<double> aKnots = new(1, aConv.KnotCount);
        aConv.KnotsAndMults(aKnots, aMults);
        Assert.Equal(aConv.Degree() - 1, aMults[2]);
    }

    [Fact]
    public void MixedDegreeBeziers()
    {
        CompBezierCurvesToBSplineCurve aConv = new();

        // Linear segment
        NCollection_Array1<Point3D> aPoles1 = new(1, 2);
        aPoles1[1] = new Point3D(0.0, 0.0, 0.0);
        aPoles1[2] = new Point3D(1.0, 0.0, 0.0);

        // Cubic segment
        NCollection_Array1<Point3D> aPoles2 = new(1, 4);
        aPoles2[1] = new Point3D(1.0, 0.0, 0.0);
        aPoles2[2] = new Point3D(2.0, 1.0, 0.0);
        aPoles2[3] = new Point3D(3.0, 1.0, 0.0);
        aPoles2[4] = new Point3D(4.0, 0.0, 0.0);

        aConv.AddCurve(aPoles1);
        aConv.AddCurve(aPoles2);
        aConv.Perform();

        // Degree should be raised to the maximum
        Assert.Equal(3, aConv.Degree());
    }

    // Upstream's 3270746444 (#1585): two Béziers whose tangents reverse at their join meet at a cusp, which is kept: the
    // join's multiplicity is the degree and the curve reaches the cusp. 8.0.1 took opposite tangents for coherent and
    // joined them as smooth (multiplicity degree - 1, the cusp's pole dropped), so the curve turned back at 0.75 short of
    // it (decision 2966).
    [Fact]
    public void OppositeTangentsKeepCusp3d()
    {
        NCollection_Array1<Point3D> aFirst = new(1, 3);
        NCollection_Array1<Point3D> aSecond = new(1, 3);
        aFirst[1] = new Point3D(0, 0, 0);
        aFirst[2] = new Point3D(0.5, 0, 0);
        aFirst[3] = new Point3D(1, 0, 0);
        aSecond[1] = aFirst[3];
        aSecond[2] = aFirst[2];
        aSecond[3] = aFirst[1];
        CompBezierCurvesToBSplineCurve aConverter = new();
        aConverter.AddCurve(aFirst);
        aConverter.AddCurve(aSecond);
        aConverter.Perform();
        Assert.Equal(3, aConverter.KnotCount);
        NCollection_Array1<double> aKnots = new(1, 3);
        NCollection_Array1<int> aMults = new(1, 3);
        aConverter.KnotsAndMults(aKnots, aMults);
        Assert.Equal(2, aMults[2]);
        NCollection_Array1<Point3D> aPoles = new(1, aConverter.PoleCount);
        aConverter.Poles(aPoles);
        // At a knot of multiplicity the degree the curve passes through the pole there: the cusp, (1, 0, 0)
        Assert.Equal(5, aConverter.PoleCount);
        Assert.Equal(1.0, aPoles[3].X);
    }

    // The joins that were smooth stay so: tangents in the same sense give multiplicity degree - 1 as before, and a right
    // angle stays a corner (decision 2966).
    [Theory]
    [InlineData(1.5, 0.0, 1)]
    [InlineData(1.0, 0.5, 2)]
    public void SameSenseTangentsStillJoinSmoothly(double theX, double theY, int theMult)
    {
        NCollection_Array1<Point3D> aFirst = new(1, 3);
        NCollection_Array1<Point3D> aSecond = new(1, 3);
        aFirst[1] = new Point3D(0, 0, 0);
        aFirst[2] = new Point3D(0.5, 0, 0);
        aFirst[3] = new Point3D(1, 0, 0);
        aSecond[1] = aFirst[3];
        aSecond[2] = new Point3D(theX, theY, 0);
        aSecond[3] = new Point3D(2, 1, 0);
        CompBezierCurvesToBSplineCurve aConverter = new();
        aConverter.AddCurve(aFirst);
        aConverter.AddCurve(aSecond);
        aConverter.Perform();
        NCollection_Array1<double> aKnots = new(1, aConverter.KnotCount);
        NCollection_Array1<int> aMults = new(1, aConverter.KnotCount);
        aConverter.KnotsAndMults(aKnots, aMults);
        Assert.Equal(theMult, aMults[2]);
    }
}

public class Convert_CompBezierCurves2dToBSplineCurve2dTest
{
    [Fact]
    public void SingleLinear2d()
    {
        CompBezierCurves2dToBSplineCurve2d aConv = new();

        NCollection_Array1<Point2D> aPoles = new(1, 2);
        aPoles[1] = new Point2D(0.0, 0.0);
        aPoles[2] = new Point2D(1.0, 1.0);

        aConv.AddCurve(aPoles);
        aConv.Perform();

        Assert.True(aConv.Degree() >= 1);
        Assert.Equal(2, aConv.PoleCount);
        Assert.Equal(2, aConv.KnotCount);

        NCollection_Array1<Point2D> aResPoles = new(1, aConv.PoleCount);
        aConv.Poles(aResPoles);
        Assert.Equal(0.0, aResPoles[1].X, 1.0e-15);
        Assert.Equal(1.0, aResPoles[2].X, 1.0e-15);
    }

    [Fact]
    public void TwoAdjacent2d_C1()
    {
        CompBezierCurves2dToBSplineCurve2d aConv = new();

        NCollection_Array1<Point2D> aPoles1 = new(1, 4);
        aPoles1[1] = new Point2D(0.0, 0.0);
        aPoles1[2] = new Point2D(1.0, 1.0);
        aPoles1[3] = new Point2D(2.0, 1.0);
        aPoles1[4] = new Point2D(3.0, 0.0);

        NCollection_Array1<Point2D> aPoles2 = new(1, 4);
        aPoles2[1] = new Point2D(3.0, 0.0);
        aPoles2[2] = new Point2D(4.0, -1.0);
        aPoles2[3] = new Point2D(5.0, -1.0);
        aPoles2[4] = new Point2D(6.0, 0.0);

        aConv.AddCurve(aPoles1);
        aConv.AddCurve(aPoles2);
        aConv.Perform();

        Assert.Equal(3, aConv.Degree());
        Assert.Equal(3, aConv.KnotCount);

        NCollection_Array1<int> aMults = new(1, aConv.KnotCount);
        NCollection_Array1<double> aKnots = new(1, aConv.KnotCount);
        aConv.KnotsAndMults(aKnots, aMults);
        Assert.Equal(aConv.Degree() - 1, aMults[2]);
    }

    // Upstream's 3270746444 (#1585): two Béziers whose tangents reverse at their join meet at a cusp, which is kept: the
    // join's multiplicity is the degree and the curve reaches the cusp. 8.0.1 took opposite tangents for coherent and
    // joined them as smooth (multiplicity degree - 1, the cusp's pole dropped), so the curve turned back at 0.75 short of
    // it (decision 2966).
    [Fact]
    public void OppositeTangentsKeepCusp2d()
    {
        NCollection_Array1<Point2D> aFirst = new(1, 3);
        NCollection_Array1<Point2D> aSecond = new(1, 3);
        aFirst[1] = new Point2D(0, 0);
        aFirst[2] = new Point2D(0.5, 0);
        aFirst[3] = new Point2D(1, 0);
        aSecond[1] = aFirst[3];
        aSecond[2] = aFirst[2];
        aSecond[3] = aFirst[1];
        CompBezierCurves2dToBSplineCurve2d aConverter = new();
        aConverter.AddCurve(aFirst);
        aConverter.AddCurve(aSecond);
        aConverter.Perform();
        Assert.Equal(3, aConverter.KnotCount);
        NCollection_Array1<double> aKnots = new(1, 3);
        NCollection_Array1<int> aMults = new(1, 3);
        aConverter.KnotsAndMults(aKnots, aMults);
        Assert.Equal(2, aMults[2]);
        NCollection_Array1<Point2D> aPoles = new(1, aConverter.PoleCount);
        aConverter.Poles(aPoles);
        Assert.Equal(5, aConverter.PoleCount);
        Assert.Equal(1.0, aPoles[3].X);
    }
}
