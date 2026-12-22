// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Intersection.Patches;
using Kerf.Engine.Intersection.Walking;
using Kerf.Geometry;
using static Kerf.Engine.Intersection.Patches.PatchLineType;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// IntPatch_Intersection's dispatch: analytic pairs (GLines), a quadric and a parametric surface, parametric pairs,
/// quasi-degenerate cones treated as parametric, the self-intersection, the start-point mode, and its static tools
/// (CheckSingularPoints, DefineUVMaxStep, PrepareSurfaces). Every walking line's points lie on both surfaces at
/// their parameters.
/// </summary>
/// <remarks>
/// The lines are compared with native OCCT through GeomAPI_IntSS by unit 5G's oracle. Tests reaching
/// IntPatch_WLineTool (the purging of walking lines, ALines' extension, cylinders' joining) wait for it.
/// </remarks>
public class IntPatch_IntersectionTests
{
    private const double Tol = 1.0e-7;

    private static SurfaceAdaptor Plane(Point3D theP, Direction3D theN, double theB = 2) =>
        new(new PlaneSurface(theP, theN), -theB, theB, -theB, theB);

    // A bicubic patch over [0, 1] x [0, 1], z = 0.2 + 0.1 x with a bump in the middle.
    private static SurfaceAdaptor Patch(double theDz = 0.0)
    {
        var aPoles = new NCollection_Array2<Point3D>(1, 4, 1, 4);
        for (int i = 1; i <= 4; i++)
        {
            for (int j = 1; j <= 4; j++)
            {
                double x = (i - 1) / 3.0, y = (j - 1) / 3.0;
                double aBump = (i == 2 || i == 3) && (j == 2 || j == 3) ? 0.05 : 0.0;
                aPoles[i, j] = new Point3D(x, y, 0.2 + 0.1 * x + aBump + theDz * (y - 0.5));
            }
        }
        var aKnots = new NCollection_Array1<double>(1, 2);
        aKnots[1] = 0;
        aKnots[2] = 1;
        var aMults = new NCollection_Array1<int>(1, 2);
        aMults[1] = 4;
        aMults[2] = 4;
        return new SurfaceAdaptor(new BSplineSurface(aPoles, aKnots, aKnots, aMults, aMults, 3, 3));
    }

    private static PatchIntersection Run(SurfaceAdaptor theS1, SurfaceAdaptor theS2,
                                             bool thePostProc = true)
    {
        var anInt = new PatchIntersection();
        anInt.SetTolerances(Tol, Tol, 0.05, 0.01);
        anInt.Perform(theS1, new TopolTool(theS1), theS2, new TopolTool(theS2), Tol, Tol,
                      isReqToPostWLProc: thePostProc);
        return anInt;
    }

    // Every point of every walking line on both surfaces at its parameters, and its vertices on the line.
    private static int CheckWalkingLines(PatchIntersection theInt, SurfaceAdaptor theS1,
                                         SurfaceAdaptor theS2, double theTol = 1.0e-5)
    {
        int aNbW = 0;
        for (int i = 1; i <= theInt.LineCount; i++)
        {
            if (theInt.Line(i) is not WLine aWL)
            {
                continue;
            }
            aNbW++;
            Assert.True(aWL.NbPnts() >= 2);
            for (int k = 1; k <= aWL.NbPnts(); k++)
            {
                PntOn2S aP = aWL.Point(k);
                aP.ParametersOnS1(out double u1, out double v1);
                aP.ParametersOnS2(out double u2, out double v2);
                Assert.True(theS1.Value(u1, v1).DistanceTo(aP.Value()) < theTol, $"line {i} point {k} off S1");
                Assert.True(theS2.Value(u2, v2).DistanceTo(aP.Value()) < theTol, $"line {i} point {k} off S2");
            }
            for (int k = 1; k <= aWL.VertexCount; k++)
            {
                PatchPoint aV = aWL.Vertex(k);
                double aPar = aV.ParameterOnLine();
                Assert.InRange(aPar, 1.0, aWL.NbPnts());
            }
        }
        return aNbW;
    }

    [Fact]
    public void Not_done_before_perform()
    {
        var anInt = new PatchIntersection();
        Assert.False(anInt.IsDone);
        EngineAssert.Throws<global::Kerf.Engine.Foundation.NotDoneException>(() => anInt.IsEmpty);
        EngineAssert.Throws<global::Kerf.Engine.Foundation.NotDoneException>(() => anInt.LineCount);
        EngineAssert.Throws<global::Kerf.Engine.Foundation.NotDoneException>(() => anInt.PntCount);
        EngineAssert.Throws<global::Kerf.Engine.Foundation.NotDoneException>(() => anInt.TangentFaces());
    }

    [Fact]
    public void Two_planes_give_a_line()
    {
        SurfaceAdaptor aP1 = Plane(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));
        SurfaceAdaptor aP2 = Plane(new Point3D(0, 0, 0.5), new Direction3D(1, 0, 1));
        PatchIntersection anInt = Run(aP1, aP2);
        Assert.True(anInt.IsDone);
        Assert.False(anInt.IsEmpty);
        Assert.False(anInt.TangentFaces());
        Assert.Equal(1, anInt.LineCount);
        Assert.Equal(PatchLineType.Lin, anInt.Line(1).ArcType());
        Line3D aL = ((GLine)anInt.Line(1)).Line();
        Assert.True(aL.Direction.IsParallel(new Direction3D(0, 1, 0), Angle.FromRadians(1.0e-12)));
        Assert.Equal(0.0, aL.DistanceTo(new Point3D(0.5, 0, 0)), 1.0e-12);
        Assert.Same(anInt.SequenceOfLine().Value(1), anInt.Line(1));
    }

    [Fact]
    public void Coincident_planes_are_tangent_faces()
    {
        SurfaceAdaptor aP1 = Plane(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));
        SurfaceAdaptor aP2 = Plane(new Point3D(1, 1, 0), new Direction3D(0, 0, -1));
        PatchIntersection anInt = Run(aP1, aP2);
        Assert.True(anInt.IsDone);
        Assert.True(anInt.TangentFaces());
        Assert.True(anInt.OppositeFaces());
    }

    [Fact]
    public void Parallel_planes_are_empty()
    {
        PatchIntersection anInt = Run(Plane(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)),
                                          Plane(new Point3D(0, 0, 1), new Direction3D(0, 0, 1)));
        Assert.True(anInt.IsDone);
        Assert.True(anInt.IsEmpty);
        Assert.Equal(0, anInt.LineCount);
        EngineAssert.Throws<global::Kerf.Engine.Foundation.DomainErrorException>(() => anInt.OppositeFaces());
    }

    [Fact]
    public void Plane_and_cylinder_give_conics()
    {
        var aCyl = new SurfaceAdaptor(new CylindricalSurface(new CoordinateSystem(new Point3D(0, 0, 0),
                                                                                  new Direction3D(0, 0, 1)), 1),
                                           0, 2 * M_PI, -3, 3);
        PatchIntersection anInt = Run(Plane(new Point3D(0, 0, 0), new Direction3D(0, 1, 2), 5), aCyl);
        Assert.True(anInt.IsDone);
        Assert.Equal(1, anInt.LineCount);
        Assert.Equal(PatchLineType.Ellipse, anInt.Line(1).ArcType());

        PatchIntersection aLines = Run(Plane(new Point3D(0.5, 0, 0), new Direction3D(1, 0, 0), 5), aCyl);
        Assert.Equal(2, aLines.LineCount);
        Assert.Equal(PatchLineType.Lin, aLines.Line(1).ArcType());
        Assert.Equal(PatchLineType.Lin, aLines.Line(2).ArcType());
    }

    [Fact]
    public void Plane_and_patch_walk_without_post_processing()
    {
        SurfaceAdaptor aPln = Plane(new Point3D(0, 0, 0.24), new Direction3D(0, 0, 1)), aPatch = Patch();
        PatchIntersection anInt = Run(aPln, aPatch, thePostProc: false);
        Assert.True(anInt.IsDone);
        Assert.False(anInt.IsEmpty);
        Assert.True(CheckWalkingLines(anInt, aPln, aPatch) >= 1);

        // Either order: the quadric is found on either side.
        PatchIntersection aRev = Run(aPatch, aPln, thePostProc: false);
        Assert.True(aRev.IsDone);
        Assert.True(CheckWalkingLines(aRev, aPatch, aPln) >= 1);
    }

    [Fact]
    public void Two_patches_walk_without_post_processing()
    {
        SurfaceAdaptor aP1 = Patch(), aP2 = Patch(0.3);
        PatchIntersection anInt = Run(aP1, aP2, thePostProc: false);
        Assert.True(anInt.IsDone);
        Assert.False(anInt.IsEmpty);
        Assert.True(CheckWalkingLines(anInt, aP1, aP2) >= 1);
        for (int i = 1; i <= anInt.LineCount; i++)
        {
            Assert.Equal(PatchLineType.Walking, anInt.Line(i).ArcType());
        }
    }

    [Fact]
    public void Analytic_pairs_go_to_the_parametric_intersector_when_not_geomint()
    {
        // isGeomInt false: two planes through IntPatch_PrmPrmIntersection, a walking line.
        SurfaceAdaptor aP1 = Plane(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), 1);
        SurfaceAdaptor aP2 = Plane(new Point3D(0, 0, 0), new Direction3D(1, 0, 1), 1);
        var anInt = new PatchIntersection();
        anInt.Perform(aP1, new TopolTool(aP1), aP2, new TopolTool(aP2), Tol, Tol,
                      isGeomInt: false, isReqToPostWLProc: false);
        Assert.True(anInt.IsDone);
        Assert.True(CheckWalkingLines(anInt, aP1, aP2) >= 1);
    }

    [Fact]
    public void Quasi_degenerate_cone_is_parametric_on_finite_domains()
    {
        // A cone of semi-angle 0.01 cut by a plane across its axis: treated as Bezier (TreatAsBiParametric), so
        // plane/cone goes through ImpPrm and gives walking lines, not a conic.
        var aCone = new SurfaceAdaptor(new ConicalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)),
                                                                    Angle.FromRadians(0.01), 1), 0, 2 * M_PI, -2, 2);
        SurfaceAdaptor aPln = Plane(new Point3D(0, 0, 0.5), new Direction3D(1, 0, 0), 3);
        PatchIntersection anInt = Run(aPln, aCone, thePostProc: false);
        Assert.True(anInt.IsDone);
        Assert.False(anInt.IsEmpty);
        Assert.True(CheckWalkingLines(anInt, aPln, aCone) >= 1);

        // A plane normal to the cone's axis keeps it analytic: a circle.
        PatchIntersection aCircle = Run(Plane(new Point3D(0, 0, 0.5), new Direction3D(0, 0, 1), 3), aCone);
        Assert.Equal(1, aCircle.LineCount);
        Assert.Equal(PatchLineType.Circle, aCircle.Line(1).ArcType());
    }

    [Fact]
    public void Self_intersection_of_quadrics_is_empty()
    {
        SurfaceAdaptor aPln = Plane(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));
        var anInt = new PatchIntersection(aPln, new TopolTool(aPln), Tol, Tol);
        Assert.True(anInt.IsDone);
        Assert.True(anInt.IsEmpty);
        Assert.Equal(0, anInt.LineCount);
    }

    [Fact]
    public void Self_intersection_of_a_flat_patch_is_done()
    {
        SurfaceAdaptor aPatch = Patch();
        var anInt = new PatchIntersection(aPatch, new TopolTool(aPatch), Tol, Tol);
        Assert.True(anInt.IsDone);
        Assert.Equal(0, anInt.LineCount);
    }

    [Fact]
    public void Start_point_on_two_patches()
    {
        SurfaceAdaptor aP1 = Patch(), aP2 = Patch(0.3);
        var anInt = new PatchIntersection();
        anInt.SetTolerances(Tol, Tol, 0.05, 0.01);
        // A point of the intersection: both patches meet where y = 0.5.
        anInt.Perform(aP1, new TopolTool(aP1), aP2, new TopolTool(aP2), 0.5, 0.5, 0.5, 0.5, Tol,
                      Tol);
        Assert.True(anInt.IsDone);
        Assert.True(CheckWalkingLines(anInt, aP1, aP2) >= 1);
    }

    [Fact]
    public void Start_point_with_a_plane()
    {
        SurfaceAdaptor aPln = Plane(new Point3D(0, 0, 0.24), new Direction3D(0, 0, 1)), aPatch = Patch();
        var anInt = new PatchIntersection();
        anInt.SetTolerances(Tol, Tol, 0.05, 0.01);
        anInt.Perform(aPln, new TopolTool(aPln), aPatch, new TopolTool(aPatch), 0.0, 0.0, 0.5,
                      0.5, Tol, Tol);
        Assert.True(anInt.IsDone);
        Assert.True(CheckWalkingLines(anInt, aPln, aPatch) >= 1);
    }

    [Fact]
    public void Plane_and_patch_purged()
    {
        SurfaceAdaptor aPln = Plane(new Point3D(0, 0, 0.24), new Direction3D(0, 0, 1)), aPatch = Patch();
        PatchIntersection anInt = Run(aPln, aPatch);
        Assert.True(anInt.IsDone);
        Assert.True(CheckWalkingLines(anInt, aPln, aPatch) >= 1);
    }

    [Fact]
    public void Sphere_and_cylinder_analytic_lines_become_walking_lines()
    {
        var aCyl = new SurfaceAdaptor(new CylindricalSurface(new CoordinateSystem(new Point3D(0, 0, 0),
                                                                                  new Direction3D(0, 0, 1)), 1),
                                           0, 2 * M_PI, -3, 3);
        var aSph = new SurfaceAdaptor(new SphericalSurface(new CoordinateSystem(new Point3D(1, 0, 0),
                                                                                new Direction3D(0, 0, 1)), 2));
        PatchIntersection anInt = Run(aCyl, aSph);
        Assert.True(anInt.IsDone);
        Assert.True(CheckWalkingLines(anInt, aCyl, aSph) >= 1);
        for (int i = 1; i <= anInt.LineCount; i++)
        {
            Assert.Equal(PatchLineType.Walking, anInt.Line(i).ArcType());
            Assert.False(((WLine)anInt.Line(i)).IsPurgingAllowed);
        }
    }

    [Fact]
    public void Two_cylinders_walking_lines_joined()
    {
        var aC1 = new SurfaceAdaptor(new CylindricalSurface(new CoordinateSystem(new Point3D(0, 0, 0),
                                                                                 new Direction3D(0, 0, 1)), 1),
                                          0, 2 * M_PI, -3, 3);
        var aC2 = new SurfaceAdaptor(new CylindricalSurface(new CoordinateSystem(new Point3D(0, 0, 0),
                                                                                 new Direction3D(1, 0, 0)), 0.8),
                                          0, 2 * M_PI, -3, 3);
        PatchIntersection anInt = Run(aC1, aC2);
        Assert.True(anInt.IsDone);
        Assert.True(CheckWalkingLines(anInt, aC1, aC2) >= 1);
    }

    [Fact]
    public void CheckSingularPoints_finds_the_pole_near_a_plane()
    {
        var aSph = new SurfaceAdaptor(new SphericalSurface(new CoordinateSystem(new Point3D(0, 0, 0),
                                                                                new Direction3D(0, 0, 1)), 1));
        var aD = new TopolTool(aSph);
        SurfaceAdaptor aNear = Plane(new Point3D(0, 0, 1 + 5.0e-6), new Direction3D(0, 0, 1));
        Assert.True(PatchIntersection.CheckSingularPoints(aSph, aD, aNear, out double aDist));
        Assert.Equal(5.0e-6, aDist, 1.0e-9);
        Assert.Equal(0.0001, PatchIntersection.DefineUVMaxStep(aSph, aD, aNear, new TopolTool(aNear)));

        SurfaceAdaptor aFar = Plane(new Point3D(0, 0, 2), new Direction3D(0, 0, 1));
        Assert.Equal(0.001, PatchIntersection.DefineUVMaxStep(aSph, aD, aFar, new TopolTool(aFar)));

        // The same surface: not singular, infinite distance.
        Assert.False(PatchIntersection.CheckSingularPoints(aSph, aD, aSph, out double aSame));
        Assert.True(global::Kerf.Engine.Foundation.Precision.IsInfinite(aSame));

        // A plane has no singular boundary.
        Assert.False(PatchIntersection.CheckSingularPoints(aFar, new TopolTool(aFar), aSph, out _));
    }

    // A bilinear patch of length theLength along x and 1 across, in the plane z = theZ
    private static SurfaceAdaptor LongPatch(double theLength, double theZ)
    {
        var aPoles = new NCollection_Array2<Point3D>(1, 2, 1, 2);
        aPoles[1, 1] = new Point3D(0, -0.5, theZ);
        aPoles[2, 1] = new Point3D(theLength, -0.5, theZ);
        aPoles[1, 2] = new Point3D(0, 0.5, theZ);
        aPoles[2, 2] = new Point3D(theLength, 0.5, theZ);
        var aKnots = new NCollection_Array1<double>(1, 2);
        aKnots[1] = 0;
        aKnots[2] = 1;
        var aMults = new NCollection_Array1<int>(1, 2);
        aMults[1] = 2;
        aMults[2] = 2;
        return new SurfaceAdaptor(new BSplineSurface(aPoles, aKnots, aKnots, aMults, aMults, 1, 1));
    }

    // OCCT #1671 (decision 2653): against a cylinder, the step on a surface that isn't elementary goes no further in
    // space than a twentieth of the radius along its longest isoline. On a face of ordinary size OCCT's own 1e-3 is
    // shorter, and the step is that, to the bit; against a plane, or on two elementary surfaces, it's OCCT's too.
    [Fact]
    public void DefineUVMaxStep_keeps_a_step_on_a_long_face_against_a_cylinder_to_a_twentieth_of_its_radius()
    {
        var aCyl = new SurfaceAdaptor(new CylindricalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(1, 0, 0)), 3),
                                      0, 2 * M_PI, -10, 1010);
        SurfaceAdaptor aShort = LongPatch(100, 2.5), aLong = LongPatch(1000, 2.5);
        Assert.Equal(0.001, PatchIntersection.DefineUVMaxStep(aCyl, new TopolTool(aCyl), aShort, new TopolTool(aShort)));
        Assert.Equal(0.05 * 3 / 1000, PatchIntersection.DefineUVMaxStep(aCyl, new TopolTool(aCyl), aLong, new TopolTool(aLong)), 1e-15);
        Assert.Equal(0.05 * 3 / 1000, PatchIntersection.DefineUVMaxStep(aLong, new TopolTool(aLong), aCyl, new TopolTool(aCyl)), 1e-15);
        SurfaceAdaptor aPln = Plane(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), 2000);
        Assert.Equal(0.001, PatchIntersection.DefineUVMaxStep(aPln, new TopolTool(aPln), aLong, new TopolTool(aLong)));
        var aWide = new SurfaceAdaptor(new CylindricalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(1, 0, 0)), 30),
                                       0, 2 * M_PI, -10, 1010);
        Assert.Equal(0.001, PatchIntersection.DefineUVMaxStep(aWide, new TopolTool(aWide), aLong, new TopolTool(aLong)));
    }

    // A flat strip theLength along U (x) and theWidth across V (y), in the plane z = 0
    private static SurfaceAdaptor Strip(double theLength, double theWidth, Vector3D theAt)
    {
        var aPoles = new NCollection_Array2<Point3D>(1, 2, 1, 2);
        aPoles[1, 1] = new Point3D(0, 0, 0) + theAt;
        aPoles[2, 1] = new Point3D(theLength, 0, 0) + theAt;
        aPoles[1, 2] = new Point3D(0, theWidth, 0) + theAt;
        aPoles[2, 2] = new Point3D(theLength, theWidth, 0) + theAt;
        var aKnots = new NCollection_Array1<double>(1, 2);
        aKnots[1] = 0;
        aKnots[2] = 1;
        var aMults = new NCollection_Array1<int>(1, 2);
        aMults[1] = 2;
        aMults[2] = 2;
        return new SurfaceAdaptor(new BSplineSurface(aPoles, aKnots, aKnots, aMults, aMults, 1, 1));
    }

    // The section of a cylinder of radius 0.05 standing on a strip theLength long and 0.08 wide, its axis 0.3 r inside the
    // strip's far side: the lines' points, with the step as IntTools_FaceFace gives it (decision 2653's one share of both
    // parameters)
    private static (int Points, double Length, double LongestChord) AcrossTheStrip(double theLength, Vector3D theAt)
    {
        const double r = 0.05, aWidth = 0.08;
        SurfaceAdaptor aStrip = Strip(theLength, aWidth, theAt);
        var aCyl = new SurfaceAdaptor(new CylindricalSurface(new CoordinateSystem(new Point3D(theLength / 2, aWidth - 0.3 * r, 0) + theAt, new Direction3D(0, 0, 1)), r),
                                      0, 2 * M_PI, -r, r);
        var aD1 = new TopolTool(aCyl);
        var aD2 = new TopolTool(aStrip);
        var anInt = new PatchIntersection();
        double aStep = PatchIntersection.DefineUVMaxStep(aCyl, aD1, aStrip, aD2);
        Assert.Equal(0.05 * r / theLength, aStep, 1e-15);
        anInt.SetTolerances(Tol, Tol, aStep, 0.1);
        anInt.Perform(aCyl, aD1, aStrip, aD2, Tol, Tol);
        Assert.True(anInt.IsDone);
        Assert.True(CheckWalkingLines(anInt, aCyl, aStrip, 1.0e-5) >= 1);
        int aPoints = 0;
        double aLen = 0, aChord = 0;
        for (int i = 1; i <= anInt.LineCount; i++)
        {
            var aWL = (WLine)anInt.Line(i);
            aPoints += aWL.NbPnts();
            for (int k = 2; k <= aWL.NbPnts(); k++)
            {
                double d = aWL.Point(k - 1).Value().DistanceTo(aWL.Point(k).Value());
                aLen += d;
                aChord = Math.Max(aChord, d);
            }
        }
        return (aPoints, aLen, aChord);
    }

    // Lane RH1, where the rig's hang came from: a face long one way and short the other, walked against a small cylinder
    // across its short way, takes its points by the share its long way sets (decision 2653): thousands on a strip of 100,
    // over a million on the rig's rim of 3,145. A step for each parameter was tried for it and withdrawn (decision 89401:
    // on ordinary parts the sparser lines were fitted worse); the walking is as it was, to the bit, and what ended the
    // hang is decision 89402. This holds the curve the one step gives: the arc of the circle inside the strip (the
    // circle's centre is 0.3 r inside the side y = width, so the arc outside subtends 2 acos(0.3))
    [Theory]
    [InlineData(0, 0, 0)]
    [InlineData(12345.0, -6789.0, 4321.0)]
    public void A_cylinder_across_a_long_narrow_face_is_walked_by_the_one_step(double x, double y, double z)
    {
        const double r = 0.05;
        (int aPoints, double aLength, double aChord) = AcrossTheStrip(100, new Vector3D(x, y, z));
        Assert.Equal((2 * M_PI - 2 * Math.Acos(0.3)) * r, aLength, 2e-3 * r);
        Assert.InRange(aPoints, 1000, 20000);
        Assert.True(aChord <= 0.05 * r * 1.5, $"chord {aChord:G4} against a twentieth of the radius {0.05 * r:G4}");
    }

    // A cylinder of radius 0.2 standing in the middle of a flat spline square of side 1: a closed line, with no point on
    // the square's sides
    private static void InsideTheSquare()
    {
        SurfaceAdaptor aSquare = Strip(1, 1, new Vector3D(0, 0, 0));
        var aCyl = new SurfaceAdaptor(new CylindricalSurface(new CoordinateSystem(new Point3D(0.5, 0.5, 0), new Direction3D(0, 0, 1)), 0.2),
                                      0, 2 * M_PI, -1, 1);
        var anInt = new PatchIntersection();
        anInt.SetTolerances(Tol, Tol, 1e-3, 0.1);
        anInt.Perform(aCyl, new TopolTool(aCyl), aSquare, new TopolTool(aSquare), Tol, Tol);
        Assert.True(anInt.IsDone);
        Assert.True(CheckWalkingLines(anInt, aCyl, aSquare, 1.0e-5) >= 1);
    }

    // The steps of the walking until it ends or stops, the token in force cancelled at the step theStopAt (0: never), and
    // what it stopped with. Counted by the walking's own trace, on this thread; nothing is timed
    private static (int Steps, OperationCanceledException? Stopped) WalkedTo(Action theWalk, int theStopAt)
    {
        using var aSource = new CancellationTokenSource();
        int aSteps = 0;
        PatchTheIWalking.s_threadStepTrace = (_, _) =>
        {
            if (++aSteps == theStopAt)
            {
                aSource.Cancel();
            }
        };
        try
        {
            using (Cancellation.Use(aSource.Token))
            {
                theWalk();
            }
            return (aSteps, null);
        }
        catch (OperationCanceledException e)
        {
            return (aSteps, e);
        }
        finally
        {
            PatchTheIWalking.s_threadStepTrace = null;
        }
    }

    // Never hang Swarf (decision 89402): the walking against a quadric stops when asked, an open line and a closed one.
    // Two things read the token in its loops: the root search of every step (math_FunctionSetRoot, decision 1855), and the
    // walking's own check every 64 steps. Cancelled after any of its first 130 steps, the walk takes no other step; and
    // over those, some are stopped by the walking's own check, before the root search is reached, which the stack shows
    // (the method the exception was thrown from, whether or not the check is compiled into its loop)
    [Theory]
    [InlineData(false, "ComputeOpenLine")]
    [InlineData(true, "ComputeCloseLine")]
    public void The_walking_against_a_quadric_hears_a_cancellation_as_it_steps(bool theClosed, string theLoop)
    {
        Action aWalk = theClosed ? InsideTheSquare : () => AcrossTheStrip(100, new Vector3D(0, 0, 0));
        (int aWhole, OperationCanceledException? aNone) = WalkedTo(aWalk, 0);
        Assert.Null(aNone);
        Assert.True(aWhole > 500, $"{aWhole} steps in all");

        int aByItself = 0;
        for (int aStop = 1; aStop <= 130; aStop++)
        {
            (int aSteps, OperationCanceledException? aStopped) = WalkedTo(aWalk, aStop);
            Assert.NotNull(aStopped);
            Assert.Equal(aStop, aSteps);
            System.Reflection.MethodBase[] aMethods = [.. new System.Diagnostics.StackTrace(aStopped).GetFrames().Select(f => f.GetMethod()).OfType<System.Reflection.MethodBase>()];
            Assert.Contains(aMethods, m => m.Name == theLoop);
            Type? aFrom = aMethods.First(m => m.DeclaringType != typeof(Cancellation)).DeclaringType;
            if (aFrom is { IsGenericType: true } && aFrom.GetGenericTypeDefinition() == typeof(IWalking<,>))
            {
                aByItself++;
            }
        }
        Assert.True(aByItself > 0, "the walking's own check never stopped it");
    }

    [Fact]
    public void PrepareSurfaces_splits_a_flat_cone_at_its_apex()
    {
        var aCone = new SurfaceAdaptor(new ConicalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)),
                                                                    Angle.FromRadians(M_PI / 2 - 1.0e-9), 0), 0, 2 * M_PI, -1, 1);
        SurfaceAdaptor aPln = Plane(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));
        var aV1 = new List<SurfaceAdaptorBase>();
        var aV2 = new List<SurfaceAdaptorBase>();
        PatchIntersection.PrepareSurfaces(aCone, new TopolTool(aCone), aPln, new TopolTool(aPln),
                                              1.0e-7, aV1, aV2);
        Assert.Equal(2, aV1.Count);
        Assert.Equal(-1.0, aV1[0].FirstVParameter());
        Assert.Equal(0.0, aV1[0].LastVParameter(), 1.0e-12);
        Assert.Equal(0.0, aV1[1].FirstVParameter(), 1.0e-12);
        Assert.Equal(1.0, aV1[1].LastVParameter());
        Assert.Single(aV2);
        Assert.Same(aPln, aV2[0]);

        // A cone of ordinary angle is kept whole.
        var aCone2 = new SurfaceAdaptor(new ConicalSurface(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)),
                                                                     Angle.FromRadians(M_PI / 6), 0), 0, 2 * M_PI, -1, 1);
        var aV3 = new List<SurfaceAdaptorBase>();
        var aV4 = new List<SurfaceAdaptorBase>();
        PatchIntersection.PrepareSurfaces(aCone2, new TopolTool(aCone2), aPln,
                                              new TopolTool(aPln), 1.0e-7, aV3, aV4);
        Assert.Single(aV3);
        Assert.Same(aCone2, aV3[0]);
    }

    [Fact]
    public void Same_lines_every_run_and_in_parallel()
    {
        static string Bits()
        {
            SurfaceAdaptor aP1 = Patch(), aP2 = Patch(0.3);
            PatchIntersection anInt = Run(aP1, aP2, thePostProc: false);
            var aSb = new System.Text.StringBuilder();
            for (int i = 1; i <= anInt.LineCount; i++)
            {
                var aWL = (WLine)anInt.Line(i);
                for (int k = 1; k <= aWL.NbPnts(); k++)
                {
                    PntOn2S aP = aWL.Point(k);
                    aP.Parameters(out double u1, out double v1, out double u2, out double v2);
                    aSb.Append(BitConverter.DoubleToInt64Bits(u1)).Append(BitConverter.DoubleToInt64Bits(v1))
                       .Append(BitConverter.DoubleToInt64Bits(u2)).Append(BitConverter.DoubleToInt64Bits(v2));
                }
                aSb.Append('|');
            }
            return aSb.ToString();
        }

        string aRef = Bits();
        Assert.Equal(aRef, Bits());
        string[] aPar = new string[4];
        Parallel.For(0, aPar.Length, i => aPar[i] = Bits());
        Assert.All(aPar, s => Assert.Equal(aRef, s));
    }
}
