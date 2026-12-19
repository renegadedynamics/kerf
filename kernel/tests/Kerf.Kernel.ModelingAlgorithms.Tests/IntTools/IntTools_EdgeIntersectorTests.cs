// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans.Tools;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Topology.ShapeKind;
using static Kerf.Kernel.ModelingAlgorithms.Tests.EdgeIntersectorRecordings;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// IntTools_EdgeEdge, IntTools_EdgeFace and IntTools_BeanFaceIntersector on known configurations, and the edge/face
/// intersector run as a pave filler runs it: through BOPTools_Parallel with a context per worker, serially and in
/// parallel at several degrees, with edges of different tolerances on the same faces (decision 753).
/// </summary>
public class IntTools_EdgeIntersectorTests
{
    private static global::Kerf.Topology.Edge Segment(double x1, double y1, double z1, double x2, double y2, double z2) =>
        new MakeEdge(new Point3D(x1, y1, z1), new Point3D(x2, y2, z2)).Edge();

    private static global::Kerf.Topology.Face PlaneFace(double theSize) =>
        new MakeFace(new Plane3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), -theSize, theSize, -theSize, theSize).Face();

    [Fact]
    public void EdgeEdge_CrossingLines_GiveOneVertex()
    {
        EdgeEdge anEE = new(Segment(-1, 0, 0, 1, 0, 0), Segment(0, -1, 0, 0, 1, 0));
        anEE.Perform();
        Assert.True(anEE.IsDone);
        Assert.Equal(1, anEE.CommonParts().Length());
        CommonPrt aCP = anEE.CommonParts().Value(1);
        Assert.Equal(ShapeKind.Vertex, aCP.Type());
        Assert.Equal(1.0, aCP.VertexParameter1(), 1e-12);
        Assert.Equal(1.0, aCP.VertexParameter2(), 1e-12);
    }

    [Fact]
    public void EdgeEdge_OverlappingLines_GiveOneEdge()
    {
        EdgeEdge anEE = new(Segment(0, 0, 0, 2, 0, 0), Segment(1, 0, 0, 3, 0, 0));
        anEE.Perform();
        Assert.Equal(1, anEE.CommonParts().Length());
        CommonPrt aCP = anEE.CommonParts().Value(1);
        Assert.Equal(global::Kerf.Topology.ShapeKind.Edge, aCP.Type());
        aCP.Range1(out double f, out double l);
        Assert.Equal(1.0, f, 1e-12);
        Assert.Equal(2.0, l, 1e-12);
        Assert.Equal(0.0, aCP.Ranges2().Value(1).First(), 1e-12);
        Assert.Equal(1.0, aCP.Ranges2().Value(1).Last(), 1e-12);
    }

    [Fact]
    public void EdgeEdge_DisjointEdges_GiveNothing_AndNullEdgeIsNotDone()
    {
        EdgeEdge anEE = new(Segment(0, 0, 0, 1, 0, 0), Segment(0, 1, 1, 1, 1, 1));
        anEE.Perform();
        Assert.True(anEE.IsDone);
        Assert.Equal(0, anEE.CommonParts().Length());

        EdgeEdge aNull = new();
        aNull.SetEdge1(Segment(0, 0, 0, 1, 0, 0));
        aNull.Perform();
        Assert.False(aNull.IsDone);
    }

    [Fact]
    public void EdgeEdge_CircleAndLine_GiveTwoVertices_InEdge1sParameters()
    {
        global::Kerf.Topology.Edge aCircle = new MakeEdge(new Circle3D(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), 1.0)).Edge();
        global::Kerf.Topology.Edge aLine = Segment(-2, 0.5, 0, 2, 0.5, 0);
        EdgeEdge anEE = new(aLine, aCircle);
        anEE.Perform();
        Assert.Equal(2, anEE.CommonParts().Length());
        foreach (CommonPrt aCP in anEE.CommonParts())
        {
            Assert.Equal(ShapeKind.Vertex, aCP.Type());
            Assert.True(aCP.Edge1().IsSame(aLine)); // the edges are swapped inside, not in the common parts
            Point3D aP = Tool.Curve(aLine, out _, out _)!.Value(aCP.VertexParameter1());
            Assert.Equal(1.0, Math.Sqrt(aP.X * aP.X + aP.Y * aP.Y), 1e-6);
        }
    }

    [Fact]
    public void EdgeFace_LineThroughPlane_GivesOneVertex_LineInPlane_GivesTheEdge()
    {
        global::Kerf.Topology.Face aF = PlaneFace(5);
        foreach ((global::Kerf.Topology.Edge E, ShapeKind Type, double Param) in new[]
                 {
                     (Segment(1, 1, -1, 1, 1, 3), ShapeKind.Vertex, 1.0),
                     (Segment(-1, 0, 0, 3, 0, 0), global::Kerf.Topology.ShapeKind.Edge, 0.0),
                 })
        {
            EdgeFace anEF = new();
            anEF.SetEdge(E);
            anEF.SetFace(aF);
            Tool.Range(E, out double f, out double l);
            anEF.SetRange(f, l);
            anEF.Perform();
            Assert.True(anEF.IsDone);
            Assert.Equal(0, anEF.ErrorStatus());
            Assert.Equal(1, anEF.CommonParts().Length());
            Assert.Equal(Type, anEF.CommonParts().Value(1).Type());
            if (Type == ShapeKind.Vertex)
            {
                Assert.Equal(Param, anEF.CommonParts().Value(1).VertexParameter1(), 1e-9);
            }
        }
    }

    // Decision 95301: a rational B-spline face with a knot inside each way is localised, and the pairs its poles' hull
    // proves apart are dropped. The twelve edges of a box through it meet it where they meet the face's two halves split at
    // the U knot (each half has two U knots, so isn't localised: the exact intersection answers there)
    [Fact]
    public void EdgeFace_OnARationalKnottedFace_MeetsItWhereItsHalvesAre()
    {
        Point3D[] aPoles = new Point3D[25];
        double[] aWeights = new double[25];
        for (int i = 0; i < 5; i++)
        {
            for (int j = 0; j < 5; j++)
            {
                aPoles[(i * 5) + j] = new Point3D(2.5 * i, 2.5 * j, 3 * Math.Sin(0.8 * i) * Math.Cos(0.6 * j));
                aWeights[(i * 5) + j] = 0.5 + (1.5 * (((i * 7) + (j * 3)) % 5) / 4.0);
            }
        }
        BSplineSurface aSurface = new(new Grid<Point3D>(aPoles, 5, 5), [0, 1, 2.2], [0, 0.5, 1], [4, 1, 4], [4, 1, 4], 3, 3,
                                      weights: new Grid<double>(aWeights, 5, 5));
        global::Kerf.Topology.Face aWhole = new MakeFace(aSurface, 0, 2.2, 0, 1, 1e-7).Face();
        global::Kerf.Topology.Face[] aHalves =
        [
            new MakeFace(aSurface.Segmented(0, 1, 0, 1), 0, 1, 0, 1, 1e-7).Face(),
            new MakeFace(aSurface.Segmented(1, 2.2, 0, 1), 1, 2.2, 0, 1, 1e-7).Face(),
        ];
        List<double> Meets(global::Kerf.Topology.Edge theEdge, params global::Kerf.Topology.Face[] theFaces)
        {
            List<double> aParams = [];
            foreach (global::Kerf.Topology.Face aFace in theFaces)
            {
                EdgeFace anEF = new();
                anEF.SetEdge(theEdge);
                anEF.SetFace(aFace);
                Tool.Range(theEdge, out double f, out double l);
                anEF.SetRange(f, l);
                anEF.Perform();
                Assert.True(anEF.IsDone);
                for (int k = 1; k <= anEF.CommonParts().Length(); k++)
                {
                    Assert.Equal(ShapeKind.Vertex, anEF.CommonParts().Value(k).Type());
                    aParams.Add(anEF.CommonParts().Value(k).VertexParameter1());
                }
            }
            aParams.Sort();
            // a point on the knot is found on both halves
            return [.. aParams.Where((t, i) => i == 0 || t - aParams[i - 1] > 1e-6)];
        }
        int aMet = 0;
        foreach ((double x0, double y0) in new[] { (3.0, 3.0), (1.0, 4.5), (4.0, 0.5) })
        {
            double x1 = x0 + 4, y1 = y0 + 4, z0 = -2, z1 = 2;
            foreach ((Point3D a, Point3D b) in new[]
                     {
                         (new Point3D(x0, y0, z0), new Point3D(x0, y0, z1)), (new Point3D(x1, y0, z0), new Point3D(x1, y0, z1)),
                         (new Point3D(x1, y1, z0), new Point3D(x1, y1, z1)), (new Point3D(x0, y1, z0), new Point3D(x0, y1, z1)),
                         (new Point3D(x0, y0, z0), new Point3D(x1, y0, z0)), (new Point3D(x0, y0, z1), new Point3D(x1, y0, z1)),
                         (new Point3D(x0, y0, z0), new Point3D(x0, y1, z0)), (new Point3D(x0, y0, z1), new Point3D(x0, y1, z1)),
                         (new Point3D(x1, y0, z0), new Point3D(x1, y1, z0)), (new Point3D(x1, y0, z1), new Point3D(x1, y1, z1)),
                         (new Point3D(x0, y1, z0), new Point3D(x1, y1, z0)), (new Point3D(x0, y1, z1), new Point3D(x1, y1, z1)),
                     })
            {
                global::Kerf.Topology.Edge anEdge = new MakeEdge(a, b).Edge();
                List<double> aWholeMeets = Meets(anEdge, aWhole), aHalvesMeet = Meets(anEdge, aHalves);
                Assert.Equal(aHalvesMeet.Count, aWholeMeets.Count);
                for (int k = 0; k < aWholeMeets.Count; k++)
                {
                    Assert.Equal(aHalvesMeet[k], aWholeMeets[k], 1e-7);
                }
                aMet += aWholeMeets.Count;
            }
        }
        Assert.True(aMet >= 6, $"{aMet} meetings");
    }

    // Decision 95301, review 1: on knots that aren't clamped the Bezier converter's patches start at the parameter bounds'
    // first knot, not the first knot. A cell taken by its index was another cell's patch: lines through such faces at
    // known points were missed (39 of 39 on the shifted one) or the patch index was out of range. Each layout here:
    // clamped at one end only, uniform and unclamped both ways, mixed multiplicities, unclamped one way and clamped the
    // other. Lines through 40 points of the face each meet it at their middle, and nothing throws
    public static TheoryData<string> UnclampedLayouts => ["shifted", "uniform", "mixed", "one way"];

    [Theory]
    [MemberData(nameof(UnclampedLayouts))]
    public void EdgeFace_OnAnUnclampedRationalFace_FindsEveryCrossing(string theLayout)
    {
        BSplineSurface aSurface = theLayout switch
        {
            "shifted" => RationalWave(9, 5, [0.0, 1, 2, 3, 4, 5, 6, 7, 8], [0.0, 1, 2], [2, 1, 1, 1, 1, 1, 1, 1, 4], [4, 1, 4], 5),
            "uniform" => RationalWave(6, 5, [0.0, 1, 2, 3, 4, 5, 6, 7, 8, 9], [0.0, 1, 2, 3, 4, 5, 6, 7, 8], [1, 1, 1, 1, 1, 1, 1, 1, 1, 1], [1, 1, 1, 1, 1, 1, 1, 1, 1], 4),
            "mixed" => RationalWave(8, 7, [0.0, 0.5, 2, 3, 3.5, 5, 6, 7], [0.0, 1, 2, 3, 4, 5, 6], [2, 1, 2, 1, 1, 1, 2, 2], [1, 2, 1, 1, 2, 1, 3], 6),
            _ => RationalWave(7, 6, [0.0, 1, 2, 3, 4], [0.0, 1, 2, 3, 4, 5, 6, 7, 8, 9], [4, 1, 1, 1, 4], [1, 1, 1, 1, 1, 1, 1, 1, 1, 1], 7),
        };
        global::Kerf.Topology.Face aFace = new MakeFace(aSurface, 1e-7).Face();
        FaceSurfaceAdaptor anAdaptor = new(aFace);
        Random aRandom = new(95301);
        int aMissed = 0;
        for (int k = 0; k < 40; k++)
        {
            double u = anAdaptor.FirstUParameter() + ((0.05 + (0.9 * aRandom.NextDouble())) * (anAdaptor.LastUParameter() - anAdaptor.FirstUParameter()));
            double v = anAdaptor.FirstVParameter() + ((0.05 + (0.9 * aRandom.NextDouble())) * (anAdaptor.LastVParameter() - anAdaptor.FirstVParameter()));
            Point3D aP = anAdaptor.EvalD0(u, v);
            Vector3D aDir = new Vector3D(aRandom.NextDouble() - 0.5, aRandom.NextDouble() - 0.5, 1).Normalized();
            global::Kerf.Topology.Edge anEdge = new MakeEdge(new Point3D(aP.X - (4 * aDir.X), aP.Y - (4 * aDir.Y), aP.Z - (4 * aDir.Z)),
                                                             new Point3D(aP.X + (4 * aDir.X), aP.Y + (4 * aDir.Y), aP.Z + (4 * aDir.Z))).Edge();
            EdgeFace anEF = new();
            anEF.SetEdge(anEdge);
            anEF.SetFace(aFace);
            Tool.Range(anEdge, out double f, out double l);
            anEF.SetRange(f, l);
            anEF.Perform();
            Assert.True(anEF.IsDone);
            bool isMet = false;
            for (int q = 1; q <= anEF.CommonParts().Length(); q++)
            {
                isMet |= anEF.CommonParts().Value(q).Type() == ShapeKind.Vertex && Math.Abs(anEF.CommonParts().Value(q).VertexParameter1() - 4.0) < 1e-5;
            }
            aMissed += isMet ? 0 : 1;
        }
        Assert.Equal(0, aMissed);
    }

    private static BSplineSurface RationalWave(int nu, int nv, double[] uKnots, double[] vKnots, int[] uMults, int[] vMults, int theSeed)
    {
        Random aRandom = new(theSeed);
        Point3D[] aPoles = new Point3D[nu * nv];
        double[] aWeights = new double[nu * nv];
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                aPoles[(i * nv) + j] = new Point3D(1.3 * i, (1.1 * j) + (0.2 * Math.Sin(i)), 1.5 * Math.Sin((0.9 * i) + 0.3) * Math.Cos(0.7 * j));
                aWeights[(i * nv) + j] = Math.Pow(2.0, (2.0 * aRandom.NextDouble()) - 1.0);
            }
        }
        return new BSplineSurface(new Grid<Point3D>(aPoles, nu, nv), uKnots, vKnots, uMults, vMults, 3, 3, false, false,
                                  new Grid<double>(aWeights, nu, nv));
    }

    [Fact]
    public void EdgeFace_NotStarted_AndDegenerated()
    {
        EdgeFace anEF = new();
        Assert.False(anEF.IsDone);
        Assert.Equal(1, anEF.ErrorStatus());
        Assert.Equal(RealLast(), anEF.MinimalDistance());
    }

    [Fact]
    public void BeanFace_CircleOnCylinder_IsCoincident_LineMissingSphere_IsEmpty()
    {
        global::Kerf.Topology.Face aCyl = ShapeCasts.Face(new Explorer(new ApiMakeCylinder(1, 2).Shape(), global::Kerf.Topology.ShapeKind.Face).Current());
        global::Kerf.Topology.Edge aCircle = new MakeEdge(new Circle3D(new Frame3D(new Point3D(0, 0, 1), new Direction3D(0, 0, 1)), 1.0)).Edge();
        BeanFaceIntersector aBF = new(aCircle, aCyl);
        Tool.Range(aCircle, out double f, out double l);
        aBF.SetBeanParameters(f, l);
        aBF.Perform();
        Assert.True(aBF.IsDone);
        Assert.Equal(1, aBF.Result().Length());
        Assert.Equal(f, aBF.Result().Value(1).First());
        Assert.Equal(l, aBF.Result().Value(1).Last());
        NCollection_Sequence<ParameterRange> aCopy = new();
        aBF.Result(aCopy);
        Assert.Equal(1, aCopy.Length());

        global::Kerf.Topology.Face aSph = ShapeCasts.Face(new Explorer(new MakeSphere(1).Shape(), global::Kerf.Topology.ShapeKind.Face).Current());
        global::Kerf.Topology.Edge aLine = Segment(-3, 2, 0, 3, 2, 0);
        BeanFaceIntersector aBF2 = new(aLine, aSph);
        aBF2.SetBeanParameters(0, 6);
        aBF2.Perform();
        Assert.True(aBF2.IsDone);
        Assert.Equal(0, aBF2.Result().Length());
    }

    // An edge beside a long, narrow strip of a cubic B-spline surface, askew to the axes, without touching it (unit 15Y,
    // decision 2183). The localisation's boxes overlap down to the size of the gap, so it listed a pair of samples for every
    // one: 55,746 pairs at a gap of 0.007 beside a strip 0.1 wide (1.5 GB allocated, 8 s) and 491,684 at 0.002 beside one 0.02
    // wide (11.8 GB, 72 s), each pair an extremum that found nothing. The pieces are now told apart along their own
    // directions (unit 15Y2, decision 2282): no pair is listed beside the strip, and one for an edge that goes through it,
    // found where it crosses. On a rational strip, which that bound doesn't speak for, the localisation is given up past
    // 2,000 pairs for the exact intersection, as it was for both before, which finds the same
    [Theory]
    [InlineData(0.007, 0.1, false)]
    [InlineData(0.002, 0.02, false)]
    [InlineData(0.007, 0.1, true)]
    public void BeanFace_EdgeBesideANarrowSplineStrip_IsToldApart_OrGivesUpItsLocalisation(double theGap, double theWidth, bool isRational)
    {
        Vector3D anAlong = new(0.6, 0.5, Math.Sqrt(0.39)), anAcross = new Vector3D(0.5, -0.6, 0).Normalized();
        Vector3D aNormal = anAlong.Cross(anAcross).Normalized();
        Point3D At(double theLength, double theSide, double theHeight)
        {
            Vector3D aP = (anAlong * theLength) + (anAcross * theSide) + (aNormal * theHeight);
            return new Point3D(aP.X, aP.Y, aP.Z);
        }
        Point3D[] aPoles = new Point3D[36];
        double[] aWeights = new double[36];
        for (int i = 0; i < 6; i++)
        {
            for (int j = 0; j < 6; j++)
            {
                aPoles[(i * 6) + j] = At(2.0 * j, theWidth * i / 5, 0.002 * Math.Sin(1.3 * i) * Math.Cos(0.7 * j));
                aWeights[(i * 6) + j] = i == 0 && j == 0 ? 2.0 : 1.0;
            }
        }
        BSplineSurface aSurface = new(new Grid<Point3D>(aPoles, 6, 6), [0.0, 1, 2, 3], [0.0, 1, 2, 3], [4, 1, 1, 4], [4, 1, 1, 4], 3, 3,
                                      false, false, isRational ? new Grid<double>(aWeights, 6, 6) : default);
        Assert.Equal(isRational, aSurface.IsURational || aSurface.IsVRational);
        global::Kerf.Topology.Face aStrip = new MakeFace(aSurface, 1e-7).Face();

        // Beside it all the way, then ending on its other side
        foreach ((double anEnd, int aCount) in new[] { (theGap, 0), (-theGap, 1) })
        {
            global::Kerf.Topology.Edge anEdge = new MakeEdge(At(0.3, theWidth / 2, theGap), At(9.7, theWidth / 2, anEnd)).Edge();
            Tool.Range(anEdge, out double f, out double l);
            long aBefore = GC.GetAllocatedBytesForCurrentThread();
            BeanFaceIntersector aBF = new(anEdge, aStrip);
            aBF.SetBeanParameters(f, l);
            aBF.Perform();
            long aBytes = GC.GetAllocatedBytesForCurrentThread() - aBefore;
            Assert.True(aBF.IsDone);
            Assert.Equal(aCount, aBF.Result().Length());
            if (aCount == 1)
            {
                Assert.InRange(aBF.Result().Value(1).First(), 4.5, 4.9); // the middle, moved a little by the strip's waves
                Assert.InRange(aBF.Result().Value(1).Last() - aBF.Result().Value(1).First(), 0, 0.01);
            }
            // told apart: 0.6 MB and 0.4 MB measured; given up: 44 MB and 5 MB
            Assert.True(aBytes < (isRational ? 200L << 20 : 5L << 20), $"{aBytes >> 10} KB at {anEnd}");
        }
    }

    // An arc beside a periodic band whose face crosses its seam, like the loft's top arcs beside its rim's band at large
    // chamfer lengths (unit 15AS). The exact intersection's polyhedron of the face's range past the seam takes in the whole
    // band, so the arc gave it many start points, each a Newton search that found nothing. The arc is now proved further from
    // the band over each of the face's two ranges than any point the exact intersection accepts, and it isn't run on them: the
    // result is the one it gave, and the least distance too, for a twentieth of the bytes
    [Fact]
    public void BeanFace_ArcBesideAPeriodicBandAcrossItsSeam_IsProvedApartForTheExactIntersection()
    {
        global::Kerf.Topology.Face aBand = new MakeFace(SampleSeparationTests.Ring(), 0, 1, 7.5, 14.5, 1e-7).Face();
        global::Kerf.Topology.Edge anArc = new MakeEdge(new Circle3D(new Frame3D(new Point3D(0, 0, 10.55), new Direction3D(0, 0, 1)), 4.0), 0.3, 2.9).Edge();
        long aBefore = GC.GetAllocatedBytesForCurrentThread();
        BeanFaceIntersector aBF = new(anArc, aBand);
        aBF.SetBeanParameters(0.3, 2.9);
        aBF.Perform();
        long aBytes = GC.GetAllocatedBytesForCurrentThread() - aBefore;
        Assert.True(aBF.IsDone);
        Assert.Equal(0, aBF.Result().Length());
        Assert.Equal(0.09409984118728228, aBF.MinimalSquareDistance()); // as before, to the last digit
        Assert.True(aBytes < 2L << 20, $"{aBytes >> 10} KB"); // 0.6 MB measured; 11.5 MB with the exact intersection run
    }

    // An edge that ends at the apex of a patch one of whose sides is a point: a cone as a Bezier surface, its axis the edge,
    // less the 1e-9 of its parameter a pave filler takes off an end (the corpus's bopfuse_complex/K9 and its kin). Every
    // sample of the surface along that side holds the apex, so the localisation lists all 729 against the edge's last
    // sample, and each took an extremum to find the apex again. Once it's found, a pair whose sample of the surface is
    // proved apart from the rest of the edge's sample is passed over (unit 15Y2, decision 2283): one extremum, and the same
    // part found
    [Fact]
    public void BeanFace_EdgeEndingAtAPatchsApex_FindsTheApexOnce()
    {
        const double K = 0.5522847498;
        Point3D anApex = new(100, 100, 40);
        Point3D[] aBase = [new(130, 100, -20), new(130, 100 + (30 * K), -20), new(100 + (30 * K), 130, -20), new(100, 130, -20)];
        Point3D[] aPoles = new Point3D[8];
        for (int i = 0; i < 4; i++)
        {
            aPoles[2 * i] = aBase[i];
            aPoles[(2 * i) + 1] = anApex;
        }
        global::Kerf.Topology.Face aCone = new MakeFace(new BezierSurface(new Grid<Point3D>(aPoles, 4, 2)), 1e-7).Face();
        global::Kerf.Topology.Edge anAxis = new MakeEdge(new BezierCurve3D([new Point3D(100, 100, 0), new Point3D(100, 100, 100)])).Edge();
        const double First = 1e-9, Last = 0.4 - 1e-9;

        // Three times in one context: the last has the face's projector and boxes ready, and allocates what the localisation
        // itself does
        IntersectionContext aContext = new();
        BeanFaceIntersector aBF = new();
        long aBytes = 0;
        for (int aRun = 0; aRun < 3; aRun++)
        {
            long aBefore = GC.GetAllocatedBytesForCurrentThread();
            aBF = new BeanFaceIntersector();
            aBF.SetContext(aContext);
            aBF.Init(anAxis, aCone);
            aBF.SetBeanParameters(First, Last);
            aBF.Perform();
            aBytes = GC.GetAllocatedBytesForCurrentThread() - aBefore;
        }
        Assert.True(aBF.IsDone);
        Assert.Equal(1, aBF.Result().Length());
        Assert.Equal(Last, aBF.Result().Value(1).Last(), 1e-12);
        Assert.Equal(0.3999999944522458, aBF.Result().Value(1).First(), 1e-12); // as with an extremum for each of the 729
        Assert.True(aBytes < 12L << 20, $"{aBytes >> 10} KB"); // 5.7 MB measured; 27.5 MB with the 729 extrema
    }

    /// <summary>An edge/face pair as BOPAlgo_EdgeFace runs it: through BOPTools_Parallel with the worker's context.</summary>
    private sealed class EFSolver(global::Kerf.Topology.Edge theE, global::Kerf.Topology.Face theF, double theFuzz)
        : BooleanParallel.IContextSolver<IntersectionContext>
    {
        private IntersectionContext? myContext;

        public string Result { get; private set; } = "";

        public EFSolver Fresh() => new(theE, theF, theFuzz);

        public void SetContext(IntersectionContext theContext) => myContext = theContext;

        public void Perform() => Result = RunEF(theE, theF, myContext!, theFuzz);
    }

    private static List<string> Run(List<EFSolver> theTemplate, bool theParallel)
    {
        List<EFSolver> aSolvers = [.. theTemplate.Select(s => s.Fresh())];
        BooleanParallel.Perform(theParallel, aSolvers, new IntersectionContext());
        return [.. aSolvers.Select(s => s.Result)];
    }

    /// <summary>
    /// The edge/face pairs of a recorded case on faces where the intersector caches boxes, the probe edges' tolerances
    /// 1e-7, 1e-5 and 1e-3 and every other pair with a fuzzy value of 1e-4, so that edges of different criteria meet
    /// the same faces in a different order on each worker: parallel runs give the serial result, which is each pair's
    /// fresh-context result.
    /// </summary>
    [Theory]
    [InlineData("mat-probes")]
    [InlineData("shell1-probes")]
    public void EdgeFace_ThroughBOPToolsParallel_GivesTheSerialResult(string theCase)
    {
        Case aCase = Cases[theCase];
        List<EFSolver> aTemplate = [];
        int k = 0;
        foreach (EFRun aRun in aCase.EF.Where(r => r.Localized).Take(120))
        {
            aTemplate.Add(new EFSolver(Edge(aCase, aCase.EA, aRun.I), Face(aCase, aRun.J), k++ % 2 == 1 ? 1.0e-4 : 0.0));
        }
        Assert.NotEmpty(aTemplate);
        List<string> aSerial;
        using (OsdParallel.ForceSerialScope())
        {
            aSerial = Run(aTemplate, true);
        }
        List<string> aFresh = [.. aTemplate.Select(s =>
        {
            EFSolver aS = s.Fresh();
            aS.SetContext(new IntersectionContext());
            aS.Perform();
            return aS.Result;
        })];
        Assert.Equal(aFresh, aSerial);
        foreach (int aDegree in new[] { 2, 4, Environment.ProcessorCount })
        {
            using (OsdParallel.MaxDegreeOfParallelismScope(aDegree))
            {
                Assert.Equal(aSerial, Run(aTemplate, true));
            }
        }
    }
}
