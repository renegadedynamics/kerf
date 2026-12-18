// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans.Tools;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using System.Reflection;
using Xunit.Abstractions;
using static Kerf.Topology.ShapeKind;

namespace Kerf.Kernel.Oracle.Tests;

/// <summary>
/// BOPTools_AlgoTools and IntTools_Context against native OCCT, through the classes the binding has (BOPTools and the
/// context aren't bound): <c>BOPTools_AlgoTools.ComputeState(point, solid, tol, context)</c> against a native
/// BRepClass3d_SolidClassifier, and the context's cached projectors (<c>ProjPS</c>, <c>ProjPC</c>) against native
/// GeomAPI_ProjectPointOnSurf and GeomAPI_ProjectPointOnCurve initialised as IntTools_Context initialises them.
/// </summary>
/// <remarks>
/// Both sides read the same brep files of data/occ and explore them in the same order. ComputeState is the context's
/// solid classifier's <c>Perform(P, tol)</c>; the native classifier is also made once per solid and reused, in the same
/// order of points, so both carry the same call history (the solid classifier's state between calls, decision 723).
/// Projections are compared bit for bit: the number of points, the lower distance and its parameters.
/// </remarks>
public class BOPToolsOracleTests(ITestOutputHelper output)
{
    private const int MaxFacesPerFile = 80;
    private const int PointsPerFace = 6;

    private static string Metadata(string theKey)
        => typeof(BOPToolsOracleTests).Assembly.GetCustomAttributes<AssemblyMetadataAttribute>()
                                      .Single(a => a.Key == theKey).Value.InThisCheckout()!;

    private readonly List<string> myMismatches = [];
    private int myComparisons;

    private void Same(double theNative, double thePort, string theWhat)
    {
        myComparisons++;
        if (Tape.PortOnly(theWhat, thePort, theNative))
        {
            return; // a known item's: compared with its snapshot of the port's value, to the bit (decision 2994)
        }
        if (BitConverter.DoubleToInt64Bits(theNative) != BitConverter.DoubleToInt64Bits(thePort))
        {
            myMismatches.Add($"{theWhat}: native {theNative:R}, port {thePort:R}");
        }
    }

    private static IEnumerable<string> Files() =>
        Directory.GetFiles(Path.Combine(Metadata("OcctSourceDir"), "data", "occ"), "*.brep").Order(StringComparer.Ordinal);

    private static (N.TopoDS_Shape N, Shape P)? Read(string theFile)
    {
        var aNShape = new N.TopoDS_Shape();
        using (var aBuilder = new N.BRep_Builder())
        {
            if (!N.BRepTools.Read(aNShape, theFile, aBuilder))
            {
                return null;
            }
        }
        if (!BrepTools.Read(out Shape aPShape, theFile))
        {
            return null;
        }
        return (aNShape, aPShape);
    }

    [Fact]
    public void ComputeState_of_points_matches_the_native_solid_classifier()
    {
        var aRnd = new Random(64401);
        int aSolids = 0, aPoints = 0;
        int[] aStates = new int[4];
        foreach (string aFile in Files())
        {
            if (Read(aFile) is not { } aShapes)
            {
                continue;
            }
            var aNExp = new N.TopExp_Explorer(aShapes.N, N.TopAbs_ShapeEnum.TopAbs_SOLID);
            var aPExp = new Explorer(aShapes.P, ShapeKind.Solid);
            int iS = 0;
            for (; aNExp.More() && iS < 4; aNExp.Next(), aPExp.Next(), iS++)
            {
                Assert.True(aPExp.More());
                Solid aPS = ShapeCasts.Solid(aPExp.Current());
                using var aNC = new N.BRepClass3d_SolidClassifier(aNExp.Current());
                var aCtx = new IntersectionContext();
                Box aBox = new();
                Bounds.Add(aPS, ref aBox);
                if (aBox.IsVoid)
                {
                    continue;
                }
                aBox.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
                aSolids++;
                // random points in and around the box, and points on and near the solid's vertices
                var aPnts = new List<Point3D>();
                for (int i = 0; i < 80; i++)
                {
                    aPnts.Add(new Point3D(x0 + (x1 - x0) * (1.2 * aRnd.NextDouble() - 0.1),
                                         y0 + (y1 - y0) * (1.2 * aRnd.NextDouble() - 0.1),
                                         z0 + (z1 - z0) * (1.2 * aRnd.NextDouble() - 0.1)));
                }
                int iV = 0;
                for (var aVExp = new Explorer(aPS, ShapeKind.Vertex); aVExp.More() && iV < 20; aVExp.Next(), iV++)
                {
                    Point3D aV = Tool.Pnt(ShapeCasts.Vertex(aVExp.Current()));
                    double d = 1e-3 * (x1 - x0) * aRnd.NextDouble();
                    aPnts.Add(new Point3D(aV.X + d, aV.Y - d, aV.Z + d));
                }
                foreach (Point3D aP in aPnts)
                {
                    double aTol = aRnd.Next(2) == 0 ? 1e-7 : 1e-4;
                    Containment aState = AlgoTools.ComputeState(aP, aPS, aTol, aCtx);
                    using N.gp_Pnt aNP = Oracle.ToNative(aP);
                    aNC.Perform(aNP, aTol);
                    aStates[(int)aState]++;
                    aPoints++;
                    Same((int)aNC.State(), (int)aState, $"{Path.GetFileName(aFile)} solid {iS} at ({aP.X:R}, {aP.Y:R}, {aP.Z:R}) tol {aTol}");
                }
            }
        }
        output.WriteLine($"ComputeState: {aSolids} solids, {aPoints} points, {myMismatches.Count} mismatches; "
                         + $"IN {aStates[0]}, OUT {aStates[1]}, ON {aStates[2]}, UNKNOWN {aStates[3]}");
        foreach (string aM in myMismatches.Take(30))
        {
            output.WriteLine(aM);
        }
        Assert.Empty(myMismatches);
    }

    [Fact]
    public void Context_projectors_match_native_projectors_initialised_alike()
    {
        var aRnd = new CountedRandom(64402);
        // Known items (decision 2994): each runs its whole body in port-only mode, every comparison it makes of the port's
        // value with native's made with its snapshot of the port's own value (Recorded/Snapshots), and is passed over to
        // where the recording's item ends; the items after it are compared as before
        Tape.KnownItem("Ball.brep face 16", new Tape.TapePoint(8280, 61514, 3343966972, 1687, 5280), KnownCauses.BoxesPastTheKnots);
        Tape.KnownItem("CrankArm.brep face 14", new Tape.TapePoint(20577, 148717, 3482964281, 4320, 13440), KnownCauses.LooseBoxes);
        Tape.KnownItem("Motor-c.brep face 1", new Tape.TapePoint(89887, 639441, 4158893268, 19230, 59568), KnownCauses.LooseBoxes);
        Tape.KnownItem("Motor-c.brep face 16", new Tape.TapePoint(90799, 646285, 98687966, 19395, 60108), KnownCauses.LooseBoxes);
        Tape.KnownItem("Motor-c.brep face 77", new Tape.TapePoint(94517, 674243, 3079117464, 20066, 62304), KnownCauses.LooseBoxes);
        Tape.KnownItem("Motor-c.brep face 79", new Tape.TapePoint(94639, 675161, 2304076399, 20088, 62376), KnownCauses.LooseBoxes);
        int aFaces = 0, aEdges = 0, aPoints = 0, aNearer = 0;
        foreach (string aFile in Files())
        {
            if (Read(aFile) is not { } aShapes)
            {
                continue;
            }
            string aName = Path.GetFileName(aFile);
            var aCtx = new IntersectionContext();
            // faces: ProjPS
            var aNExp = new N.TopExp_Explorer(aShapes.N, N.TopAbs_ShapeEnum.TopAbs_FACE);
            var aPExp = new Explorer(aShapes.P, ShapeKind.Face);
            for (int iF = 0; aNExp.More() && iF < MaxFacesPerFile; aNExp.Next(), aPExp.Next(), iF++)
            {
                int aFace = iF;
                Tape.Item($"{aName} face {aFace}", () =>
                {
                    Face aPF = ShapeCasts.Face(aPExp.Current());
                    if (Tool.Surface(aPF) is null)
                    {
                        return;
                    }
                    N.TopoDS_Face aNF = N.TopoDS.Face(aNExp.Current());
                    using var aNBAS = new N.BRepAdaptor_Surface(aNF, true);
                    using var aNProj = new N.GeomAPI_ProjectPointOnSurf();
                    aNProj.Init(N.BRep_Tool.Surface(aNF), aNBAS.FirstUParameter(), aNBAS.LastUParameter(),
                                aNBAS.FirstVParameter(), aNBAS.LastVParameter(), 1.0e-12);
                    aNProj.SetExtremaFlag(N.Extrema_ExtFlag.Extrema_ExtFlag_MIN);
                    ProjectPointOnSurface aPProj = aCtx.ProjPS(aPF);
                    aFaces++;
                    BrepTools.UVBounds(aPF, out double u1, out double u2, out double v1, out double v2);
                    Surface aS = Tool.Surface(aPF)!;
                    for (int i = 0; i < PointsPerFace; i++)
                    {
                        Point3D aOn = aS.Value(u1 + (u2 - u1) * aRnd.NextDouble(), v1 + (v2 - v1) * aRnd.NextDouble());
                        double d = aRnd.Next(3) switch { 0 => 0.0, 1 => 1e-4, _ => 0.1 };
                        Point3D aP = new(aOn.X + d * (aRnd.NextDouble() - 0.5), aOn.Y + d * (aRnd.NextDouble() - 0.5),
                                        aOn.Z + d * (aRnd.NextDouble() - 0.5));
                        using N.gp_Pnt aNP = Oracle.ToNative(aP);
                        aNProj.Perform(aNP);
                        aPProj.Perform(aP);
                        aPoints++;
                        string aWhat = $"{aName} face {iF} point {i}";
                        Same(aNProj.IsDone() ? 1 : 0, aPProj.IsDone ? 1 : 0, $"{aWhat} IsDone");
                        // where the port adds a nearer foot after native's extrema, it is checked apart (NearerFoot)
                        int aNNb = aNProj.NbPoints();
                        bool isAdded = NearerFoot.Added(aNNb, aPProj);
                        if (!isAdded)
                        {
                            Same(aNNb, aPProj.NbPoints(), $"{aWhat} NbPoints");
                        }
                        // in a known item the distance and parameters are compared (with its snapshot) where the port's
                        // projection is done and has points: past its divergence native's answers are stand-ins, which
                        // mustn't decide what is pinned (decision 2994); native is still asked as recorded
                        bool isBothDone = aNProj.IsDone() && aPProj.IsDone && aNProj.NbPoints() > 0 && aPProj.NbPoints() > 0;
                        if (Tape.IsPortOnly ? aPProj.IsDone && aPProj.NbPoints() > 0 : isBothDone)
                        {
                            double aNLower = aNProj.LowerDistance();
                            double nu = 0, nv = 0;
                            aNProj.LowerDistanceParameters(ref nu, ref nv);
                            aPProj.LowerDistanceParameters(out double pu, out double pv);
                            if (isAdded)
                            {
                                NearerFoot.Check(aPProj, aS, aP, aNLower, u1, u2, v1, v2, aWhat);
                                aNearer++;
                            }
                            else
                            {
                                Same(aNLower, aPProj.LowerDistance(), $"{aWhat} LowerDistance");
                                Same(nu, pu, $"{aWhat} U");
                                Same(nv, pv, $"{aWhat} V");
                            }
                        }
                    }
                }, aRnd);
            }
            // edges: ProjPC
            var aNEExp = new N.TopExp_Explorer(aShapes.N, N.TopAbs_ShapeEnum.TopAbs_EDGE);
            var aPEExp = new Explorer(aShapes.P, ShapeKind.Edge);
            for (int iE = 0; aNEExp.More() && iE < MaxFacesPerFile; aNEExp.Next(), aPEExp.Next(), iE++)
            {
                int anEdge = iE;
                Tape.Item($"{aName} edge {anEdge}", () =>
                {
                    Edge aPE = ShapeCasts.Edge(aPEExp.Current());
                    Curve3D? aC = Tool.Curve(aPE, out double f, out double l);
                    if (aC is null || Tool.Degenerated(aPE))
                    {
                        return;
                    }
                    N.TopoDS_Edge aNE = N.TopoDS.Edge(aNEExp.Current());
                    double nf = 0, nl = 0;
                    N.Geom_Curve? aNC = N.BRep_Tool.Curve(aNE, ref nf, ref nl);
                    using var aNProj = new N.GeomAPI_ProjectPointOnCurve();
                    aNProj.Init(aNC, nf, nl);
                    ProjectPointOnCurve aPProj = aCtx.ProjPC(aPE);
                    aEdges++;
                    for (int i = 0; i < PointsPerFace; i++)
                    {
                        Point3D aOn = aC.Value(f + (l - f) * (1.2 * aRnd.NextDouble() - 0.1));
                        double d = aRnd.Next(3) switch { 0 => 0.0, 1 => 1e-4, _ => 0.1 };
                        Point3D aP = new(aOn.X + d * (aRnd.NextDouble() - 0.5), aOn.Y + d * (aRnd.NextDouble() - 0.5),
                                        aOn.Z + d * (aRnd.NextDouble() - 0.5));
                        using N.gp_Pnt aNP = Oracle.ToNative(aP);
                        aNProj.Perform(aNP);
                        aPProj.Perform(aP);
                        aPoints++;
                        string aWhat = $"{aName} edge {iE} point {i}";
                        Same(aNProj.NbPoints(), aPProj.NbPoints(), $"{aWhat} NbPoints");
                        bool isBothFound = aNProj.NbPoints() > 0 && aPProj.NbPoints() > 0;
                        if (Tape.IsPortOnly ? aPProj.NbPoints() > 0 : isBothFound) // as for faces
                        {
                            Same(aNProj.LowerDistance(), aPProj.LowerDistance(), $"{aWhat} LowerDistance");
                            Same(aNProj.LowerDistanceParameter(), aPProj.LowerDistanceParameter(), $"{aWhat} parameter");
                        }
                    }
                }, aRnd);
            }
        }
        output.WriteLine($"Projections: {aFaces} faces, {aEdges} edges, {aPoints} points, {aNearer} nearer feet added, {myComparisons} comparisons, "
                         + $"{myMismatches.Count} mismatches");
        // The corpus faces' points where native's nearest extremum was further than a point of the face (NearerFoot), pinned
        Assert.Equal(3, aNearer);
        foreach (string aM in myMismatches.Take(30))
        {
            output.WriteLine(aM);
        }
        Assert.Empty(myMismatches);
    }
}
