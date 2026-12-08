// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans.Api;
using Kerf.Engine.Classification;
using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Healing.Fixes;
using Kerf.Engine.Healing.Upgrade;
using Kerf.Engine.Measurement;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using System.Diagnostics;
using System.Globalization;
using Xunit.Abstractions;
using static Kerf.Topology.ShapeKind;

namespace Kerf.Kernel.Oracle.Tests;

/// <summary>
/// BRepFilletAPI_MakeFillet and MakeChamfer (unit 7N3, over 7N2's builder and 7R's reconstruction) against native
/// OCCT: every edge of primitives, Boolean results and data/occ's solids, singly and in chains (all the edges, the
/// edges of a face), constant and evolving radii, chamfers by one and two distances and by a distance and an angle,
/// radii too large (the faulty-contour diagnostics), OCCT's GTests' inputs and build123d.NET's MaxFillet probes.
/// </summary>
/// <remarks>
/// Both sides read the input from the same BRep text (the port's frozen, as a caller's). The reconstruction differs
/// from native's HBuilder in the order of the faces (decision 1114), so the results are compared geometrically
/// (decision 992, 7R's comparison): volume and area (1e-6 relative), the counts of solids, shells, faces, edges and
/// vertices, BRepCheck's validity, the optimal bounding box (1e-4 of the diagonal), and the history as sets of
/// (surface type, area): <c>Modified</c> and <c>IsDeleted</c> of every input face, <c>Generated</c> of every input edge.
/// The exception, IsDone and the diagnostics (contours, faulty contours, stripe statuses, computed surfaces, faulty
/// vertices, HasResult) must be native's exactly. The port's input must be unchanged and its result frozen.
/// </remarks>
public sealed class BRepFilletAPIMakeFilletOracleTests(ITestOutputHelper output)
{
    /// <summary>
    /// An edge of a case: its index in TopExp::MapShapes(input, EDGE) and its parameters. A fillet: radius R1, or R1 to
    /// R2 (R2 &gt; 0), or the (parameter, radius) pairs <see cref="Pairs"/>. A chamfer: distance R1, or R1 on the edge's
    /// first face and R2 (Mode 0, R2 &gt; 0), or R1 and the angle R2 in degrees (Mode 1).
    /// </summary>
    internal sealed record CaseEdge(int K, double R1, double R2 = -1, int Mode = 0, double[]? Pairs = null);

    internal sealed record Case(string Name, bool Chamfer, CaseEdge[] Edges);

    internal sealed class Tally
    {
        public int Runs, SameError, NotDone, Done, Equal, NativeInvalid;
        public readonly SortedDictionary<string, int> Errors = new(StringComparer.Ordinal);
        public readonly List<string> Differences = [];
        public readonly List<string> PortInvalid = [];
        public readonly List<string> Attributed = [];
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Cases

    private static double Diagonal(in Shape theShape)
    {
        Box aBox = new();
        Bounds.Add(theShape, ref aBox);
        return Math.Sqrt(aBox.SquareExtent());
    }

    private static IndexedSet<Shape> Map(in Shape S, ShapeKind T)
    {
        IndexedSet<Shape> M = new(ShapeHasher.Instance);
        Exploration.MapShapes(S, T, M);
        return M;
    }

    /// <summary>The edges that are not degenerated and lie between two different faces (filletable).</summary>
    private static List<int> SharpEdges(in Shape S)
    {
        IndexedSet<Shape> anEdges = Map(S, ShapeKind.Edge);
        IndexedMap<Shape, NCollection_List<Shape>> EF = new(ShapeHasher.Instance);
        Exploration.MapShapesAndAncestors(S, ShapeKind.Edge, ShapeKind.Face, EF);
        List<int> r = [];
        for (int k = 1; k <= anEdges.Count; k++)
        {
            Edge E = ShapeCasts.Edge(anEdges[k - 1]);
            if (Tool.Degenerated(E) || !EF.ContainsKey(E))
            {
                continue;
            }
            NCollection_List<Shape> L = EF.GetValue(E);
            if (L.Extent() == 2 && !L.First().IsSame(L.Last()))
            {
                r.Add(k);
            }
        }
        return r;
    }

    /// <summary>The cases on a solid: each edge singly, evolving, chamfered; all the edges; each face's edges; too large.</summary>
    internal static IEnumerable<Case> SolidCases(string theName, Shape theShape, bool theFull = true, int theMaxEdges = 1000)
    {
        double d = Diagonal(theShape);
        double r = Math.Round(d * 0.03, 3);
        List<int> aSharp = SharpEdges(theShape);
        List<int> aSingles = aSharp.Take(theMaxEdges).ToList();
        foreach (int k in aSingles)
        {
            yield return new Case($"{theName} e{k} r{r}", false, [new CaseEdge(k, r)]);
            if (theFull)
            {
                yield return new Case($"{theName} e{k} r{r}-{2 * r}", false, [new CaseEdge(k, r, 2 * r)]);
                yield return new Case($"{theName} e{k} pairs", false, [new CaseEdge(k, r, Mode: 1, Pairs: [0.0, r, 0.4, 1.5 * r, 1.0, r])]);
            }
            yield return new Case($"{theName} e{k} chamfer {r}", true, [new CaseEdge(k, r)]);
            if (theFull)
            {
                yield return new Case($"{theName} e{k} chamfer {r} {1.5 * r}", true, [new CaseEdge(k, r, 1.5 * r)]);
                yield return new Case($"{theName} e{k} chamfer {r} 30deg", true, [new CaseEdge(k, r, 30.0, 1)]);
            }
        }
        if (aSharp.Count == 0)
        {
            yield break;
        }
        yield return new Case($"{theName} all r{r}", false, [.. aSharp.Select(k => new CaseEdge(k, r))]);
        yield return new Case($"{theName} all chamfer {r}", true, [.. aSharp.Select(k => new CaseEdge(k, r))]);
        if (theFull)
        {
            // the edges of each of the first faces (a chain round the face)
            IndexedSet<Shape> aFaces = Map(theShape, ShapeKind.Face);
            IndexedSet<Shape> anEdges = Map(theShape, ShapeKind.Edge);
            for (int f = 1; f <= Math.Min(3, aFaces.Count); f++)
            {
                List<int> aChain = [];
                for (Explorer ex = new(aFaces[f - 1], ShapeKind.Edge); ex.More(); ex.Next())
                {
                    int k = anEdges.IndexOf(ex.Current()) + 1;
                    if (aSharp.Contains(k) && !aChain.Contains(k))
                    {
                        aChain.Add(k);
                    }
                }
                if (aChain.Count > 0)
                {
                    yield return new Case($"{theName} face{f} edges r{r}", false, [.. aChain.Select(k => new CaseEdge(k, r))]);
                }
            }
            // radii too large: the faulty-contour diagnostics
            yield return new Case($"{theName} e{aSharp[0]} too large r{Math.Round(d, 3)}", false, [new CaseEdge(aSharp[0], Math.Round(d, 3))]);
            yield return new Case($"{theName} all too large r{Math.Round(0.3 * d, 3)}", false,
                                  [.. aSharp.Select(k => new CaseEdge(k, Math.Round(0.3 * d, 3)))]);
        }
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Tests

    [Fact]
    public void Primitives_and_Boolean_results_as_native()
    {
        var aTally = new Tally();
        using var aRun = new ShapeFixOracleRun(output, "fillet");
        var aWatch = Stopwatch.StartNew();
        foreach ((string aName, Shape aShape) in Tape.Budget(BRepOffsetAPIMakeThickSolidOracleTests.Solids()))
        {
            foreach (Case aCase in SolidCases(aName, aShape))
            {
                Compare(aRun, aTally, aCase, aShape);
            }
        }
        output.WriteLine($"time {aWatch.Elapsed.TotalSeconds:F0} s");
        Report(aTally, "primitives and Boolean results", KnownPrimitiveDifferences);
    }

    [Fact]
    public void Data_occ_solids_as_native()
    {
        var aTally = new Tally();
        using var aRun = new ShapeFixOracleRun(output, "fillet");
        string aDir = Path.Combine(ShapeFixOracleRun.Metadata("OcctSourceDir"), "data", "occ");
        var aWatch = Stopwatch.StartNew();
        foreach (string aFile in Tape.Budget(Directory.GetFiles(aDir, "*.brep").Order(StringComparer.Ordinal), isSpread: true))
        {
            if (new FileInfo(aFile).Length > 300_000)
            {
                continue;
            }
            Assert.True(BrepTools.Read(out Shape aShape, aFile));
            if (aShape.IsDefault || !new Explorer(aShape, ShapeKind.Solid).More())
            {
                continue;
            }
            string aName = Path.GetFileNameWithoutExtension(aFile);
            foreach (Case aCase in SolidCases(aName, aShape, false, 24))
            {
                Compare(aRun, aTally, aCase, aShape);
            }
        }
        output.WriteLine($"time {aWatch.Elapsed.TotalSeconds:F0} s");
        Report(aTally, "data/occ solids up to 300 kB", KnownDataOccDifferences);
    }

    [Fact]
    public void OCCTs_GTests_inputs_as_native()
    {
        // OCC1077: box common sphere, cut by a cylinder, the section edges filleted (BRepFilletAPI_MakeFillet_Test)
        var aTally = new Tally();
        using var aRun = new ShapeFixOracleRun(output, "fillet");
        Shape aCommon = new Common(new MakeBox(new Point3D(-5, -5, -5), 10, 10, 10).Shape(),
                                                      new MakeSphere(7).Shape()).Shape();
        Shape aCyl1 = new ApiMakeCylinder(new Frame3D(new Point3D(0, 0, -10), new Direction3D(0, 0, 1)), 3, 20).Shape();
        Cut aCut = new(aCommon, aCyl1);
        Shape aCutShape = aCut.Shape();
        IndexedSet<Shape> anEdges = Map(aCutShape, ShapeKind.Edge);
        CaseEdge[] aSection = [.. aCut.SectionEdges().Select(e => new CaseEdge(anEdges.IndexOf(e) + 1, 0.7))];
        Compare(aRun, aTally, new Case("OCC1077 first cut, section edges r0.7", false, aSection), aCutShape);
        foreach (CaseEdge e in aSection)
        {
            Compare(aRun, aTally, new Case($"OCC1077 first cut, e{e.K} r0.7", false, [e]), aCutShape);
        }
        // the next cuts, on the port's filleted and fixed result (as the GTest builds it)
        Shape aStage = aCutShape;
        {
            MakeFillet aF = new(aCutShape);
            foreach (CaseEdge e in aSection)
            {
                aF.Add(0.7, ShapeCasts.Edge(anEdges[e.K - 1]));
            }
            ShapeFixer aFix = new(aF.Shape());
            aFix.Perform();
            aStage = aFix.Shape();
        }
        Shape[] aCyls =
        [
            new ApiMakeCylinder(new Frame3D(new Point3D(-10, 0, 0), new Direction3D(1, 0, 0)), 3, 20).Shape(),
            new ApiMakeCylinder(new Frame3D(new Point3D(0, -10, 0), new Direction3D(0, 1, 0)), 3, 20).Shape(),
        ];
        // Native was recorded on the port's fillet of the first cut as it was before unit 15W put it on the rolling ball
        // (decision 2156): the next cuts' inputs, the port's own, are no longer those, and native can't be asked again.
        // Its recorded steps for them (calls 510 to 1557, the arguments' running check as recorded after them) are passed
        // over, and the port's fillets of the next cuts are checked by the ball instead: valid, and on it.
        Tape.SkipRecorded(1557, 2301023607, "the port's fillets that were the next cuts' inputs are on the ball since decision 2156");
        for (int c = 0; c < aCyls.Length; c++)
        {
            Cut aCutC = new(aStage, aCyls[c]);
            Shape aCutCShape = aCutC.Shape();
            IndexedSet<Shape> anEdgesC = Map(aCutCShape, ShapeKind.Edge);
            MakeFillet aF = new(aCutCShape);
            foreach (Shape e in aCutC.SectionEdges())
            {
                aF.Add(0.7, ShapeCasts.Edge(anEdgesC[anEdgesC.IndexOf(e)]));
            }
            aF.Build();
            Assert.True(aF.IsDone, $"OCC1077 cut {c + 2}");
            Assert.True(new Analyzer(aF.Shape()).IsValid(), $"OCC1077 cut {c + 2}");
            double[] aMisses = BallMisses(aF, aCutCShape, 0.7);
            output.WriteLine($"OCC1077 cut {c + 2}, section edges r0.7, the walked surfaces against the ball: "
                             + string.Join(" ", aMisses.Select(m => m.ToString("G2", CultureInfo.InvariantCulture))));
            // All on the ball to the approximation's tolerance (1e-4), the second cut's to 1.7e-6, but four of the third's:
            // its surfaces 10 to 13, the first four of its second contour, where it runs between the two earlier fillets at
            // the three cylinders' corner, miss by 7.1e-3 and 1.2e-3 (1% and 0.2% of the radius); left open (decision 2164)
            int[] anOff = [.. Enumerable.Range(1, aMisses.Length).Where(i => aMisses[i - 1] >= 1.0e-4)];
            Assert.Equal(c == 1 ? [10, 11, 12, 13] : [], anOff);
            Assert.All(anOff, i => Assert.True(aMisses[i - 1] < 1.0e-2, $"OCC1077 cut {c + 2}, surface {i}: the ball misses by {aMisses[i - 1]}"));
            ShapeFixer aFix = new(aF.Shape());
            aFix.Perform();
            aStage = aFix.Shape();
        }
        // OCC426: three revolved rings fused and unified, every edge r1
        Compare(aRun, aTally, new Case("OCC426 all edges r1", false, [.. SharpEdges(OCC426Input()).Select(k => new CaseEdge(k, 1.0))]),
                OCC426Input());
        {
            // its difference from native, attributed below, is the ball's: the port's walked faces are on it
            Shape anInput = OCC426Input();
            IndexedSet<Shape> anEdges426 = Map(anInput, ShapeKind.Edge);
            MakeFillet aF = new(anInput);
            foreach (int k in SharpEdges(anInput))
            {
                aF.Add(1.0, ShapeCasts.Edge(anEdges426[k - 1]));
            }
            aF.Build();
            double[] aMisses = BallMisses(aF, anInput, 1.0);
            output.WriteLine("OCC426 all edges r1, the walked surfaces against the ball: "
                             + string.Join(" ", aMisses.Select(m => m.ToString("G2", CultureInfo.InvariantCulture))));
            Assert.All(aMisses, m => Assert.True(m < 1.0e-4, $"OCC426: the ball misses by {m}"));
        }
        // OCC570: a box's first wire, variable and constant radii
        Shape aBox = new MakeBox(100, 100, 100).Shape();
        IndexedSet<Shape> aBoxEdges = Map(aBox, ShapeKind.Edge);
        List<int> aWire = [];
        for (Explorer ex = new(new Explorer(aBox, ShapeKind.Wire).Current(), ShapeKind.Edge); ex.More(); ex.Next())
        {
            aWire.Add(aBoxEdges.IndexOf(ex.Current()) + 1);
        }
        double[] aVar = [0.0, 5.0, 0.3, 15.0, 0.7, 15.0, 1.0, 5.0];
        Compare(aRun, aTally, new Case("OCC570", false, [new CaseEdge(aWire[0], 0, Mode: 1, Pairs: aVar), new CaseEdge(aWire[1], 5.0),
                                                           new CaseEdge(aWire[2], 0, Mode: 1, Pairs: aVar), new CaseEdge(aWire[3], 5.0)]), aBox);
        Report(aTally, "OCCT's GTests' inputs", KnownGTestDifferences);
    }

    // The most a ball of the radius, centred along the normal of a walked fillet face at 9 by 5 points of each, misses
    // touching the filleted shape by: its centre is at the radius from it (decision 2156's ball test, as unit 15W measured
    // the corpus). The walked faces are the stripes' surfaces, the data structure's first; the corners' after them are
    // filled, not walked, so not the ball's (decision 2164)
    private static double[] BallMisses(MakeFillet theFillet, in Shape theInput, double theRadius)
    {
        int aWalked = Enumerable.Range(1, theFillet.ContourCount).Sum(theFillet.NbSurf);
        double[] aMisses = new double[aWalked];
        for (int i = 1; i <= aWalked; i++)
        {
            double aWorst = 0;
            foreach (Shape aFace in theFillet.NewFaces(i))
            {
                var aSurface = new FaceSurfaceAdaptor(ShapeCasts.Face(aFace));
                for (int a = 1; a < 10; a++)
                {
                    for (int b = 1; b < 6; b++)
                    {
                        double u = aSurface.FirstUParameter() + (aSurface.LastUParameter() - aSurface.FirstUParameter()) * a / 10;
                        double v = aSurface.FirstVParameter() + (aSurface.LastVParameter() - aSurface.FirstVParameter()) * b / 6;
                        if (new FaceClassifier(ShapeCasts.Face(aFace), new Point2D(u, v), 1.0e-7).State() != Containment.In)
                        {
                            continue;
                        }
                        aSurface.D1(u, v, out Point3D p, out Vector3D du, out Vector3D dv);
                        Vector3D n = du.Cross(dv);
                        n = n.Divided(n.Magnitude).Multiplied(theRadius);
                        double aMiss = double.MaxValue;
                        foreach (double s in new[] { 1.0, -1.0 })
                        {
                            var aDist = new DistanceShapeShape(theInput, new MakeVertex(new Point3D(p.X + s * n.X, p.Y + s * n.Y, p.Z + s * n.Z)).Vertex());
                            aMiss = Math.Min(aMiss, Math.Abs(aDist.Value() - theRadius));
                        }
                        aWorst = Math.Max(aWorst, aMiss);
                    }
                }
            }
            aMisses[i - 1] = aWorst;
        }
        return aMisses;
    }

    private static Shape OCC426Input()
    {
        Shape Ring(double r1, double r2, double z1, double z2, double a, double angle)
        {
            MakePolygon aW = new();
            double c = Math.Cos(a), s = Math.Sin(a);
            aW.Add(new Point3D(r1 * c, r1 * s, z1));
            aW.Add(new Point3D(r2 * c, r2 * s, z1));
            aW.Add(new Point3D(r2 * c, r2 * s, z2));
            aW.Add(new Point3D(r1 * c, r1 * s, z2));
            aW.Add(new Point3D(r1 * c, r1 * s, z1));
            Face aF = new MakeFace(aW.Wire(), false).Face();
            return new ApiMakeRevol(aF, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), angle).Shape();
        }
        Shape aRs1 = Ring(10, 20, 0, 10, 0, 2 * Math.PI);
        Shape aRs2 = Ring(10, 20, 10, 20, Math.PI / 4, 270.0 * Math.PI / 180.0);
        Shape aRs3 = Ring(10, 20, 20, 30, 0, 2 * Math.PI);
        Shape aFuse = new Fuse(new Fuse(aRs3, aRs2).Shape(), aRs1).Shape();
        UnifySameDomain aU = new(aFuse, true, true, true);
        aU.Build();
        return aU.Shape();
    }

    /// <summary>
    /// build123d.NET's <c>Shape3D.MaxFillet</c>: a binary search on the radius, a new MakeFillet per probe, a probe
    /// failing when the build throws or the result is invalid. The probes and the radius found must be native's.
    /// </summary>
    [Fact]
    public void Build123d_MaxFillet_probes_as_native()
    {
        using var aRun = new ShapeFixOracleRun(output, "fillet");
        List<string> aDifferences = [];
        int aProbes = 0, aSearches = 0;
        Shape aBox = new MakeBox(10, 20, 30).Shape();
        Shape aCyl = new ApiMakeCylinder(5, 12).Shape();
        List<(string, Shape, int[])> aSearchCases =
        [
            ("box all edges", aBox, [.. SharpEdges(aBox)]),
            ("box edge 1", aBox, [1]),
            ("box edges 1 2", aBox, [1, 2]),
            ("cylinder circles", aCyl, [.. SharpEdges(aCyl)]),
        ];
        foreach ((string Name, Shape Shape) s in BRepOffsetAPIMakeThickSolidOracleTests.Solids().Where(s => s.Name is "L prism" or "box with hole" or "wedge"))
        {
            aSearchCases.Add((s.Name + " all edges", s.Shape, [.. SharpEdges(s.Shape)]));
        }
        foreach ((string aName, Shape aShape, int[] anEdges) in aSearchCases)
        {
            if (aRun.Read(BRepOffsetAPIMakeThickSolidOracleTests.Native(aRun, aShape)) is not (N.TopoDS_Shape aNIn, Shape aPIn))
            {
                continue;
            }
            aSearches++;
            List<string> aNTrace = [], aPTrace = [];
            double aN = MaxFillet(aNTrace, w => ProbeNative(aNIn, anEdges, w), Diagonal(aPIn));
            double aP = MaxFillet(aPTrace, w => ProbePort(aPIn, anEdges, w), Diagonal(aPIn));
            aProbes += aNTrace.Count;
            output.WriteLine($"{aName}: native {aN:R} [{string.Join(' ', aNTrace)}], port {aP:R}");
            if (!aN.Equals(aP) || !aNTrace.SequenceEqual(aPTrace))
            {
                aDifferences.Add($"{aName}: native {aN:R} [{string.Join(' ', aNTrace)}], port {aP:R} [{string.Join(' ', aPTrace)}]");
            }
        }
        output.WriteLine($"MaxFillet: {aSearches} searches, {aProbes} probes; {aDifferences.Count} differ");
        foreach (string d in aDifferences)
        {
            output.WriteLine("  " + d);
        }
        Assert.All(aDifferences, d => Assert.True(KnownMaxFilletDifferences.Any(k => d.StartsWith(k, StringComparison.Ordinal)), d));
    }

    // Shape3D.MaxFillet: Search(0, 2 * diagonal), tolerance 0.1, 10 iterations (NaN when it gives up).
    private static double MaxFillet(List<string> theTrace, Func<double, bool> theProbe, double theDiagonal)
    {
        double Search(double windowMin, double windowMax, int iteration)
        {
            double windowMid = (windowMin + windowMax) / 2;
            if (iteration == 10)
            {
                return double.NaN;
            }
            bool ok = theProbe(windowMid);
            theTrace.Add((ok ? "+" : "-") + windowMid.ToString("G6", CultureInfo.InvariantCulture));
            if (!ok)
            {
                return Search(windowMin, windowMid, iteration + 1);
            }
            return windowMid - windowMin <= 0.1 ? windowMid : Search(windowMid, windowMax, iteration + 1);
        }
        return Search(0.0, 2 * theDiagonal, 0);
    }

    private static bool ProbeNative(N.TopoDS_Shape theInput, int[] theEdges, double theR)
    {
        try
        {
            using var anEdges = new N.TopTools_IndexedMapOfShape();
            N.TopExp.MapShapes(theInput, N.TopAbs_ShapeEnum.TopAbs_EDGE, anEdges);
            using var aB = new N.BRepFilletAPI_MakeFillet(theInput);
            foreach (int k in theEdges)
            {
                aB.Add(theR, N.TopoDS.Edge(anEdges.FindKey(k)));
            }
            using N.TopoDS_Shape aRes = aB.Shape();
            using var anA = new N.BRepCheck_Analyzer(aRes);
            return anA.IsValid();
        }
        catch (N.OcctException)
        {
            return false;
        }
    }

    private static bool ProbePort(in Shape theInput, int[] theEdges, double theR)
    {
        try
        {
            IndexedSet<Shape> anEdges = Map(theInput, ShapeKind.Edge);
            MakeFillet aB = new(theInput);
            foreach (int k in theEdges)
            {
                aB.Add(theR, ShapeCasts.Edge(anEdges[k - 1]));
            }
            return new Analyzer(aB.Shape()).IsValid();
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return false;
        }
    }

    // ---------------------------------------------------------------------------------------------------------------
    // One comparison

    /// <summary>A side's run: the exception, the status and diagnostics, the result, the history over the result's faces.</summary>
    internal sealed record Outcome(string? Error, string Status, Shape? Result, Dictionary<string, (bool Deleted, int[] Faces)> History);

    private static string Status(bool theDone, int theContours, IEnumerable<string> theDiagnostics) =>
        $"done={theDone} contours={theContours} " + string.Join(' ', theDiagnostics);

    internal Outcome RunNative(ShapeFixOracleRun theRun, Case theCase, N.TopoDS_Shape theInput)
    {
        using var anEdges = new N.TopTools_IndexedMapOfShape();
        N.TopExp.MapShapes(theInput, N.TopAbs_ShapeEnum.TopAbs_EDGE, anEdges);
        using var aFaces = new N.TopTools_IndexedMapOfShape();
        N.TopExp.MapShapes(theInput, N.TopAbs_ShapeEnum.TopAbs_FACE, aFaces);
        using var anEF = new N.TopTools_IndexedDataMapOfShapeListOfShape();
        N.TopExp.MapShapesAndAncestors(theInput, N.TopAbs_ShapeEnum.TopAbs_EDGE, N.TopAbs_ShapeEnum.TopAbs_FACE, anEF);
        N.BRepFilletAPI_MakeFillet? aF = null;
        N.BRepFilletAPI_MakeChamfer? aC = null;
        try
        {
            N.BRepBuilderAPI_MakeShape aMaker;
            if (theCase.Chamfer)
            {
                aC = new N.BRepFilletAPI_MakeChamfer(theInput);
                aMaker = aC;
                foreach (CaseEdge e in theCase.Edges)
                {
                    N.TopoDS_Edge E = N.TopoDS.Edge(anEdges.FindKey(e.K));
                    using N.TopTools_ListOfShape aL = anEF.FindFromKey(E);
                    N.TopoDS_Face F = N.TopoDS.Face(aL.First());
                    if (e.Mode == 1)
                    {
                        aC.AddDA(e.R1, e.R2 * Math.PI / 180.0, E, F);
                    }
                    else if (e.R2 < 0)
                    {
                        aC.Add(e.R1, E);
                    }
                    else
                    {
                        aC.Add(e.R1, e.R2, E, F);
                    }
                }
            }
            else
            {
                aF = new N.BRepFilletAPI_MakeFillet(theInput);
                aMaker = aF;
                foreach (CaseEdge e in theCase.Edges)
                {
                    N.TopoDS_Edge E = N.TopoDS.Edge(anEdges.FindKey(e.K));
                    if (e.Pairs is double[] p)
                    {
                        using var anArray = new N.TColgp_Array1OfPnt2d(1, p.Length / 2);
                        for (int i = 0; i < p.Length / 2; i++)
                        {
                            anArray.SetValue(i + 1, new N.gp_Pnt2d(p[2 * i], p[2 * i + 1]));
                        }
                        aF.Add(anArray, E);
                    }
                    else if (e.R2 > 0)
                    {
                        aF.Add(e.R1, e.R2, E);
                    }
                    else
                    {
                        aF.Add(e.R1, E);
                    }
                }
            }
            aMaker.Build();
            bool isDone = aMaker.IsDone();
            string aStatus;
            if (aF is not null)
            {
                List<string> aDiag = [$"faulty={aF.NbFaultyContours()}:" + string.Join(',', Enumerable.Range(1, aF.NbFaultyContours()).Select(aF.FaultyContour))];
                aDiag.Add("statuses=" + string.Join(',', Enumerable.Range(1, aF.NbContours()).Select(ic => (int)aF.StripeStatus(ic))));
                aDiag.Add("computed=" + string.Join(',', Enumerable.Range(1, aF.NbContours()).Select(aF.NbComputedSurfaces)));
                aDiag.Add($"faultyvertices={aF.NbFaultyVertices()} hasresult={aF.HasResult()}");
                aStatus = Status(isDone, aF.NbContours(), aDiag);
            }
            else
            {
                aStatus = Status(isDone, aC!.NbContours(), Enumerable.Range(1, aC.NbContours()).Select(ic => $"edges{ic}={aC.NbEdges(ic)}"));
            }
            if (!isDone)
            {
                return new Outcome(null, aStatus, null, []);
            }
            using N.TopoDS_Shape aRes = aMaker.Shape();
            string aText = theRun.NativeText(aRes);
            using var aResFaces = new N.TopTools_IndexedMapOfShape();
            N.TopExp.MapShapes(aRes, N.TopAbs_ShapeEnum.TopAbs_FACE, aResFaces);
            Dictionary<string, (bool, int[])> aHistory = [];
            for (int i = 1; i <= aFaces.Extent(); i++)
            {
                using N.TopoDS_Shape S = aFaces.FindKey(i);
                using N.TopTools_ListOfShape aL = aMaker.Modified(S);
                aHistory["F" + i] = (aMaker.IsDeleted(S), [.. aL.Select(x => aResFaces.FindIndex(x))]);
            }
            for (int k = 1; k <= anEdges.Extent(); k++)
            {
                using N.TopoDS_Shape S = anEdges.FindKey(k);
                using N.TopTools_ListOfShape aL = aMaker.Generated(S);
                if (aL.Extent() > 0)
                {
                    aHistory["E" + k] = (false, [.. aL.Select(x => aResFaces.FindIndex(x))]);
                }
            }
            // the input's solids (unit 7R3, decision 1161): IsDeleted, and the faces of the solids Modified gives
            using var aSolids = new N.TopTools_IndexedMapOfShape();
            N.TopExp.MapShapes(theInput, N.TopAbs_ShapeEnum.TopAbs_SOLID, aSolids);
            for (int i = 1; i <= aSolids.Extent(); i++)
            {
                using N.TopoDS_Shape S = aSolids.FindKey(i);
                using N.TopTools_ListOfShape aL = aMaker.Modified(S);
                List<int> aSolidFaces = [];
                foreach (N.TopoDS_Shape aSo in aL)
                {
                    using var aSoFaces = new N.TopTools_IndexedMapOfShape();
                    N.TopExp.MapShapes(aSo, N.TopAbs_ShapeEnum.TopAbs_FACE, aSoFaces);
                    for (int j = 1; j <= aSoFaces.Extent(); j++)
                    {
                        using N.TopoDS_Shape aFace = aSoFaces.FindKey(j);
                        aSolidFaces.Add(aResFaces.FindIndex(aFace));
                    }
                }
                GC.KeepAlive(aL); // decision 1109: the list outlives its native iterator
                aHistory["So" + i] = (aMaker.IsDeleted(S), [.. aSolidFaces]);
            }
            return new Outcome(null, aStatus, BooleanOracleTests.ReadPort(aText), aHistory);
        }
        catch (N.OcctException e)
        {
            return new Outcome(ShapeFixOracleRun.ErrorOf(e), "", null, []);
        }
        finally
        {
            aF?.Dispose();
            aC?.Dispose();
        }
    }

    internal static Outcome RunPort(Case theCase, Shape theInput)
    {
        IndexedSet<Shape> anEdges = Map(theInput, ShapeKind.Edge);
        IndexedSet<Shape> aFaces = Map(theInput, ShapeKind.Face);
        IndexedMap<Shape, NCollection_List<Shape>> EF = new(ShapeHasher.Instance);
        Exploration.MapShapesAndAncestors(theInput, ShapeKind.Edge, ShapeKind.Face, EF);
        try
        {
            LocalOperation aMaker;
            string aStatus;
            if (theCase.Chamfer)
            {
                MakeChamfer aC = new(theInput);
                aMaker = aC;
                foreach (CaseEdge e in theCase.Edges)
                {
                    Edge E = ShapeCasts.Edge(anEdges[e.K - 1]);
                    Face F = ShapeCasts.Face(EF.GetValue(E).First());
                    if (e.Mode == 1)
                    {
                        aC.AddDA(e.R1, e.R2 * Math.PI / 180.0, E, F);
                    }
                    else if (e.R2 < 0)
                    {
                        aC.Add(e.R1, E);
                    }
                    else
                    {
                        aC.Add(e.R1, e.R2, E, F);
                    }
                }
                aC.Build();
                aStatus = Status(aC.IsDone, aC.ContourCount, Enumerable.Range(1, aC.ContourCount).Select(ic => $"edges{ic}={aC.NbEdges(ic)}"));
            }
            else
            {
                MakeFillet aF = new(theInput);
                aMaker = aF;
                foreach (CaseEdge e in theCase.Edges)
                {
                    Edge E = ShapeCasts.Edge(anEdges[e.K - 1]);
                    if (e.Pairs is double[] p)
                    {
                        NCollection_Array1<Point2D> anArray = new(1, p.Length / 2);
                        for (int i = 0; i < p.Length / 2; i++)
                        {
                            anArray.SetValue(i + 1, new Point2D(p[2 * i], p[2 * i + 1]));
                        }
                        aF.Add(anArray, E);
                    }
                    else if (e.R2 > 0)
                    {
                        aF.Add(e.R1, e.R2, E);
                    }
                    else
                    {
                        aF.Add(e.R1, E);
                    }
                }
                aF.Build();
                List<string> aDiag = [$"faulty={aF.FaultyContourCount}:" + string.Join(',', Enumerable.Range(1, aF.FaultyContourCount).Select(aF.FaultyContour))];
                aDiag.Add("statuses=" + string.Join(',', Enumerable.Range(1, aF.ContourCount).Select(ic => (int)aF.StripeStatus(ic))));
                aDiag.Add("computed=" + string.Join(',', Enumerable.Range(1, aF.ContourCount).Select(aF.NbComputedSurfaces)));
                aDiag.Add($"faultyvertices={aF.FaultyVertexCount} hasresult={aF.HasResult}");
                aStatus = Status(aF.IsDone, aF.ContourCount, aDiag);
            }
            if (!aMaker.IsDone)
            {
                return new Outcome(null, aStatus, null, []);
            }
            Shape aRes = aMaker.Shape();
            IndexedSet<Shape> aResFaces = Map(aRes, ShapeKind.Face);
            Dictionary<string, (bool, int[])> aHistory = [];
            for (int i = 1; i <= aFaces.Count; i++)
            {
                aHistory["F" + i] = (aMaker.IsDeleted(aFaces[i - 1]), [.. aMaker.Modified(aFaces[i - 1]).Select(x => (aResFaces.IndexOf(x) + 1))]);
            }
            for (int k = 1; k <= anEdges.Count; k++)
            {
                IReadOnlyList<Shape> aL = aMaker.Generated(anEdges[k - 1]);
                if (aL.Count > 0)
                {
                    aHistory["E" + k] = (false, [.. aL.Select(x => (aResFaces.IndexOf(x) + 1))]);
                }
            }
            IndexedSet<Shape> aSolids = Map(theInput, ShapeKind.Solid);
            for (int i = 1; i <= aSolids.Count; i++)
            {
                aHistory["So" + i] = (aMaker.IsDeleted(aSolids[i - 1]),
                                      [.. aMaker.Modified(aSolids[i - 1]).SelectMany(x => Map(x, ShapeKind.Face)).Select(x => (aResFaces.IndexOf(x) + 1))]);
            }
            return new Outcome(null, aStatus, aRes, aHistory);
        }
        catch (Exception e) when ((Refusal.IsFailure(e) || e is NullReferenceException or IndexOutOfRangeException))
        {
            return new Outcome(global::Kerf.Engine.Foundation.OcctTypeNames.Of(Refusal.Unwrapped(e).GetType()), "", null, []);
        }
    }

    /// <summary>
    /// Native reads the input's text without its coded continuities. The next cuts of OCC1077 run on the port's own fillets,
    /// and native OCCT was recorded on them before fillets coded their tangent edges (decision 1719). It can't be asked
    /// again, so it's given what it was given then: those lines are all that differs. The three kept were coded then too,
    /// between two fillets.
    /// </summary>
    private static N.TopoDS_Shape NativeAsRecorded(ShapeFixOracleRun theRun, in Shape theShape)
    {
        string aFile = Path.Combine(Path.GetTempPath(), $"fillet-{Guid.NewGuid():N}.brep");
        File.WriteAllText(aFile, System.Text.RegularExpressions.Regex.Replace(theRun.PortText(theShape), "(?m)^4 G1 (?!14 0 15 0|17 0 16 0|19 0 21 0)[^\n]*\n", ""));
        try
        {
            return ShapeFixOracleRun.NativeRead(aFile)!;
        }
        finally
        {
            File.Delete(aFile);
        }
    }

    internal void Compare(ShapeFixOracleRun theRun, Tally theTally, Case theCase, Shape theInput, bool theAsRecorded = false)
    {
        if (theRun.Read(theAsRecorded ? NativeAsRecorded(theRun, theInput) : BRepOffsetAPIMakeThickSolidOracleTests.Native(theRun, theInput)) is not (N.TopoDS_Shape aNIn, Shape aPIn))
        {
            return;
        }
        theTally.Runs++;
        string aWhat = theCase.Name;
        string aPInText = theRun.PortText(aPIn);
        Outcome aN = RunNative(theRun, theCase, aNIn);
        Outcome aP = RunPort(theCase, aPIn);
        if (theRun.PortText(aPIn) != aPInText)
        {
            theTally.Differences.Add($"{aWhat}: the port's input changed");
        }
        if (aP.Result is Shape aPR && !aPR.IsDefault && !aPR.TShape()!.IsFrozen)
        {
            theTally.Differences.Add($"{aWhat}: the port's result isn't frozen");
        }
        if (aN.Error is not null || aP.Error is not null)
        {
            if (aN.Error == aP.Error)
            {
                theTally.SameError++;
                theTally.Errors[aN.Error!] = theTally.Errors.GetValueOrDefault(aN.Error!) + 1;
            }
            else
            {
                theTally.Differences.Add($"{aWhat}: native {aN.Error ?? aN.Status}, port {aP.Error ?? aP.Status}");
            }
            return;
        }
        if (aN.Status != aP.Status)
        {
            theTally.Differences.Add($"{aWhat}: native {aN.Status} | port {aP.Status}");
            return;
        }
        if (aN.Result is null)
        {
            theTally.NotDone++;
            return;
        }
        theTally.Done++;
        List<string> d = Geometric(aN, aP);
        bool aNValid = new Analyzer(aN.Result.Value).IsValid();
        bool aPValid = new Analyzer(aP.Result!.Value).IsValid();
        if (d.Count == 0)
        {
            theTally.Equal++;
        }
        else if (!aNValid)
        {
            theTally.NativeInvalid++;
            theTally.Attributed.Add($"{aWhat}: native's result is invalid {ReconFaults(aN.Result.Value)}; {string.Join("; ", d.Take(3))}");
        }
        else if (!aPValid)
        {
            theTally.PortInvalid.Add($"{aWhat}: {ReconFaults(aP.Result.Value)}; {string.Join("; ", d.Take(Environment.GetEnvironmentVariable("OCCTNET_7N3_DETAIL") is null ? 3 : 100))}");
        }
        else
        {
            theTally.Differences.Add($"{aWhat}: {string.Join("; ", d.Take(4))}");
        }
    }

    private static double Volume(in Shape S)
    {
        Properties p = new();
        MassPropertiesBuilder.VolumeProperties(S, p);
        return p.Mass();
    }

    private static double Area(in Shape S)
    {
        Properties p = new();
        MassPropertiesBuilder.SurfaceProperties(S, p);
        return p.Mass();
    }

    private static bool Close(double a, double b, double theRel) =>
        Math.Abs(a - b) <= theRel * Math.Max(1.0, Math.Max(Math.Abs(a), Math.Abs(b)));

    // The faults BRepCheck finds, by sub-shape type.
    internal static string ReconFaults(in Shape S)
    {
        Analyzer an = new(S);
        SortedSet<string> aFaults = [];
        foreach (ShapeKind T in new[] { ShapeKind.Solid, ShapeKind.Shell, ShapeKind.Face, ShapeKind.Wire, ShapeKind.Edge, ShapeKind.Vertex })
        {
            for (Explorer exp = new(S, T); exp.More(); exp.Next())
            {
                if (an.Result(exp.Current()) is ResultCheck r)
                {
                    foreach (StatusCheck st in r.Status())
                    {
                        if (st != StatusCheck.NoError)
                        {
                            aFaults.Add(Kerf.Engine.Foundation.OcctTypeNames.Of(T).Replace("TopAbs_", "") + ":" + Kerf.Engine.Foundation.OcctTypeNames.Of(st).Replace("BRepCheck_", ""));
                        }
                    }
                }
            }
        }
        return "{" + string.Join(" ", aFaults) + "}";
    }

    // (surface type, area) of each face of a list, sorted
    private static List<(string Type, double Area)> Keys(in Shape theResult, int[] theFaces)
    {
        IndexedSet<Shape> M = Map(theResult, ShapeKind.Face);
        return [.. theFaces.Select(i => i > 0
                                       ? (Kerf.Engine.Foundation.OcctTypeNames.Of(new FaceSurfaceAdaptor(ShapeCasts.Face(M[i - 1])).GetType()).Replace("GeomAbs_", ""), Area(M[i - 1]))
                                       : ("out", 0.0))
                           .OrderBy(k => k.Item1, StringComparer.Ordinal).ThenBy(k => k.Item2)];
    }

    private static bool SameKeys(List<(string Type, double Area)> a, List<(string Type, double Area)> b) =>
        a.Count == b.Count && a.Zip(b).All(p => p.First.Type == p.Second.Type && Close(p.First.Area, p.Second.Area, 1.0e-5));

    private static string KeysText(List<(string Type, double Area)> k) =>
        "[" + string.Join(", ", k.Select(x => x.Type + " " + x.Area.ToString("G6", CultureInfo.InvariantCulture))) + "]";

    // What differs geometrically (empty: equal)
    internal static List<string> Geometric(Outcome theN, Outcome theP)
    {
        List<string> d = [];
        Shape aN = theN.Result!.Value, aP = theP.Result!.Value;
        double v1 = Volume(aN), v2 = Volume(aP), a1 = Area(aN), a2 = Area(aP);
        if (!Close(v1, v2, 1.0e-6))
        {
            d.Add($"volume {v1:G9} | {v2:G9}");
        }
        if (!Close(a1, a2, 1.0e-6))
        {
            d.Add($"area {a1:G9} | {a2:G9}");
        }
        foreach (ShapeKind T in new[] { ShapeKind.Solid, ShapeKind.Shell, ShapeKind.Face, ShapeKind.Edge, ShapeKind.Vertex })
        {
            int n1 = Map(aN, T).Count, n2 = Map(aP, T).Count;
            if (n1 != n2)
            {
                d.Add($"{Kerf.Engine.Foundation.OcctTypeNames.Of(T).Replace("TopAbs_", "")} {n1} | {n2}");
            }
        }
        bool ok1 = new Analyzer(aN).IsValid(), ok2 = new Analyzer(aP).IsValid();
        if (ok1 != ok2)
        {
            d.Add($"valid {ok1} | {ok2}");
        }
        Box b1 = new(), b2 = new();
        Bounds.AddOptimal(aN, ref b1, false, false);
        Bounds.AddOptimal(aP, ref b2, false, false);
        if (!b1.IsVoid && !b2.IsVoid)
        {
            b1.Get(out double x1, out double y1, out double z1, out double X1, out double Y1, out double Z1);
            b2.Get(out double x2, out double y2, out double z2, out double X2, out double Y2, out double Z2);
            double aDiag = Math.Sqrt(b1.SquareExtent());
            double[] e = [x1 - x2, y1 - y2, z1 - z2, X1 - X2, Y1 - Y2, Z1 - Z2];
            if (e.Any(x => Math.Abs(x) > 1.0e-4 * aDiag))
            {
                d.Add("box");
            }
        }
        foreach (string aKey in theN.History.Keys.Union(theP.History.Keys).Order(StringComparer.Ordinal))
        {
            (bool Deleted, int[] Faces) h1 = theN.History.GetValueOrDefault(aKey, (false, [])),
                                        h2 = theP.History.GetValueOrDefault(aKey, (false, []));
            List<(string, double)> k1 = Keys(aN, h1.Faces), k2 = Keys(aP, h2.Faces);
            if (h1.Deleted != h2.Deleted || !SameKeys(k1, k2))
            {
                d.Add($"history {aKey} {(h1.Deleted ? "deleted " : "")}{KeysText(k1)} | {(h2.Deleted ? "deleted " : "")}{KeysText(k2)}");
            }
        }
        return d;
    }

    internal void Report(Tally theTally, string theWhat, IReadOnlyDictionary<string, string> theKnown)
    {
        output.WriteLine($"{theWhat}: {theTally.Runs} runs: {theTally.Done} done on both sides, {theTally.NotDone} not done on both "
                         + $"(the same diagnostics), {theTally.SameError} the same exception");
        output.WriteLine($"  results: {theTally.Equal} geometrically native's (history as sets included), {theTally.NativeInvalid} "
                         + $"where native's is invalid (attributed), {theTally.PortInvalid.Count} where only the port's is invalid, "
                         + $"{theTally.Differences.Count} other differences");
        output.WriteLine($"  exceptions: {string.Join(", ", theTally.Errors.Select(p => $"{p.Key} {p.Value}"))}");
        foreach (string a in theTally.Attributed)
        {
            output.WriteLine("  native invalid: " + a);
        }
        foreach (string a in theTally.PortInvalid)
        {
            output.WriteLine("  port invalid: " + a);
        }
        foreach (string a in theTally.Differences)
        {
            output.WriteLine("  differs: " + a);
        }
        List<string> anUnknown = [.. theTally.PortInvalid.Concat(theTally.Differences)
                                             .Where(x => !theKnown.Keys.Any(k => x.StartsWith(k + " ", StringComparison.Ordinal)
                                                                                    || x.StartsWith(k + ":", StringComparison.Ordinal)))];
        foreach (string a in anUnknown)
        {
            output.WriteLine("  NOT ATTRIBUTED: " + a);
        }
        Assert.Empty(anUnknown);
    }

    // ---------------------------------------------------------------------------------------------------------------
    // The differences, each attributed (docs/decisions.md, unit 7N3)

    // keys: a case's name or the start of its names, before a space
    internal static readonly Dictionary<string, string> KnownPrimitiveDifferences = WithTheBoxsEnvelopes(new(StringComparer.Ordinal)
    {
        // unit 7N3 attributed 33 runs here to the seam band (a face with a seam cut by the fillet kept the band the
        // fillet removes); unit 7R3 fixed it (decision 1155). Left (decision 1156): a radius of 28.9 on the T's
        // junction (cylinders of radius 3 and 2): the end circle of the small cylinder has 11 points whose
        // transitions do not alternate, and native keeps two pieces of zero area of that cylinder; the reconstruction
        // keeps the band round the seam the rim crosses. Not worth a rule.
        ["cylinder T e2 too large"] = "reconstruction (7R3): a radius ten times the cylinder's, transitions that do not alternate on the end circle",
    });

    // Unit 15AK: a fillet of evolving radius is the envelope of its balls, whose sections are circles square to the path of
    // the ball's centre; native's is the sweep of circles of the radius in the planes square to the edge. They touch the
    // faces along the same lines and differ between them, so on the box, where the two had agreed since the ball's sections
    // between planes are OCCT's (decision 2216), each edge's two evolving fillets now remove a little less than native's
    // (19.069 for 19.078 on the first). FilletBlendTests checks the envelope on a box's edge; BRepFilletAPITests the volume.
    private const string Envelope = "the evolving fillet is the envelope of its balls (unit 15AK), native's the sweep of circles in "
                                    + "the planes square to the edge";

    private static Dictionary<string, string> WithTheBoxsEnvelopes(Dictionary<string, string> theKnown)
    {
        for (int k = 1; k <= 12; k++)
        {
            theKnown[$"box 10x20x30 e{k} r1.122-2.244"] = Envelope;
            theKnown[$"box 10x20x30 e{k} pairs"] = Envelope;
        }
        return theKnown;
    }

    internal static readonly Dictionary<string, string> KnownDataOccDifferences = new(StringComparer.Ordinal)
    {
    };

    internal static readonly Dictionary<string, string> KnownGTestDifferences = new(StringComparer.Ordinal)
    {
        // OCC1077's third cut and OCC426: the seam band, fixed by unit 7R3 (decision 1155)
        ["OCC426 all edges r1"] = "the walked fillets on the rolling ball (decisions 2156, 2158, 2162), native's off it: the faces the edges "
                                  + "between the rings generate end elsewhere, as their areas show (12.58 for native's 12.5847); the test checks the ball",
        // 5 to 15 over three tenths of each of two edges of a box of 100, and back: a steep law, so the envelope removes 1.7%
        // less than native's circles (8506 for 8656), and the constant fillets between end against it elsewhere
        ["OCC570"] = Envelope,
    };

    internal static readonly string[] KnownMaxFilletDifferences = [];
}
