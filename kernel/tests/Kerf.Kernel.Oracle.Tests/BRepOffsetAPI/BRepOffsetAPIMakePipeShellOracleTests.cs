// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Curves;
using Kerf.Engine.Construction.Filling;
using Kerf.Engine.Exchange.Brep;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using System.Diagnostics;
using Kerf.Kernel.TestHarness;
using Xunit.Abstractions;
using static Kerf.Topology.ShapeType;

namespace Kerf.Kernel.Oracle.Tests;

/// <summary>
/// BRepOffsetAPI_MakePipeShell (and through it BRepFill_PipeShell, BRepFill_Sweep, BRepFill_TrimShellCorner and the
/// laws of unit 5S1) against native OCCT, unit 5S2.
/// </summary>
/// <remarks>
/// <para>Inputs built by the port and written to one BRep file that both sides read (the port's copy frozen, as a
/// caller's): random spines (polylines with corners, G1 chains of lines and tangent arcs, interpolated B-splines,
/// closed circles and polygons, helix-like B-splines), profiles in the plane normal to the spine at its start (circles,
/// ellipses, polygons, closed B-splines, open polylines and arcs), sometimes off the spine or tilted (with contact and
/// correction), several sections at the spine's vertices or along it, punctual sections (a vertex at an end).</para>
/// <para>Every trihedron mode: corrected Frenet (by default and through <c>SetMode(false)</c>), Frenet, discrete,
/// fixed, constant binormal, Darboux on a support (box faces, a cylinder's lateral face), an auxiliary spine
/// (curvilinear equivalence or plane, without contact, with contact, with contact on border); every transition
/// (transformed, right corner, round corner); shells and solids. Compared: exceptions, IsReady, GetStatus, IsDone,
/// ErrorOnSurface (bits), the result, FirstShape and LastShape as BRep text (the Free column masked, then
/// canonically), MakeSolid, Generated for every edge, vertex and wire of the profiles and the spine (as indices in the
/// result), Simulate's sections; the inputs left unchanged.</para>
/// </remarks>
public sealed class BRepOffsetAPIMakePipeShellOracleTests(ITestOutputHelper output) : IDisposable
{
    private readonly string myDirectory = Directory.CreateTempSubdirectory("occtnet-pipeshell-").FullName;
    private int myFileNumber;
    private readonly List<string> myDifferences = [];
    private int myCases, myBuilt, myNotDone, myExceptions, myIdentical, myFreeMasked, myCanonical, mySolids,
                myHistory, myHistoryOrder, mySimulated, myBoundsIdentical;

    public void Dispose()
    {
        try
        {
            Directory.Delete(myDirectory, true);
        }
        catch (IOException)
        {
        }
    }

    private string NewFile() => Path.Combine(myDirectory, $"s{myFileNumber++}.brep");

    private string NativeText(N.TopoDS_Shape theShape)
    {
        string aFile = NewFile();
        Assert.True(N.BRepTools.Write(theShape, aFile, true, false, N.TopTools_FormatVersion.TopTools_FormatVersion_VERSION_3));
        string aText = File.ReadAllText(aFile);
        File.Delete(aFile);
        return aText;
    }

    private string PortText(in Shape theShape)
    {
        string aFile = NewFile();
        Assert.True(BrepTools.Write(theShape, aFile, true, false, FormatVersion.FormatVersion_VERSION_3));
        string aText = File.ReadAllText(aFile);
        File.Delete(aFile);
        // a known item's outcome pins every result of the port's written here (decision 5006)
        Tape.Outcome("a shape's BRep text", () => Tape.Digest(aText));
        return aText;
    }

    /// <summary>
    /// A sweep's history as a known item's outcome (<see cref="Tape.Outcome"/>, decision 5006): its first and last shapes
    /// (as digests of their BRep text), and what each sub-shape of each input generated, as indices in the result's map of
    /// sub-shapes (0 for a shape not in it).
    /// </summary>
    internal static string PortHistory(MakePipeShell theP, Shape theResult, IEnumerable<Shape> theInputs)
    {
        static string Digest(Shape theShape) => theShape.IsNull ? "null" : Tape.Digest(BRepTextComparison.Write(theShape));
        IndexedSet<Shape> aResMap = new(global::Kerf.Engine.Topology.ShapeHasher.Instance);
        global::Kerf.Engine.Topology.Exploration.MapShapes(theResult, aResMap);
        var aText = new System.Text.StringBuilder($"FirstShape {Digest(theP.FirstShape())}, LastShape {Digest(theP.LastShape())}; Generated");
        int k = 0;
        foreach (Shape anInput in theInputs)
        {
            IndexedSet<Shape> anInMap = new(global::Kerf.Engine.Topology.ShapeHasher.Instance);
            global::Kerf.Engine.Topology.Exploration.MapShapes(anInput, anInMap);
            for (int i = 0; i < anInMap.Count; i++)
            {
                aText.Append(System.Globalization.CultureInfo.InvariantCulture,
                             $" {k}.{i + 1}:{string.Join(",", theP.Generated(anInMap[i]).Select(s => aResMap.IndexOf(s) + 1))}");
            }
            k++;
        }
        return aText.ToString();
    }

    // Writes the port's shapes in one compound and reads it on both sides (the port's frozen); the children in order
    private (N.TopoDS_Shape[] N, Shape[] P) Both(params Shape[] theShapes)
    {
        BrepBuilder aB = new();
        Compound aComp = new();
        aB.MakeCompound(ref aComp);
        foreach (Shape aS in theShapes)
        {
            aB.Add(aComp, aS);
        }
        string aFile = NewFile();
        Assert.True(BrepTools.Write(aComp, aFile, true, false, FormatVersion.FormatVersion_VERSION_3));
        var aNShape = new N.TopoDS_Shape();
        using (var aBuilder = new N.BRep_Builder())
        {
            Assert.True(N.BRepTools.Read(aNShape, aFile, aBuilder));
        }
        Assert.True(BrepTools.Read(out Shape aPShape, aFile));
        File.Delete(aFile);
        aPShape.TShape()!.FreezeGraph();
        var aN = new List<N.TopoDS_Shape>();
        for (var anIt = new N.TopoDS_Iterator(aNShape); anIt.More(); anIt.Next())
        {
            aN.Add(anIt.Value());
        }
        GC.KeepAlive(aNShape); // native TopoDS_Iterator holds no reference to the shape it iterates (decision 1109)
        var aP = new List<Shape>();
        for (global::Kerf.Engine.Topology.Iterator anIt = new(aPShape); anIt.More(); anIt.Next())
        {
            aP.Add(anIt.Value());
        }
        return ([.. aN], [.. aP]);
    }

    // ---- inputs ----

    private enum Mode { Default, CorrectedFrenet, Frenet, Discrete, Fixed, BiNormal, Auxiliary, Darboux }

    private sealed record Section(Shape Profile, int SpineVertex, bool WithContact, bool WithCorrection);

    private sealed class Case
    {
        public required string Name;
        public required Wire Spine;
        public required List<Section> Sections;
        public Mode Mode;
        public Frame3D Axe = new();
        public Direction3D BiNormal = new();
        public Shape Aux = new(); // auxiliary spine, or Darboux support
        public bool Curvilinear;
        public TypeOfContact Contact;
        public global::Kerf.Construction.TransitionMode Transition;
        public bool Solid;
        public int Simulate;
    }

    private static Wire Wire(params Edge[] theEdges)
    {
        MakeWire aMW = new();
        foreach (Edge anE in theEdges)
        {
            aMW.Add(anE);
        }
        return aMW.Wire();
    }

    private static Wire Polyline(bool theClosed, params Point3D[] thePoints)
    {
        MakePolygon aP = new();
        foreach (Point3D aQ in thePoints)
        {
            aP.Add(aQ);
        }
        if (theClosed)
        {
            aP.Close();
        }
        return aP.Wire();
    }

    // A random spine and its kind
    private static (Wire Wire, string Kind) RandomSpine(Oracle theOracle, int theKind)
    {
        switch (theKind)
        {
            case 0:
            {
                // a polyline with corners
                int aNb = theOracle.Int(1, 4);
                var aPoints = new List<Point3D> { new(0, 0, 0) };
                Vector3D aDir = new(0, 0, 1);
                for (int i = 0; i < aNb; i++)
                {
                    Vector3D aTurn = new(theOracle.Real(-0.8, 0.8), theOracle.Real(-0.8, 0.8), theOracle.Real(-0.3, 0.3));
                    aDir = (aDir + aTurn).Normalized();
                    aPoints.Add(aPoints[^1].Translated(aDir * theOracle.Real(6, 15)));
                }
                return (Polyline(false, [.. aPoints]), "polyline");
            }
            case 1:
            {
                // a G1 chain: a line, then tangent arcs
                Point3D aP0 = new(0, 0, 0), aP1 = new(0, 0, theOracle.Real(5, 10));
                List<Edge> anEdges = [new MakeEdge(aP0, aP1).Edge()];
                Vector3D aTangent = new(0, 0, 1);
                int aNb = theOracle.Int(1, 2);
                for (int i = 0; i < aNb; i++)
                {
                    Point3D aNext = aP1.Translated(aTangent * theOracle.Real(4, 8)
                                                  + new Vector3D(theOracle.Real(-6, 6), theOracle.Real(-6, 6), 0));
                    TrimmedCurve3D anArc = new MakeArcOfCircle(aP1, aTangent, aNext).Value();
                    anEdges.Add(new MakeEdge(anArc).Edge());
                    anArc.D1(anArc.LastParameter, out _, out aTangent);
                    aTangent = aTangent.Normalized();
                    aP1 = aNext;
                }
                return (Wire([.. anEdges]), "g1chain");
            }
            case 2:
            {
                // an interpolated B-spline
                int aNb = theOracle.Int(3, 6);
                NCollection_HArray1<Point3D> aPoints = new(1, aNb);
                for (int i = 1; i <= aNb; i++)
                {
                    aPoints.SetValue(i, new Point3D(theOracle.Real(-4, 4), theOracle.Real(-4, 4), 6.0 * (i - 1)));
                }
                ApiInterpolate anInt = new(aPoints, false, 1e-7);
                anInt.Perform();
                return (Wire(new MakeEdge(anInt.Curve()).Edge()), "bspline");
            }
            case 3:
            {
                // a closed circle in the plane XZ (the profile at (r, 0, 0) normal to it)
                double aR = theOracle.Real(8, 15);
                Circle3D aCirc = new(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), aR);
                return (Wire(new MakeEdge(aCirc).Edge()), "circle");
            }
            case 4:
            {
                // a closed polygon
                double aS = theOracle.Real(8, 15);
                return (Polyline(true, new Point3D(0, 0, 0), new Point3D(0, 0, aS), new Point3D(aS, 0, aS), new Point3D(aS, 0, 0)), "square");
            }
            default:
            {
                // a helix-like B-spline
                int aNb = theOracle.Int(8, 12);
                double aR = theOracle.Real(3, 6), aPitch = theOracle.Real(4, 8);
                NCollection_HArray1<Point3D> aPoints = new(1, aNb);
                for (int i = 1; i <= aNb; i++)
                {
                    double t = 0.5 * Math.PI * (i - 1);
                    aPoints.SetValue(i, new Point3D(aR * Math.Sin(t), aR * (1 - Math.Cos(t)), aPitch * t / (2 * Math.PI)));
                }
                ApiInterpolate anInt = new(aPoints, false, 1e-7);
                anInt.Perform();
                return (Wire(new MakeEdge(anInt.Curve()).Edge()), "helix");
            }
        }
    }

    // The frame normal to the spine at its start
    private static Frame3D StartFrame(in Wire theSpine)
    {
        WireCurveAdaptor aC = new(theSpine);
        aC.D1(aC.FirstParameter(), out Point3D aP, out Vector3D aV);
        return new Frame3D(aP, new Direction3D(aV));
    }

    private static Point3D OnPlane(in Frame3D theAx, double theU, double theV)
        => theAx.Location.Translated(new Vector3D(theAx.XDirection) * theU + new Vector3D(theAx.YDirection) * theV);

    // A random profile in the plane theAx, its kind
    private static (Shape Shape, string Kind) RandomProfile(Oracle theOracle, in Frame3D theAx, double theSize, bool theClosedOnly)
    {
        int aKind = theOracle.Int(0, theClosedOnly ? 4 : 6);
        switch (aKind)
        {
            case 0:
                return (Wire(new MakeEdge(new Circle3D(theAx, theSize)).Edge()), "circle");
            case 1:
            {
                double aMajor = theSize * theOracle.Real(1.0, 1.6);
                return (Wire(new MakeEdge(new Ellipse3D(theAx, aMajor, theSize * theOracle.Real(0.4, 0.99))).Edge()), "ellipse");
            }
            case 2:
            {
                double aW = theSize * theOracle.Real(0.6, 1.4), aH = theSize * theOracle.Real(0.6, 1.4);
                return (Polyline(true, OnPlane(theAx, -aW, -aH), OnPlane(theAx, aW, -aH), OnPlane(theAx, aW, aH), OnPlane(theAx, -aW, aH)), "rectangle");
            }
            case 3:
            {
                int aNb = theOracle.Int(3, 6);
                var aPoints = new Point3D[aNb];
                for (int i = 0; i < aNb; i++)
                {
                    double anAngle = 2.0 * Math.PI * (i + 0.2 * theOracle.Real(-1, 1)) / aNb;
                    double r = theSize * theOracle.Real(0.7, 1.3);
                    aPoints[i] = OnPlane(theAx, r * Math.Cos(anAngle), r * Math.Sin(anAngle));
                }
                return (Polyline(true, aPoints), "polygon");
            }
            case 4:
            {
                int aNb = theOracle.Int(4, 6);
                NCollection_HArray1<Point3D> aPoints = new(1, aNb);
                for (int i = 1; i <= aNb; i++)
                {
                    double anAngle = 2.0 * Math.PI * (i - 1) / aNb;
                    double r = theSize * theOracle.Real(0.7, 1.3);
                    aPoints.SetValue(i, OnPlane(theAx, r * Math.Cos(anAngle), r * Math.Sin(anAngle)));
                }
                ApiInterpolate anInt = new(aPoints, true, 1e-7);
                anInt.Perform();
                return (Wire(new MakeEdge(anInt.Curve()).Edge()), "periodic bspline");
            }
            case 5:
                return (Polyline(false, OnPlane(theAx, -theSize, 0), OnPlane(theAx, 0, theSize * theOracle.Real(0.2, 1)),
                                 OnPlane(theAx, theSize, 0)), "open polyline");
            default:
                return (Wire(new MakeEdge(new MakeArcOfCircle(OnPlane(theAx, -theSize, 0), OnPlane(theAx, 0, theSize * 0.6),
                                                                                OnPlane(theAx, theSize, 0)).Value()).Edge()), "open arc");
        }
    }

    // ---- the comparison ----

    private static N.gp_Pnt ToN(in Point3D theP) => Oracle.ToNative(theP);

    // A direction as native receives it: gp_Dir(x, y, z) normalises the coordinates again
    private static Direction3D Renormalised(in Direction3D theD) => new(theD.X, theD.Y, theD.Z);

    private static N.gp_Dir ToN(in Direction3D theD) => Oracle.ToNative(theD);

    // A result that isn't native's (decision 11801's sweeps through several sections blend by length, native's by the
    // path's parameter, so the two differ wherever the path isn't parametrised by length: decision 5006) is checked
    // against its own inputs instead, which native's recording can't do: valid, and through each of its sections. The
    // figures are written down with the difference, exactly, so any change in them shows; a section the result misses by
    // more than the sweep's tolerance, or an invalid result, is a difference of its own
    private void ThroughItsSections(string theWhat, in Shape theResult, Case theCase)
    {
        bool isValid = new global::Kerf.Engine.Healing.Checks.Analyzer(theResult).IsValid();
        var aDistances = new List<double>();
        foreach (Section aS in theCase.Sections)
        {
            if (aS.WithContact || aS.WithCorrection)
            {
                aDistances.Add(double.PositiveInfinity); // the sweep moves it onto the spine, or turns it square to it
                continue;
            }
            var aD = new global::Kerf.Engine.Measurement.Distance.DistanceShapeShape();
            aD.LoadS1(aS.Profile);
            aD.LoadS2(theResult);
            aDistances.Add(aD.Perform() ? aD.Value() : double.NaN);
        }
        string aFigures = string.Join(", ", aDistances.Select(d => double.IsPositiveInfinity(d) ? "(moved by contact or correction)"
                                                                   : d.ToString("R", System.Globalization.CultureInfo.InvariantCulture)));
        (double aFarthest, double aReach) = WithinReach(theResult, theCase);
        myDifferences.Add(string.Create(System.Globalization.CultureInfo.InvariantCulture,
                                        $"{theWhat}: the port's own result, checked against its inputs: valid {isValid}, its sections {aFigures} from it, "
                                        + $"its farthest point {aFarthest:R} from the spine, within the sections' reach {aReach:R}"));
        if (!isValid || aDistances.Any(d => !double.IsPositiveInfinity(d) && !(d <= SweepTolerance)) || !(aFarthest <= aReach))
        {
            myDifferences.Add($"{theWhat}: the port's result fails its own check: valid {isValid}, its sections {aFigures} from it, "
                              + $"past the sweep's tolerance of {SweepTolerance:G3}, or its farthest point {aFarthest:G6} from the spine, past "
                              + $"the sections' reach {aReach:G6}");
        }
    }

    /// <summary>
    /// A bound from the inputs alone on how far a sweep through sections reaches from its spine (review 2 of
    /// fix/windows-drift, S1). In the sweep's moving frame a section between two placed ones is a blend of their points,
    /// so it reaches no further from the spine than the farther of them; contact moves a section towards the spine by at
    /// most its distance from it, and correction turns it about its place on the spine; a right corner's mitre reaches
    /// out by the secant of half the corner's turn. So every point of the result lies within each section's spread about
    /// its centre plus twice the centre's distance from the spine, the largest of them, times that secant, and the
    /// sweep's tolerance. Returns the result's farthest sampled point from the spine (its vertices and nine points along
    /// each edge), and the bound. It holds whatever the sections are moved by, but it is coarse: a sweep wrong between
    /// its sections, but within that tube, passes it.
    /// </summary>
    private static (double Farthest, double Reach) WithinReach(in Shape theResult, Case theCase)
    {
        Shape aSpine = theCase.Spine;
        double ToSpine(Point3D theP)
        {
            var aD = new global::Kerf.Engine.Measurement.Distance.DistanceShapeShape();
            aD.LoadS1(new MakeVertex(theP).Vertex());
            aD.LoadS2(aSpine);
            return aD.Perform() ? aD.Value() : double.PositiveInfinity;
        }
        double aReach = 0;
        foreach (Section aS in theCase.Sections)
        {
            List<Point3D> aPoints = Samples(aS.Profile);
            var aCentre = new Point3D(aPoints.Average(q => q.X), aPoints.Average(q => q.Y), aPoints.Average(q => q.Z));
            aReach = Math.Max(aReach, aPoints.Max(q => q.DistanceTo(aCentre)) + 2 * ToSpine(aCentre));
        }
        // the largest turn at a vertex where two of the spine's edges meet, capped short of a reversal
        double aTurn = 0;
        var anEdges = new List<Edge>();
        for (var anExp = new global::Kerf.Engine.Topology.Explorer(aSpine, ShapeType.Edge); anExp.More(); anExp.Next())
        {
            anEdges.Add(global::Kerf.Engine.Topology.ShapeCasts.Edge(anExp.Current()));
        }
        for (int i = 0; i < anEdges.Count; i++)
        {
            for (int j = 0; j < anEdges.Count; j++)
            {
                if (i == j)
                {
                    continue;
                }
                var aA = new EdgeCurveAdaptor(anEdges[i]);
                var aB = new EdgeCurveAdaptor(anEdges[j]);
                aA.D1(aA.LastParameter(), out Point3D aAEnd, out Vector3D aAOut);
                aB.D1(aB.FirstParameter(), out Point3D aBStart, out Vector3D aBIn);
                if (aAEnd.DistanceTo(aBStart) <= 1e-6 && aAOut.Magnitude > 1e-12 && aBIn.Magnitude > 1e-12)
                {
                    aTurn = Math.Max(aTurn, aAOut.AngleTo(aBIn));
                }
            }
        }
        double aSecant = 1 / Math.Cos(Math.Min(aTurn, 170 * Math.PI / 180) / 2);
        return (Samples(theResult).Max(ToSpine), aReach * aSecant + SweepTolerance);
    }

    // A shape's vertices, and nine points along each edge that isn't degenerate
    private static List<Point3D> Samples(in Shape theShape)
    {
        var aPoints = new List<Point3D>();
        for (var anExp = new global::Kerf.Engine.Topology.Explorer(theShape, ShapeType.Vertex); anExp.More(); anExp.Next())
        {
            aPoints.Add(Tool.Pnt(global::Kerf.Engine.Topology.ShapeCasts.Vertex(anExp.Current())));
        }
        for (var anExp = new global::Kerf.Engine.Topology.Explorer(theShape, ShapeType.Edge); anExp.More(); anExp.Next())
        {
            Edge anEdge = global::Kerf.Engine.Topology.ShapeCasts.Edge(anExp.Current());
            if (Tool.Degenerated(anEdge))
            {
                continue;
            }
            var aC = new EdgeCurveAdaptor(anEdge);
            for (int k = 1; k <= 9; k++)
            {
                aPoints.Add(aC.Value(aC.FirstParameter() + (aC.LastParameter() - aC.FirstParameter()) * k / 10));
            }
        }
        return aPoints;
    }

    // MakePipeShell's default 3D tolerance, which a section must be within of the shell made through it
    private const double SweepTolerance = 1e-4;

    private void Run(Case theCase, bool theRerun = false)
    {
        myCases++;
        // Native's GeomFill_GuideTrihedronAC::D2 is wrong (OCCT #1681, decision 1776), so a sweep along a guide can differ
        // from what's recorded. Its results are read in the same order to keep the replay in step, and not compared where
        // they differ; GeomFill_SweepNativeTests and BRepOffsetAPI's unit tests hold what a guide should give.
        myIsGuided = theCase.Mode == Mode.Auxiliary;
        myGuidedDiffers = false;
        // the inputs: spine, auxiliary shape, profiles
        List<Shape> anInputs = [theCase.Spine, theCase.Aux.IsNull ? theCase.Spine : theCase.Aux];
        anInputs.AddRange(theCase.Sections.Select(s => s.Profile));
        (N.TopoDS_Shape[] aNIn, Shape[] aPIn) = Both([.. anInputs]);
        string[] anInputTexts = [.. aPIn.Select(s => PortText(s))];
        N.TopoDS_Wire aNSpine = N.TopoDS.Wire(aNIn[0]);
        Wire aPSpine = global::Kerf.Engine.Topology.ShapeCasts.Wire(aPIn[0]);

        string aWhat = theCase.Name;
        var aWatch = Stopwatch.StartNew();
        string? aNError = null, aPError = null;
        using var aN = new N.BRepOffsetAPI_MakePipeShell(aNSpine);
        MakePipeShell? aP = null;
        bool aNSolid = false, aPSolid = false;

        // native
        try
        {
            switch (theCase.Mode)
            {
                case Mode.CorrectedFrenet: aN.SetMode(false); break;
                case Mode.Frenet: aN.SetMode(true); break;
                case Mode.Discrete: aN.SetDiscreteMode(); break;
                case Mode.Fixed: aN.SetMode(new N.gp_Ax2(ToN(theCase.Axe.Location), ToN(theCase.Axe.Direction), ToN(theCase.Axe.XDirection))); break;
                case Mode.BiNormal: aN.SetMode(ToN(theCase.BiNormal)); break;
                case Mode.Auxiliary: aN.SetMode(N.TopoDS.Wire(aNIn[1]), theCase.Curvilinear, (N.BRepFill_TypeOfContact)(int)theCase.Contact); break;
                case Mode.Darboux: aN.SetMode(aNIn[1]); break;
            }
            aN.SetTransitionMode((N.BRepBuilderAPI_TransitionMode)(int)theCase.Transition);
            for (int i = 0; i < theCase.Sections.Count; i++)
            {
                Section aS = theCase.Sections[i];
                if (aS.SpineVertex >= 0)
                {
                    aN.Add(aNIn[2 + i], NativeVertex(aNSpine, aS.SpineVertex), aS.WithContact, aS.WithCorrection);
                }
                else
                {
                    aN.Add(aNIn[2 + i], aS.WithContact, aS.WithCorrection);
                }
            }
            aN.Build();
            if (aN.IsDone() && theCase.Solid)
            {
                aNSolid = aN.MakeSolid();
            }
        }
        catch (N.OcctException e)
        {
            aNError = e.OcctType;
        }

        double aNTime = aWatch.Elapsed.TotalSeconds;
        aWatch.Restart();
        // the port
        try
        {
            aP = new MakePipeShell(aPSpine);
            switch (theCase.Mode)
            {
                case Mode.CorrectedFrenet: aP.SetMode(false); break;
                case Mode.Frenet: aP.SetMode(true); break;
                case Mode.Discrete: aP.SetDiscreteMode(); break;
                // built as native builds them from the coordinates (gp_Ax2(P, N, Vx) and gp_Dir(x, y, z) normalise again)
                case Mode.Fixed: aP.SetMode(new Frame3D(theCase.Axe.Location, Renormalised(theCase.Axe.Direction), Renormalised(theCase.Axe.XDirection))); break;
                case Mode.BiNormal: aP.SetMode(Renormalised(theCase.BiNormal)); break;
                case Mode.Auxiliary: aP.SetMode(global::Kerf.Engine.Topology.ShapeCasts.Wire(aPIn[1]), theCase.Curvilinear, theCase.Contact); break;
                case Mode.Darboux: aP.SetMode(aPIn[1]); break;
            }
            aP.SetTransitionMode(theCase.Transition);
            for (int i = 0; i < theCase.Sections.Count; i++)
            {
                Section aS = theCase.Sections[i];
                if (aS.SpineVertex >= 0)
                {
                    aP.Add(aPIn[2 + i], PortVertex(aPSpine, aS.SpineVertex), aS.WithContact, aS.WithCorrection);
                }
                else
                {
                    aP.Add(aPIn[2 + i], aS.WithContact, aS.WithCorrection);
                }
            }
            aP.Build();
            if (aP.IsDone && theCase.Solid)
            {
                aPSolid = aP.MakeSolid();
            }
        }
        catch (Exception f) when (Refusal.IsFailure(f))
        {
            aPError = global::Kerf.Engine.Foundation.OcctTypeNames.Of(Refusal.Unwrapped(f).GetType());
            if (f is ImmutableObjectException)
            {
                aPError += " " + string.Join(" / ", (f.StackTrace ?? "").Split('\n').Take(4).Select(l => l.Trim()));
            }
        }
        catch (Exception e)
        {
            myDifferences.Add($"{aWhat}: native {aNError ?? "no exception"}, the port throws {Kerf.Engine.Foundation.OcctTypeNames.Of(Refusal.Unwrapped(e).GetType())} {e.StackTrace?.Split('\n')[0]}");
            return;
        }

        double aPTime = aWatch.Elapsed.TotalSeconds;
        if (aNTime + aPTime > 5)
        {
            output.WriteLine($"  slow: {aWhat}: native {aNTime:F1} s, port {aPTime:F1} s");
        }
        for (int i = 0; i < aPIn.Length; i++)
        {
            if (PortText(aPIn[i]) != anInputTexts[i])
            {
                myDifferences.Add($"{aWhat}: input {i} changed");
            }
        }

        if (aNError is not null || aPError is not null)
        {
            // Native reads uninitialised memory on a few cases and then crashes only now and then (case 220 once in a
            // Release gate on 1 November 2026, never before): run such a case again once, and keep the difference only
            // if native crashes again
            if (aNError == "OSD_Exception_ACCESS_VIOLATION" && aPError is null && !theRerun)
            {
                output.WriteLine($"  rerun: {aWhat}: {aNError} natively, no exception in the port");
                myCases--;
                Run(theCase, true);
                return;
            }
            if (aNError == "OSD_Exception_ACCESS_VIOLATION" && aPError is "Standard_NullObject" or "NullReferenceException")
            {
                myExceptions++; // a null handle natively (decision 930)
            }
            else if (aNError is null || aPError is null || !aNError.StartsWith(aPError, StringComparison.Ordinal))
            {
                myDifferences.Add($"{aWhat}: {aNError ?? "no exception"} natively, {aPError ?? "no exception"} in the port");
            }
            else
            {
                myExceptions++;
            }
            return;
        }

        if ((int)aN.GetStatus() != (int)aP!.GetStatus() || aN.IsDone() != aP.IsDone || aN.IsReady() != aP.IsReady)
        {
            myDifferences.Add($"{aWhat}: status native {aN.GetStatus()}/{aN.IsDone()}, port {aP.GetStatus()}/{aP.IsDone}");
            return;
        }
        if (!aN.IsDone())
        {
            myNotDone++;
            return;
        }
        myBuilt++;
        double aNErrorOnSurface = aN.ErrorOnSurface();
        if (BitConverter.DoubleToInt64Bits(aNErrorOnSurface) != BitConverter.DoubleToInt64Bits(aP.ErrorOnSurface()))
        {
            if (myIsGuided)
            {
                myGuidedDiffers = true;
            }
            else
            {
                myDifferences.Add($"{aWhat}: ErrorOnSurface native {aNErrorOnSurface:R}, port {aP.ErrorOnSurface():R}");
            }
        }
        if (aNSolid != aPSolid)
        {
            myDifferences.Add($"{aWhat}: MakeSolid native {aNSolid}, port {aPSolid}");
            return;
        }
        mySolids += aPSolid ? 1 : 0;

        N.TopoDS_Shape aNRes = aN.Shape();
        Shape aPRes = aP.Shape();
        // a known item's outcome pins the port's history, which the comparison below doesn't reach where the results
        // differ (decision 5006)
        Tape.Outcome("its history", () => PortHistory(aP, aPRes, aPIn.Where((_, k) => k != 1)));
        if (!CompareShapes(aWhat + " result", aNRes, aPRes, true))
        {
            ThroughItsSections(aWhat, aPRes, theCase);
            return;
        }
        bool aBounds = CompareShapes(aWhat + " FirstShape", aN.FirstShape(), aP.FirstShape(), false)
                       & CompareShapes(aWhat + " LastShape", aN.LastShape(), aP.LastShape(), false);
        myBoundsIdentical += aBounds ? 1 : 0;

        // Generated, as indices in the result
        var aNResMap = new N.TopTools_IndexedMapOfShape();
        N.TopExp.MapShapes(aNRes, aNResMap);
        IndexedSet<Shape> aPResMap = new(global::Kerf.Engine.Topology.ShapeHasher.Instance);
        global::Kerf.Engine.Topology.Exploration.MapShapes(aPRes, aPResMap);
        var aNH = new List<string>();
        var aPH = new List<string>();
        for (int k = 0; k < aPIn.Length; k++)
        {
            if (k == 1)
            {
                continue; // the auxiliary spine or the support
            }
            var aNInMap = new N.TopTools_IndexedMapOfShape();
            N.TopExp.MapShapes(aNIn[k], aNInMap);
            IndexedSet<Shape> aPInMap = new(global::Kerf.Engine.Topology.ShapeHasher.Instance);
            global::Kerf.Engine.Topology.Exploration.MapShapes(aPIn[k], aPInMap);
            for (int i = 1; i <= aNInMap.Extent(); i++)
            {
                aNH.Add($"{k}.{i}:" + string.Join(",", aN.Generated(aNInMap.FindKey(i)).Select(s => aNResMap.FindIndex(s))));
                aPH.Add($"{k}.{i}:" + string.Join(",", aP.Generated(aPInMap[i - 1]).Select(s => (aPResMap.IndexOf(s) + 1))));
            }
        }
        static string Sorted(string theEntry)
        {
            string[] aParts = theEntry.Split(':');
            return aParts[0] + ":" + string.Join(",", aParts[1].Split(',', StringSplitOptions.RemoveEmptyEntries).Select(int.Parse).Order());
        }
        if (aNH.SequenceEqual(aPH))
        {
            myHistory++;
        }
        else if (aNH.Select(Sorted).SequenceEqual(aPH.Select(Sorted)))
        {
            myHistory++;
            myHistoryOrder++;
        }
        else if (!myGuidedDiffers)
        {
            int aFirst = Enumerable.Range(0, Math.Min(aNH.Count, aPH.Count)).FirstOrDefault(i => aNH[i] != aPH[i]);
            myDifferences.Add($"{aWhat}: Generated differ, first at {aFirst}: native {aNH.ElementAtOrDefault(aFirst)}, port {aPH.ElementAtOrDefault(aFirst)}");
        }

        // Simulate, on new makers
        if (theCase.Simulate > 0)
        {
            using var aNSim = new N.BRepOffsetAPI_MakePipeShell(aNSpine);
            var aPSim = new MakePipeShell(aPSpine);
            if (theCase.Mode == Mode.Frenet)
            {
                aNSim.SetMode(true);
                aPSim.SetMode(true);
            }
            aNSim.Add(aNIn[2]);
            aPSim.Add(aPIn[2]);
            using var aNList = new N.TopTools_ListOfShape();
            aNSim.Simulate(theCase.Simulate, aNList);
            NCollection_List<Shape> aPList = new();
            aPSim.Simulate(theCase.Simulate, aPList);
            N.TopoDS_Shape[] aNSecs = [.. aNList];
            List<Shape> aPSecs = [];
            for (NCollection_List<Shape>.Iterator anIt = new(aPList); anIt.More(); anIt.Next())
            {
                aPSecs.Add(anIt.Value());
            }
            bool isSame = aNSecs.Length == aPSecs.Count;
            for (int i = 0; isSame && i < aNSecs.Length; i++)
            {
                isSame = CompareShapes($"{aWhat} Simulate {i}", aNSecs[i], aPSecs[i], false);
            }
            if (aNSecs.Length != aPSecs.Count)
            {
                myDifferences.Add($"{aWhat}: Simulate gives {aNSecs.Length} sections natively, {aPSecs.Count} in the port");
            }
            mySimulated += isSame ? 1 : 0;
        }
    }

    private static N.TopoDS_Vertex NativeVertex(N.TopoDS_Wire theSpine, int theIndex)
    {
        var aMap = new N.TopTools_IndexedMapOfShape();
        N.TopExp.MapShapes(theSpine, N.TopAbs_ShapeEnum.TopAbs_VERTEX, aMap);
        return N.TopoDS.Vertex(aMap.FindKey(Math.Min(theIndex + 1, aMap.Extent())));
    }

    private static Vertex PortVertex(in Wire theSpine, int theIndex)
    {
        IndexedSet<Shape> aMap = new(global::Kerf.Engine.Topology.ShapeHasher.Instance);
        global::Kerf.Engine.Topology.Exploration.MapShapes(theSpine, ShapeType.Vertex, aMap);
        return global::Kerf.Engine.Topology.ShapeCasts.Vertex(aMap[Math.Min(theIndex + 1, aMap.Count) - 1]);
    }

    // Compares the shapes: BRep text, then with the Free column masked, then canonically. Counts the results' outcomes.
    private bool myIsGuided, myGuidedDiffers;

    private bool CompareShapes(string theWhat, N.TopoDS_Shape theN, in Shape theP, bool theCount)
    {
        if (theN.IsNull() || theP.IsNull)
        {
            if (theN.IsNull() != theP.IsNull)
            {
                myDifferences.Add($"{theWhat}: null natively {theN.IsNull()}, in the port {theP.IsNull}");
                return false;
            }
            return true;
        }
        string aNT = NativeText(theN), aPT = PortText(theP);
        BRepTextDiff aDiff = BRepTextComparison.Compare(aNT, aPT);
        if (myIsGuided && !aDiff.IsIdentical && !aDiff.IsIdenticalMaskingFree)
        {
            myGuidedDiffers = true;
            return true;
        }
        if (aDiff.IsIdentical)
        {
            myIdentical += theCount ? 1 : 0;
            return true;
        }
        if (aDiff.IsIdenticalMaskingFree)
        {
            myIdentical += theCount ? 1 : 0;
            myFreeMasked += theCount ? 1 : 0;
            return true;
        }
        // canonically, both read back from their texts (the text rounds coordinates to 15 digits)
        string aTextFile = NewFile();
        File.WriteAllText(aTextFile, aNT);
        Assert.True(BrepTools.Read(out Shape aNP, aTextFile));
        File.WriteAllText(aTextFile, aPT);
        Assert.True(BrepTools.Read(out Shape aPP, aTextFile));
        File.Delete(aTextFile);
        CanonicalComparison aCanon = CanonicalShapeComparer.Compare(aNP, aPP);
        if (aCanon.IsIdentical)
        {
            myCanonical += theCount ? 1 : 0;
            return true;
        }
        myDifferences.Add($"{theWhat}: {aDiff}; canonically {aCanon}");
        return false;
    }

    private void Report(string theWhat)
    {
        output.WriteLine($"{theWhat}: {myCases} cases; {myExceptions} same exception on both sides, {myNotDone} not done on "
                         + $"both sides, {myBuilt} built ({mySolids} solids): {myIdentical} identical BRep text "
                         + $"({myFreeMasked} with the Free column masked), {myCanonical} canonically identical; first and "
                         + $"last shapes identical {myBoundsIdentical}; Generated identical {myHistory} ({myHistoryOrder} "
                         + $"in another order); Simulate identical {mySimulated}; differences: {myDifferences.Count}");
        foreach (string aDiff in myDifferences.Take(40))
        {
            output.WriteLine("  " + aDiff);
        }
    }

    // ---- the cases ----

    private static global::Kerf.Construction.TransitionMode RandomTransition(Oracle theOracle) => (global::Kerf.Construction.TransitionMode)theOracle.Int(0, 2);

    [Fact]
    public void Every_mode_and_transition_on_random_spines()
    {
        var anOracle = new Oracle(output, 20261031);
        Mode[] aModes = [Mode.Default, Mode.CorrectedFrenet, Mode.Frenet, Mode.Discrete, Mode.Fixed, Mode.BiNormal];
        int aCase = 0;
        foreach (int aRound in Tape.Budget(7))
        {
            for (int aSpineKind = 0; aSpineKind < 6; aSpineKind++)
            {
                foreach (Mode aMode in aModes)
                {
                    (Wire aSpine, string aKind) = RandomSpine(anOracle, aSpineKind);
                    Frame3D aFrame = StartFrame(aSpine);
                    (Shape aProfile, string aProfKind) = RandomProfile(anOracle, aFrame, anOracle.Real(0.3, 1.5), false);
                    Case c = new()
                    {
                        Name = $"case {aCase++} {aKind} {aProfKind} {aMode}",
                        Spine = aSpine,
                        Sections = [new Section(aProfile, -1, false, anOracle.Int(0, 4) == 0)],
                        Mode = aMode,
                        Axe = aFrame,
                        BiNormal = new Direction3D(anOracle.Real(-1, 1), anOracle.Real(-1, 1), anOracle.Real(-0.2, 0.2) + 2),
                        Transition = RandomTransition(anOracle),
                        Solid = anOracle.Bool(),
                        Simulate = anOracle.Int(0, 3) == 0 ? anOracle.Int(2, 6) : 0,
                    };
                    c.Name += $" {c.Transition}{(c.Solid ? " solid" : "")}";
                    Run(c);
                }
            }
        }
        Report("modes");
        Assert.Empty(myDifferences);
    }

    [Fact]
    public void Transitions_at_sharp_corners()
    {
        var anOracle = new Oracle(output, 20261101);
        int aCase = 0;
        foreach (int i in Tape.Budget(40))
        {
            // two or three segments with corners of 20 to 120 degrees
            int aNb = anOracle.Int(2, 3);
            List<Point3D> aPoints = [new(0, 0, 0)];
            Vector3D aDir = new(0, 0, 1);
            for (int k = 0; k < aNb; k++)
            {
                aPoints.Add(aPoints[^1].Translated(aDir * anOracle.Real(8, 14)));
                double anAngle = anOracle.Real(20, 120) * Math.PI / 180;
                Axis3D anAxis = new(new Point3D(), new Direction3D(anOracle.Real(-1, 1), anOracle.Real(-1, 1), 0.01));
                aDir = aDir.Rotated(anAxis, anAngle);
            }
            Wire aSpine = Polyline(false, [.. aPoints]);
            Frame3D aFrame = StartFrame(aSpine);
            foreach (global::Kerf.Construction.TransitionMode aTransition in new[] { global::Kerf.Construction.TransitionMode.Transformed,
                                                                          global::Kerf.Construction.TransitionMode.RightCorner,
                                                                          global::Kerf.Construction.TransitionMode.RoundCorner })
            {
                (Shape aProfile, string aProfKind) = RandomProfile(anOracle, aFrame, anOracle.Real(0.5, 2), true);
                Run(new Case
                {
                    Name = $"corner case {aCase++} {aNb} segments {aProfKind} {aTransition}",
                    Spine = aSpine,
                    Sections = [new Section(aProfile, -1, false, false)],
                    Mode = anOracle.Bool() ? Mode.Default : Mode.Frenet,
                    Transition = aTransition,
                    Solid = anOracle.Bool(),
                });
            }
        }
        Report("corners");
        Assert.Empty(myDifferences);
    }

    [Fact]
    public void Auxiliary_spines_with_and_without_contact()
    {
        var anOracle = new Oracle(output, 20261102);
        int aCase = 0;
        foreach (int i in Tape.Budget(30))
        {
            (Wire aSpine, string aKind) = RandomSpine(anOracle, anOracle.Int(0, 2) switch { 0 => 0, 1 => 2, _ => 3 });
            Frame3D aFrame = StartFrame(aSpine);
            // the guide: the spine moved sideways (build123d.NET's twisted extrusion uses a twisted copy)
            Transform3D aT = new Transform3D().WithTranslation(new Vector3D(aFrame.XDirection) * anOracle.Real(2, 5));
            Wire aGuide = global::Kerf.Engine.Topology.ShapeCasts.Wire(new Transform(aSpine, aT, true).Shape());
            foreach (bool aCurvilinear in new[] { true, false })
            {
                TypeOfContact aContact = (TypeOfContact)anOracle.Int(0, 2);
                if (aKind == "polyline" && aContact == TypeOfContact.Contact)
                {
                    // contact along a polyline takes minutes natively (370 s for one case) and ten times that in a
                    // Debug port; four such cases met native's access violation (decision 930)
                    aContact = TypeOfContact.NoContact;
                }
                (Shape aProfile, string aProfKind) = RandomProfile(anOracle, aFrame, anOracle.Real(0.5, 1.5), true);
                Run(new Case
                {
                    Name = $"aux case {aCase++} {aKind} {aProfKind} curvilinear {aCurvilinear} {aContact}",
                    Spine = aSpine,
                    Sections = [new Section(aProfile, -1, false, false)],
                    Mode = Mode.Auxiliary,
                    Aux = aGuide,
                    Curvilinear = aCurvilinear,
                    Contact = aContact,
                    Transition = RandomTransition(anOracle),
                    Solid = anOracle.Bool(),
                });
            }
        }
        Report("auxiliary");
        Assert.Empty(myDifferences);
    }

    [Fact]
    public void Darboux_on_supports()
    {
        var anOracle = new Oracle(output, 20261103);
        int aCase = 0;
        for (int i = 0; i < 20; i++)
        {
            Shape aSupport;
            Wire aSpine;
            if (anOracle.Bool())
            {
                // a box's face, the spine its outer wire or a part of it
                Shape aBox = new MakeBox(anOracle.Real(5, 15), anOracle.Real(5, 15), anOracle.Real(5, 15)).Shape();
                IndexedSet<Shape> aFaces = new(global::Kerf.Engine.Topology.ShapeHasher.Instance);
                global::Kerf.Engine.Topology.Exploration.MapShapes(aBox, ShapeType.Face, aFaces);
                Face aFace = global::Kerf.Engine.Topology.ShapeCasts.Face(aFaces[anOracle.Int(1, 6) - 1]);
                aSupport = anOracle.Bool() ? aFace : aBox;
                aSpine = BrepTools.OuterWire(aFace);
            }
            else
            {
                // a cylinder's lateral face, the spine its top circle
                Shape aCyl = new ApiMakeCylinder(anOracle.Real(3, 8), anOracle.Real(4, 10)).Shape();
                IndexedSet<Shape> aFaces = new(global::Kerf.Engine.Topology.ShapeHasher.Instance);
                global::Kerf.Engine.Topology.Exploration.MapShapes(aCyl, ShapeType.Face, aFaces);
                aSupport = aFaces[0];
                IndexedSet<Shape> anEdges = new(global::Kerf.Engine.Topology.ShapeHasher.Instance);
                global::Kerf.Engine.Topology.Exploration.MapShapes(aSupport, ShapeType.Edge, anEdges);
                Edge aCircle = new();
                for (int k = 0; k < anEdges.Count; k++)
                {
                    if (!Tool.IsClosed(global::Kerf.Engine.Topology.ShapeCasts.Edge(anEdges[k]), global::Kerf.Engine.Topology.ShapeCasts.Face(aSupport)))
                    {
                        aCircle = global::Kerf.Engine.Topology.ShapeCasts.Edge(anEdges[k]);
                        break;
                    }
                }
                aSpine = Wire(aCircle);
            }
            Frame3D aFrame = StartFrame(aSpine);
            (Shape aProfile, string aProfKind) = RandomProfile(anOracle, aFrame, anOracle.Real(0.3, 1.0), true);
            Run(new Case
            {
                Name = $"darboux case {aCase++} {Kerf.Engine.Foundation.OcctTypeNames.Of(aSupport.Type)} {aProfKind}",
                Spine = aSpine,
                Sections = [new Section(aProfile, -1, false, false)],
                Mode = Mode.Darboux,
                Aux = aSupport,
                Transition = RandomTransition(anOracle),
                Solid = anOracle.Bool(),
            });
        }
        Report("darboux");
        Assert.Empty(myDifferences);
    }

    [Fact]
    public void Several_sections_punctual_sections_contact_and_correction()
    {
        var anOracle = new Oracle(output, 20261104);
        // Known items (decision 5006): each diverges from the recording at the native call named, for its cause, and is
        // passed over to where the recording's item ends; the items after it are compared as before. Each lists by hash
        // its differences and its outcome (the port's results it notes, and where it diverges and stops), so that a
        // changed result of the port's fails
        Tape.KnownItem("sections item 0", 34, new Tape.TapePoint(215, 39637, 445782933, 137, 24), KnownCauses.SweepsBySections,
            // sections case 0 g1chain kind 1 2 sections: ErrorOnSurface native 1.6314914460858477E-05, port
            // 1.6314914460851806E-05
            "B43CB45D52AA9E46",
            // sections case 0 g1chain kind 1 2 sections result: BRep texts differ at line 86: native "7 0 0 1 2 2
            // 0.93821828302705901 -0.38480472612507566 0 0.47419647408267457 0.048767144089516781 0 ", port "7 0 0 1 2 2
            // 0.93821828302705901 -0.38480472612507566 0 0.47419647408267462 0.048767144089516781 0 "; canonically
            // canonically different: unmatched TopAbs_VERTEX vertex (4.23284965601681 4.21077175476788 17.1908803026206)
            // [V4010EE7023E5E87F4010D7D48D069824403130DD881134C0]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
            // (4.23284965601682 4.21077175476788 17.1908803026206) [V4010EE7023E5E88B4010D7D48D069824403130DD881134C0]: 1
            // native, 0 port unmatched TopAbs_EDGE edge Geom_BSplineCurve [4.25394046148555E-16, 1.23723777324468]
            // [21A7819A7324ACD2E919EF51C5A66A3D]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_BSplineCurve [6, 7]
            // [3941AB968124EE2AF2AC3818825F17B3]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_BSplineCurve [0, 1]
            // [591339D6CCDAAB27C438E93E6922AE64]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_BSplineCurve [0, 1]
            // [A1DFBCB1647F35A97D438744ECAA226A]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_BSplineCurve
            // [4.25394046148555E-16, 1.23723777324468] [C50A99C302622AC69E74DB1333F3A7B9]: 1 native, 0 port unmatched
            // TopAbs_EDGE edge Geom_BSplineCurve [6, 7] [FB0BCA5272975C62CC20D7ABCA1BCB53]: 1 native, 0 port unmatched
            // TopAbs_WIRE TopAbs_WIRE of 4 children [25596F316B08C1CE89F7BB8299380D42]: 1 native, 0 port unmatched
            // TopAbs_WIRE TopAbs_WIRE of 4 children [4556858C30F912175422594F9677D3E1]: 0 native, 1 port unmatched
            // TopAbs_WIRE TopAbs_WIRE of 4 children [A24D77D09913F7C7CC6198105CDBEBA4]: 0 native, 1 port unmatched
            // TopAbs_WIRE TopAbs_WIRE of 7 children [B7A0BD86A53F749305C25079F1B1BBA3]: 0 native, 1 port unmatched
            // TopAbs_WIRE TopAbs_WIRE of 4 children [B90405B17A589182E945BE940AFD5CFE]: 1 native, 0 port unmatched
            // TopAbs_WIRE TopAbs_WIRE of 7 children [C64D2DD601DB1AE14A9A23BF3FDC4C3C]: 1 native, 0 port unmatched
            // TopAbs_FACE face BSplineSurface, 4 edges [1001AF02E63573CFA2D0F890488F869B]: 0 native, 1 port unmatched
            // TopAbs_FACE face BSplineSurface, 4 edges [40715F61044767EDF5AD739BB2BFFA5A]: 1 native, 0 port unmatched
            // TopAbs_FACE face PlaneSurface, 7 edges [8C1DF201435772A49980B26322649FDD]: 0 native, 1 port unmatched
            // TopAbs_FACE face BSplineSurface, 4 edges [8DFE423066809073AC8EAAC9C775B0F4]: 0 native, 1 port unmatched
            // TopAbs_FACE face BSplineSurface, 4 edges [EA3A0CA336B73E8C2711944CC71D0327]: 1 native, 0 port unmatched
            // TopAbs_FACE face PlaneSurface, 7 edges [EA55537E6ADAB59B51D448BACD3BD019]: 1 native, 0 port ... 4 more
            // unmatched TopAbs_VERTEX vertex (0.127183036689466 -1.11456989446185 0): native tol=1.00000002775185E-07
            // closed=1 orientable=1 convex=1 infinite=0; port tol=1.00000002800402E-07 closed=1 orientable=1 convex=1
            // infinite=0 TopAbs_VERTEX vertex (0.367857552860604 -1.56526997189256 9.71926895422827): native
            // tol=1.00000003206067E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.00000003231284E-07 closed=1
            // orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (0.474196474082675 0.0487671440895168 0): native
            // tol=1.00000001743698E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.00000001746583E-07 closed=1
            // orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (0.938218283027059 -0.384804726125076 0): native
            // tol=1.00000002775185E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.00000002800402E-07 closed=1
            // orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (1.21558685829884 5.23225516440113 18.9892135638505):
            // native tol=1.64149144608585E-05 closed=1 orientable=1 convex=1 infinite=0; port tol=1.64149144608518E-05
            // closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (1.24681052818721 -0.390188511927162
            // 9.71926895422827): native tol=1.0000000207792E-07 closed=1 orientable=1 convex=1 infinite=0; port
            // tol=1.00000002080804E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (1.2535554993786
            // 0.25933938580857 9.71926895422827): native tol=1.0000000207792E-07 closed=1 orientable=1 convex=1
            // infinite=0; port tol=1.00000002080804E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
            // (1.62183140738794 5.93634306241272 16.6432778471106): native tol=1.25752236671241E-05 closed=1 orientable=1
            // convex=1 infinite=0; port tol=1.25752236667655E-05 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX
            // vertex (1.69307543406305 6.05982055177234 16.2318657871673): native tol=1.32227506078797E-05 closed=1
            // orientable=1 convex=1 infinite=0; port tol=1.32227506080055E-05 closed=1 orientable=1 convex=1 infinite=0
            // TopAbs_VERTEX vertex (3.11520416126345 4.13621420578772 18.9892135638505): native tol=1.64149144617467E-05
            // closed=1 orientable=1 convex=1 infinite=0; port tol=1.641491446174E-05 closed=1 orientable=1 convex=1
            // infinite=0 TopAbs_VERTEX vertex (3.9214331582811 3.67103629791434 18.9892135638505): native
            // tol=1.6322173445784E-05 closed=1 orientable=1 convex=1 infinite=0; port tol=1.63221734464697E-05 closed=1
            // orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (4.39892173404531 4.49860168528555 16.2318657871673):
            // native tol=1.33845185847537E-05 closed=1 orientable=1 convex=1 infinite=0; port tol=1.33845185845549E-05
            // closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (-0.267548450422958 -1.55991298623067
            // 9.71926895422827): native tol=1.00000003236488E-07 closed=1 orientable=1 convex=1 infinite=0; port
            // tol=1.00000003192659E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (-0.34754439682022
            // -1.54172709508131 0): native tol=1.00000002751758E-07 closed=1 orientable=1 convex=1 infinite=0; port
            // tol=1.00000002707929E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (-0.507618106646782
            // 0.966153300872176 0): native tol=1.00000001818555E-07 closed=1 orientable=1 convex=1 infinite=0; port
            // tol=1.00000001837847E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (-0.563896017608254
            // 1.48879079463464 9.71926895422827): native tol=1.00000002330342E-07 closed=1 orientable=1 convex=1
            // infinite=0; port tol=1.00000002349634E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
            // (-0.609233449086209 -0.202668946305735 0): native tol=1.00000002751758E-07 closed=1 orientable=1 convex=1
            // infinite=0; port tol=1.00000002707929E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
            // (-0.877426847757925 1.50039952806262 9.71926895422827): native tol=1.00000002373014E-07 closed=1
            // orientable=1 convex=1 infinite=0; port tol=1.00000002364883E-07 closed=1 orientable=1 convex=1 infinite=0
            // TopAbs_VERTEX vertex (-0.91138242124496 1.34342188099451 0): native tol=1.00000001861227E-07 closed=1
            // orientable=1 convex=1 infinite=0; port tol=1.00000001853095E-07 closed=1 orientable=1 convex=1 infinite=0
            // TopAbs_VERTEX vertex (-1.32314014957089 -0.338645095010798 9.71926895422827): native
            // tol=1.00000003307563E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.00000003263734E-07 closed=1
            // orientable=1 convex=1 infinite=0
            "C4B7C296EA4FD7B8",
            // sections case 0 g1chain kind 1 2 sections: the port's own result, checked against its inputs: valid True,
            // its sections 4.163336342344337E-17, 2.0448608352983646E-14 from it, its farthest point 2.137453807696317
            // from the spine, within the sections' reach 2.1792660239636916
            "A8D71D2C607099E3",
            // sections item 0: the port's outcome, a shape's BRep text: 54 lines, SHA-256 7C25F54871EDA626
            "165D18FD9F84ADFE",
            // sections item 0: the port's outcome, a shape's BRep text: 62 lines, SHA-256 6D8EF85FE1B29312
            "A38A68ADD72DDF7F",
            // sections item 0: the port's outcome, a shape's BRep text: 77 lines, SHA-256 9AB3871A6E718965
            "EC93ED00881C57AE",
            // sections item 0: the port's outcome, its history: FirstShape 211 lines, SHA-256 C9FD18B5D83BF653, LastShape
            // 211 lines, SHA-256 86765C12060A0722; Generated 0.1: 0.2:3,13,20,27,34,41,48 0.3:8,15,22,29,36,43,50
            // 0.4:12,19,26,33,40,47,51 0.5:52,59,64,69,74,79,84 0.6:58,63,68,73,78,83,86 1.1: 1.2:3,52,13,59,20,64
            // 1.3:5,54 1.4:24,66 1.5:27,69,34,74 1.6:38,76 1.7:41,79,48,84 2.1: 2.2:34,74,41,79 2.3:31,71 2.4:45,81
            // 2.5:48,84,3,52 2.6:10,56 2.7:13,59 2.8:17,61 2.9:20,64,27,69
            "76839B844BEEA9E4",
            // sections item 0: the port's outcome, a shape's BRep text: 896 lines, SHA-256 679D9DD1C3427897
            "72118239C1D7E449",
            // sections item 0: ends short of the recording's item, after step 33; the arguments' running check 093DB17F
            "CA1C55B2EB5C28C3");
        Tape.KnownItem("sections item 1", 249, new Tape.TapePoint(411, 125096, 3059530337, 259, 64), KnownCauses.SweepsBySections,
            // sections case 1 g1chain kind 3 2 sections: ErrorOnSurface native 9.254630490082185E-05, port
            // 9.254630490082216E-05
            "95F44BA5AC83A0C1",
            // sections case 1 g1chain kind 3 2 sections result: BRep texts differ at line 73: native "7 0 0 1 2 2
            // 2.5927516332089358 -0.02170949899674781 -0.33730744100236443 1.5685182038700545 0.14594001817469951
            // 6.7826578340615509 ", port "7 0 0 1 2 2 2.5927516332089358 -0.02170949899674781 -0.33730744100236443
            // 1.5685182038700543 0.14594001817469954 6.7826578340615509 "; canonically canonically different: unmatched
            // TopAbs_VERTEX vertex (0.00185876796405829 -0.097527458817313 -0.00137311362931047)
            // [V3F5E743CE7747485BFB8F78F3E1514A4BF567F41886BCFEE]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
            // (0.00185876796405834 -0.097527458817313 -0.00137311362931047)
            // [V3F5E743CE774756CBFB8F78F3E1514A4BF567F41886BCFEE]: 0 native, 1 port unmatched TopAbs_EDGE edge
            // Geom_BSplineCurve [0, 6.96165724748823] [219698687EDEF2E45A9DA3D0A293486C]: 1 native, 0 port unmatched
            // TopAbs_EDGE edge Geom_BSplineCurve [3, 4] [468969E99AA3EE3BED6176EBA0509A68]: 1 native, 0 port unmatched
            // TopAbs_EDGE edge Geom_BSplineCurve [2, 3] [4E265767BDEC62E25EA317B414DFC936]: 1 native, 0 port unmatched
            // TopAbs_EDGE edge Geom_BSplineCurve [2, 3] [8EF1DDB662E0086276C27EBD23054297]: 0 native, 1 port unmatched
            // TopAbs_EDGE edge Geom_BSplineCurve [0, 6.96165724748823] [E1F7AC87CD0DD9A631DA7B88B1B0C7DC]: 0 native, 1
            // port unmatched TopAbs_EDGE edge Geom_BSplineCurve [3, 4] [FAFA183A93A97CC9D6734A9E9F0259BE]: 0 native, 1
            // port unmatched TopAbs_WIRE TopAbs_WIRE of 4 children [05CA379BCF257D03C0DB5660B52C115D]: 1 native, 0 port
            // unmatched TopAbs_WIRE TopAbs_WIRE of 4 children [705147855087B97925EEF04C21931744]: 0 native, 1 port
            // unmatched TopAbs_WIRE TopAbs_WIRE of 4 children [7B0387B046A301805C6065951B29C7F8]: 1 native, 0 port
            // unmatched TopAbs_WIRE TopAbs_WIRE of 6 children [8BF108DC6410C524AA73DE265EC75419]: 1 native, 0 port
            // unmatched TopAbs_WIRE TopAbs_WIRE of 4 children [8FA702556E1AB436FAD418FDD764520D]: 0 native, 1 port
            // unmatched TopAbs_WIRE TopAbs_WIRE of 6 children [DE5E93128ACB8A2ACB98EB5E71228524]: 0 native, 1 port
            // unmatched TopAbs_FACE face PlaneSurface, 6 edges [56DC3F773FBE06DFDB529A53E14F6BFD]: 1 native, 0 port
            // unmatched TopAbs_FACE face BSplineSurface, 4 edges [70FB1CF1CC5E88E75F0D89C3272008F3]: 1 native, 0 port
            // unmatched TopAbs_FACE face BSplineSurface, 4 edges [B4714E359F10549F308E76D393509A27]: 0 native, 1 port
            // unmatched TopAbs_FACE face BSplineSurface, 4 edges [BCA2A6D63A55D4C92AEABF9BEB3A0AB1]: 1 native, 0 port
            // unmatched TopAbs_FACE face BSplineSurface, 4 edges [D6BF9F2C99ACDD2FFC70F4125DD4F997]: 0 native, 1 port
            // unmatched TopAbs_FACE face PlaneSurface, 6 edges [ED8D9B51679598B05783F167C49A8652]: 0 native, 1 port ... 4
            // more unmatched TopAbs_VERTEX vertex (0.062789624456056 0.993017880989487 7.00274157837605): native
            // tol=1.00000003621211E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.00000003590574E-07 closed=1
            // orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (0.261960705674686 -0.831363029677105
            // 6.89500192556524): native tol=1.00000004208396E-07 closed=1 orientable=1 convex=1 infinite=0; port
            // tol=1.0000000420829E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (0.60592838349984
            // 1.08381185468973 -0.0661962305223942): native tol=1.00000003177122E-07 closed=1 orientable=1 convex=1
            // infinite=0; port tol=1.00000003146485E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
            // (0.89449103306503 -1.26525856506761 -0.130962130864905): native tol=1.00000003764307E-07 closed=1
            // orientable=1 convex=1 infinite=0; port tol=1.00000003764201E-07 closed=1 orientable=1 convex=1 infinite=0
            // TopAbs_VERTEX vertex (1.40657650716476 -0.370570997488714 6.78020830751379): native tol=1.00000004208396E-07
            // closed=1 orientable=1 convex=1 infinite=0; port tol=1.0000000420829E-07 closed=1 orientable=1 convex=1
            // infinite=0 TopAbs_VERTEX vertex (1.56191101391031 0.621470666378384 6.81079192806364): native
            // tol=1.00000003807796E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.00000004480955E-07 closed=1
            // orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (1.56851820387005 0.1459400181747 6.78265783406155):
            // native tol=1.00000003807796E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.00000004480955E-07
            // closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (2.39599571126413 -0.712419364216395
            // -0.319742678225316): native tol=1.00000003764307E-07 closed=1 orientable=1 convex=1 infinite=0; port
            // tol=1.00000003764201E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (2.467472308365
            // 0.540712598247289 -0.314496231419276): native tol=1.00000003363706E-07 closed=1 orientable=1 convex=1
            // infinite=0; port tol=1.00000004036866E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
            // (2.59275163320894 -0.0217094989967478 -0.337307441002364): native tol=1.00000003854791E-07 closed=1
            // orientable=1 convex=1 infinite=0; port tol=1.00000004036866E-07 closed=1 orientable=1 convex=1 infinite=0
            // TopAbs_VERTEX vertex (3.05263853406988 -0.200591397808162 15.3674230570219): native tol=7.98528733623657E-05
            // closed=1 orientable=1 convex=1 infinite=0; port tol=7.98528733622461E-05 closed=1 orientable=1 convex=1
            // infinite=0 TopAbs_VERTEX vertex (3.10482352070179 0.953143410543949 15.5239035604845): native
            // tol=8.84602081993727E-05 closed=1 orientable=1 convex=1 infinite=0; port tol=8.84602081993775E-05 closed=1
            // orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (3.51028881756059 0.137363854513112 14.8521704702078):
            // native tol=9.07096344665131E-05 closed=1 orientable=1 convex=1 infinite=0; port tol=9.07096344664059E-05
            // closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (3.60976341954962 0.429923364218672
            // 14.7824621961746): native tol=9.26463049008219E-05 closed=1 orientable=1 convex=1 infinite=0; port
            // tol=9.26463049008222E-05 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (3.73337621462371
            // 0.793474441549962 14.695838732288): native tol=9.22923551116245E-05 closed=1 orientable=1 convex=1
            // infinite=0; port tol=9.22923551116251E-05 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
            // (-0.466402555946092 0.085409444658341 7.02462338975964): native tol=1.00000003166881E-07 closed=1
            // orientable=1 convex=1 infinite=0; port tol=1.00000003194833E-07 closed=1 orientable=1 convex=1 infinite=0
            "6C3FD888CCA908A4",
            // sections case 1 g1chain kind 3 2 sections: the port's own result, checked against its inputs: valid True,
            // its sections (moved by contact or correction), (moved by contact or correction) from it, its farthest point
            // 2.6146909269758556 from the spine, within the sections' reach 2.680850426722642
            "984B1027FB3503AF",
            // sections item 1: the port's outcome, a shape's BRep text: 54 lines, SHA-256 E7FF4AFD39D558E8
            "2AAF27090EFB994F",
            // sections item 1: the port's outcome, a shape's BRep text: 32 lines, SHA-256 CC61B33433F17FDF
            "54EE1FBF0DD7B30C",
            // sections item 1: the port's outcome, a shape's BRep text: 92 lines, SHA-256 8557C0302BE1FDFD
            "51FAAD490912FA34",
            // sections item 1: the port's outcome, its history: FirstShape 226 lines, SHA-256 D4A0A97C1EAAE982, LastShape
            // 226 lines, SHA-256 03CABC6F3E9B578A; Generated 0.1: 0.2:3,13,20,27,34,41 0.3:8,15,22,29,36,43
            // 0.4:12,19,26,33,40,44 0.5:45,52,57,62,67,72 0.6:51,56,61,66,71,74 1.1:
            // 1.2:3,45,13,52,20,57,27,62,34,67,41,72 1.3:5,47 2.1: 2.2:27,62 2.3:24,59 2.4:31,64 2.5:34,67 2.6:38,69
            // 2.7:41,72,3,45 2.8:10,49 2.9:13,52 2.10:17,54 2.11:20,57
            "DE6B1EFA99E7888B",
            // sections item 1: the port's outcome, a shape's BRep text: 860 lines, SHA-256 040841EEE591D4C3
            "F2EED4ABEE0E796C",
            // sections item 1: ends short of the recording's item, after step 248; the arguments' running check 3D328FD3
            "D2E4FB0CEB6FF037");
        Tape.KnownItem("sections item 2", 445, new Tape.TapePoint(555, 662195, 171116605, 337, 87), KnownCauses.SweepsBySections,
            // sections case 2 bspline kind 1 2 sections: ErrorOnSurface native 9.953847625569403E-05, port
            // 9.947565160061071E-05
            "ABD41B35F45F1028",
            // sections case 2 bspline kind 1 2 sections result: BRep texts differ at line 32: native "7 0 0 7 29 5
            // -1.4380654256564926 -0.046408697323000236 -0.74781973336184393 -0.31920254969072098 0.75543233935802012
            // -0.027437474238612234 0.52516168586720269 1.4687172745690824 0.80791323097031176 1.1312586814553962
            // 2.1002937373153876 1.7471600245435221 1.4707937285514208 2.6410166819738765 2.829901577911651
            // 1.566208804036004 3.0417569892018319 3.9188852441601094 1.5031213492951845 3.3474393178663884
            // 5.0280393676691819 1.310116351735358 3.5589742549118637 6.1417921447567592 1.1462950288085518
            // 3.7393132586637154 7.0887736961137513 0.89479482418827372 3.8486233541591339 8.0215736517895095
            // 0.61445699816620158 3.8921388703343225 8.9295475292776363 0.35123258177944894 3.8634324501159329
            // 9.8096006675394776 0.15349279432226992 3.7600630047203354 10.636828836474017 0.065512464674241586
            // 3.5884622199174814 11.374070673731358 0.099126456444825761 3.3580596142631345 12.020371948883769
            // 0.1424173534906385 3.0661327427433136 12.838283949646391 0.38504447203618303 2.6453891423610876
            // 13.611782736710891 0.80800359704254021 2.0883044393270604 14.416328564908344 1.3608739156217504
            // 1.4559148729178448 15.185263580892835 1.943713061511424 0.80164984639058923 15.986652379434124
            // 2.5079526341960849 0.16091889428722847 16.830470472313667 2.9657043606415936 -0.41497281709803663
            // 17.770635946259617 3.3314246716973988 -0.87485757950105691 18.520887170030253 3.6237703256847653
            // -1.2859103863232055 19.319947991814356 3.8284930492616578 -1.6343360164304581 20.177716961997263
            // 3.9190925234393705 -1.8951722300614096 21.105173088641951 3.8754279771764253 -2.045986619692429
            // 22.097542021826992 3.6880116118751411 -2.0724757682624411 23.141858640331879 3.3479838567868598
            // -1.9659667147610531 24.248926040684339 ", port "7 0 0 7 29 5 -1.4380654256564922 -0.046408697323000681
            // -0.74781973336184393 -0.32017451545958531 0.75585342916245868 -0.026398817961242591 0.52350803933430901
            // 1.469096478235749 0.80917602322513282 1.1292227638174976 2.1003092926008842 1.7479918756760664
            // 1.4691572184729949 2.6408770864455815 2.8301041857229814 1.5649305698054488 3.0416299293480891
            // 3.9189686291561778 1.5020891709549802 3.3473011959677059 5.0279883012181097 1.309171037688704
            // 3.5588307366108096 6.141659885427182 1.1454249312265992 3.739163408745358 7.0885673801296667
            // 0.89386969645649805 3.8484643991132041 8.0213338352652777 0.61342444247290262 3.8919545270832816
            // 8.9292351226653732 0.35010214727522032 3.8632407667424737 9.809264459402204 0.15239700655547889
            // 3.7598864175098532 10.636587042685466 0.064685554006535015 3.5883013246301201 11.373994894140433
            // 0.098641553151721739 3.3579521495453841 12.020361913479135 0.14236110966830243 3.0660915454131552
            // 12.838364297784587 0.38553616257733625 2.6454868468435824 13.611746352378461 0.80852071548944404
            // 2.0885840879306641 14.416085804965217 1.3612999214372716 1.4560945846904447 15.185141587874798
            // 1.9439511674110144 0.80175496061508478 15.986567867618959 2.5081119008746096 0.1609894833690792
            // 16.830416582450336 2.9659275901913724 -0.41488764379750215 17.770578122329216 3.331699777445392
            // -0.87476192744395975 18.520826101165845 3.624180269242073 -1.2857731292310726 19.319881257822288
            // 3.8291290595436012 -1.6341472643553532 20.177622582110168 3.9199808372597551 -1.8949555461174712
            // 21.105152334498261 3.8764160682611224 -2.0457716278931621 22.09768291316156 3.6887277525773268
            // -2.0722987390429091 23.142060579285904 3.3479838567868607 -1.9659667147610527 24.248926040684339 ";
            // canonically canonically different: unmatched TopAbs_VERTEX vertex (-1.43806542565649 -0.0464086973230007
            // -0.747819733361843) [VBFF70250E44B3F42BFA7C2E17A812703BFE7EE23A642F638]: 0 native, 1 port unmatched
            // TopAbs_VERTEX vertex (-1.43806542565649 -0.0464086973230007 -0.747819733361844)
            // [VBFF70250E44B3F42BFA7C2E17A812703BFE7EE23A642F641]: 1 native, 0 port unmatched TopAbs_VERTEX vertex
            // (-1.55691091339045 -0.131246117791576 -0.467467656675194)
            // [VBFF8E91B6AFCC271BFC0CCAC3BD225EFBFDDEAFD7656E4CB]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
            // (-1.55691091339045 -0.131246117791577 -0.467467656675194)
            // [VBFF8E91B6AFCC271BFC0CCAC3BD22613BFDDEAFD7656E4CB]: 1 native, 0 port unmatched TopAbs_EDGE edge
            // Geom_BSplineCurve [0, 27.2415854350225] [0A1815A874CD3893609F7B2FE0D9DDD7]: 0 native, 1 port unmatched
            // TopAbs_EDGE edge Geom_BSplineCurve [0, 27.2415854350225] [10FC9EA4EA952B0C812431B42A6F2307]: 0 native, 1
            // port unmatched TopAbs_EDGE edge Geom_BSplineCurve [0, 27.2415854350225] [128F4213A7136C71540D2031A8E84A90]:
            // 0 native, 1 port unmatched TopAbs_EDGE edge Geom_BSplineCurve [0, 1] [27D2FAF8656CE08F809E69C5360B5E18]: 1
            // native, 0 port unmatched TopAbs_EDGE edge Geom_BSplineCurve [0, 27.2415854350225]
            // [28785A6F1005DE537820ADD3C1FBEC7D]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_BSplineCurve [4, 5]
            // [334C0F6DA21E30C459375AD9958282B4]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_BSplineCurve [0,
            // 27.2415854350225] [42F2780F9E5FC42A9A62030503533055]: 1 native, 0 port unmatched TopAbs_EDGE edge
            // Geom_BSplineCurve [3, 4] [46E2E6E5866B90E0A36D4CEF3521E3A4]: 1 native, 0 port unmatched TopAbs_EDGE edge
            // Geom_BSplineCurve [0, 1] [46F9D4DCB9814BDE3975C3BD334A88A8]: 0 native, 1 port unmatched TopAbs_EDGE edge
            // Geom_BSplineCurve [4, 5] [6034A8B778028FDEB1B56F2127C52975]: 1 native, 0 port unmatched TopAbs_EDGE edge
            // Geom_BSplineCurve [0, 27.2415854350225] [9A9C1728779AE55AB237B8D80D159690]: 1 native, 0 port unmatched
            // TopAbs_EDGE edge Geom_BSplineCurve [0, 27.2415854350225] [AD7FB8A7D7B265415D18CDD64E4B7F99]: 1 native, 0
            // port unmatched TopAbs_EDGE edge Geom_BSplineCurve [3, 4] [ADFB0F5ACADD07DF25035726A3A60F66]: 0 native, 1
            // port unmatched TopAbs_EDGE edge Geom_BSplineCurve [0, 27.2415854350225] [BAD4AF6C13B4B9FAE7F971B0B1C996F1]:
            // 1 native, 0 port unmatched TopAbs_EDGE edge Geom_BSplineCurve [0, 27.2415854350225]
            // [E446A1ADE618D41E54E5D426DC44451F]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_BSplineCurve [0,
            // 27.2415854350225] [F7128AE215CA6373988E73CCBB0F6B2A]: 0 native, 1 port ... 22 more unmatched TopAbs_VERTEX
            // vertex (1.57016100860219 -2.40158384288937 23.7510739593157): native tol=9.92663609376465E-05 closed=1
            // orientable=1 convex=1 infinite=0; port tol=9.91972636180129E-05 closed=1 orientable=1 convex=1 infinite=0
            // TopAbs_VERTEX vertex (2.41393509647435 -3.12794521142428 24.0779360214994): native tol=9.7958159742398E-05
            // closed=1 orientable=1 convex=1 infinite=0; port tol=9.75807305581645E-05 closed=1 orientable=1 convex=1
            // infinite=0 TopAbs_VERTEX vertex (2.5042097689147 -1.23960534622614 23.9220639785006): native
            // tol=9.04205246946979E-05 closed=1 orientable=1 convex=1 infinite=0; port tol=9.05350655721628E-05 closed=1
            // orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (3.34798385678686 -1.96596671476105 24.2489260406843):
            // native tol=9.29384321731731E-05 closed=1 orientable=1 convex=1 infinite=0; port tol=9.29180434989602E-05
            // closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (3.36656873286397 -2.18377527882521
            // 24.275714942234): native tol=9.9638476255694E-05 closed=1 orientable=1 convex=1 infinite=0; port
            // tol=9.95756516006107E-05 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (-2.0720896283579
            // -0.499004575361226 0.747819733361844): native tol=9.7958159742398E-05 closed=1 orientable=1 convex=1
            // infinite=0; port tol=9.75807305581645E-05 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
            // (-2.19566170600186 1.01487886830293 -0.747819733361844): native tol=9.04205246946979E-05 closed=1
            // orientable=1 convex=1 infinite=0; port tol=9.05350655721628E-05 closed=1 orientable=1 convex=1 infinite=0
            // TopAbs_VERTEX vertex (-2.82968590870326 0.562282990264705 0.747819733361844): native
            // tol=9.92663609376465E-05 closed=1 orientable=1 convex=1 infinite=0; port tol=9.91972636180129E-05 closed=1
            // orientable=1 convex=1 infinite=0 volume: native 55.76870780566865, port 55.82790283587528 area: native
            // 164.92328889791128, port 164.85365076514975 centroid: native (0.5992090782384782 1.8386761518076358
            // 11.418632919812259), port (0.5971395349016981 1.8413869987078821 11.404865938539425), distance
            // 0.014183140481076452
            "2179F6186EB68967",
            // sections case 2 bspline kind 1 2 sections: the port's own result, checked against its inputs: valid True,
            // its sections 2.220446049250313E-16, 0 from it, its farthest point 1.0658389364480934 from the spine, within
            // the sections' reach 1.2072254694613551
            "F0FD614211354914",
            // sections item 2: the port's outcome, a shape's BRep text: 40 lines, SHA-256 9EE5FB6F3AD9F8DA
            "D0A8374151C3EE33",
            // sections item 2: the port's outcome, a shape's BRep text: 77 lines, SHA-256 79DA2F5955CC48EC
            "8DCDB2A038EAC19A",
            // sections item 2: the port's outcome, a shape's BRep text: 32 lines, SHA-256 BC56A0509B83CE00
            "8621F78EAED754FB",
            // sections item 2: the port's outcome, its history: FirstShape 213 lines, SHA-256 73D8EB5BF84DA6F8, LastShape
            // 213 lines, SHA-256 E38AA1E15D548CB0; Generated 0.1: 0.2:2,12,19,26,33 0.3:7,14,21,28,35 0.4:11,18,25,32,36
            // 1.1: 1.2:2 1.3:4 1.4:9 1.5:12 1.6:16 1.7:19 1.8:23 1.9:26,33 2.1: 2.2:33,2,12,19,26 2.3:30
            "09C16CFE654C5A45",
            // sections item 2: the port's outcome, a shape's BRep text: 420 lines, SHA-256 188C888B7B6D1B56
            "A007CE2F458D3386",
            // sections item 2: ends short of the recording's item, after step 444; the arguments' running check 29F49B17
            "D7ACC0BE13F6F892");
        Tape.KnownItem("sections item 3", 589, new Tape.TapePoint(675, 690896, 3805728325, 399, 119), KnownCauses.SweepsBySections,
            // sections case 3 polyline kind 1 2 sections result: BRep texts differ at line 160: native
            // "1.0000000672538e-07", port "1.00000006702865e-07"; canonically canonically different: TopAbs_VERTEX vertex
            // (0 0.491094615869579 -0.352460044588843): native tol=1.0000000672538E-07 closed=1 orientable=1 convex=1
            // infinite=0; port tol=1.00000006702865E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
            // (12.7473253784649 11.9287069207089 16.6253152494495): native tol=1.00000019566961E-07 closed=1 orientable=1
            // convex=1 infinite=0; port tol=1.00000019966018E-07 closed=1 orientable=1 convex=1 infinite=0
            "973661A0EF446B38",
            // sections case 3 polyline kind 1 2 sections: the port's own result, checked against its inputs: valid True,
            // its sections 2.7755575615628914E-16, 2.5121479338940403E-15 from it, its farthest point 0.8221582582305883
            // from the spine, within the sections' reach 0.9681375991607503
            "890117B1279E0415",
            // sections item 3: the port's outcome, a shape's BRep text: 54 lines, SHA-256 BF85641FB32D8E64
            "4D0F9AAFB40580E2",
            // sections item 3: the port's outcome, a shape's BRep text: 33 lines, SHA-256 F07124C0920C2A0E
            "824E6A84CEAE584F",
            // sections item 3: the port's outcome, a shape's BRep text: 33 lines, SHA-256 1972DC235D9286DC
            "8CE8E2ACC7ADAAD7",
            // sections item 3: the port's outcome, its history: FirstShape 104 lines, SHA-256 8A1109C76CC11398, LastShape
            // 104 lines, SHA-256 D8C5011E251A19FE; Generated 0.1: 0.2:2,12 0.3:7,14 0.4:11,15 0.5:16,23 0.6:22,25 1.1:
            // 1.2:2,16,12,23 1.3:4,18 2.1: 2.2:12,23,2,16 2.3:9,20
            "6B260CDF2D612CD5",
            // sections item 3: the port's outcome, a shape's BRep text: 333 lines, SHA-256 D299E2B6566A1268
            "F86DCEC0835764DA",
            // sections item 3: ends short of the recording's item, after step 588; the arguments' running check FC48A8CE
            "047BE11A45F46939");
        Tape.KnownItem("sections item 4", 710, new Tape.TapePoint(796, 731752, 60332617, 461, 150), KnownCauses.SweepsBySections,
            // sections case 4 g1chain kind 3 2 sections: ErrorOnSurface native 1.3371674249724075E-05, port
            // 1.3371674249589176E-05
            "13A407BDD03D37E8",
            // sections case 4 g1chain kind 3 2 sections result: BRep texts differ at line 41: native "7 0 0 6 7 2
            // -0.62485119516027154 0.90620795593242098 8.1433407562251929 -0.6748775648439711 0.80896643416971536
            // 9.4222567663020644 -0.59132201033802867 1.1373792011638284 10.74607354416549 -0.366897965002557
            // 1.9146646553577016 11.922098375363706 -0.029614282344958224 3.0515735312466536 12.734390308986885
            // 0.35717573206187175 4.3462326608284574 13.073076671569043 0.73373579052525462 5.6082943813854733
            // 12.95155834807357 ", port "7 0 0 6 7 2 -0.62485119516027154 0.90620795593242098 8.1433407562251929
            // -0.67487756484397066 0.80896643416971536 9.4222567663020644 -0.59132201033802989 1.1373792011638284
            // 10.74607354416549 -0.36689796500255495 1.9146646553577016 11.922098375363706 -0.029614282344960097
            // 3.0515735312466536 12.734390308986885 0.35717573206187225 4.3462326608284574 13.073076671569043
            // 0.73373579052525484 5.6082943813854733 12.95155834807357 "; canonically canonically different: unmatched
            // TopAbs_FACE face PlaneSurface, 2 edges [778076FF0AB72DE377533E4EBCD6AD18]: 0 native, 1 port unmatched
            // TopAbs_FACE face PlaneSurface, 2 edges [BED34523EF93E0954359ED8988DC1FE1]: 1 native, 0 port unmatched
            // TopAbs_SHELL TopAbs_SHELL of 6 children [072D4B6C5319BB9110B6F0E58FBB9FFB]: 0 native, 1 port unmatched
            // TopAbs_SHELL TopAbs_SHELL of 6 children [C6E56434047A3DA1533F8DAB23BF81FE]: 1 native, 0 port unmatched
            // TopAbs_SOLID TopAbs_SOLID of 1 children [16113A3A3A4744F42C609B33E4468F0D]: 1 native, 0 port unmatched
            // TopAbs_SOLID TopAbs_SOLID of 1 children [8A944F76AD38DF4E43BA4D6D814D02B3]: 0 native, 1 port TopAbs_VERTEX
            // vertex (0.733735790525255 5.60829438138547 12.9515583480736): native tol=1.34716742497241E-05 closed=1
            // orientable=1 convex=1 infinite=0; port tol=1.34716742495892E-05 closed=1 orientable=1 convex=1 infinite=0
            // TopAbs_VERTEX vertex (1.18432513702804 5.93511786561951 15.6198495135244): native tol=1.34309479721611E-05
            // closed=1 orientable=1 convex=1 infinite=0; port tol=1.34309479720283E-05 closed=1 orientable=1 convex=1
            // infinite=0 TopAbs_VERTEX vertex (-0.479055940163813 1.00909649069092 -0.423808309005167): native
            // tol=1.00000005737001E-07 closed=1 orientable=1 convex=1 infinite=0; port tol=1.00000005738352E-07 closed=1
            // orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (-0.624851195160272 0.906207955932421
            // 8.14334075622519): native tol=1.00000005417416E-07 closed=1 orientable=1 convex=1 infinite=0; port
            // tol=1.00000005405909E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex (-0.70611695847719
            // -0.279128141615071 -0.265801820492255): native tol=1.00000005417416E-07 closed=1 orientable=1 convex=1
            // infinite=0; port tol=1.00000005405909E-07 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX vertex
            // (-0.982869979282197 -1.06725013670418 8.25245684741786): native tol=1.00000005472927E-07 closed=1
            // orientable=1 convex=1 infinite=0; port tol=1.0000000546142E-07 closed=1 orientable=1 convex=1 infinite=0
            "35F56113866DBCA7",
            // sections case 4 g1chain kind 3 2 sections: the port's own result, checked against its inputs: valid True,
            // its sections 5.551115123125783E-17, (moved by contact or correction) from it, its farthest point
            // 2.2684440974393243 from the spine, within the sections' reach 3.3075336959726696
            "A31625C794844EBE",
            // sections item 4: the port's outcome, a shape's BRep text: 54 lines, SHA-256 5FCBD6A2B8549B4A
            "8F562799CDCA40DC",
            // sections item 4: the port's outcome, a shape's BRep text: 32 lines, SHA-256 879311493DB471EA
            "38B65D60798CE28B",
            // sections item 4: the port's outcome, a shape's BRep text: 32 lines, SHA-256 0E05A9170FACE735
            "44E4DBC802A5DE8F",
            // sections item 4: the port's outcome, its history: FirstShape 96 lines, SHA-256 EDBF47B779C734FA, LastShape
            // 96 lines, SHA-256 BB99F8D5E93DEBDB; Generated 0.1: 0.2:3,13 0.3:8,15 0.4:12,16 0.5:17,24 0.6:23,26 1.1:
            // 1.2:3,17,13,24 1.3:5,19 2.1: 2.2:13,24,3,17 2.3:10,21
            "21BFE90F83920C78",
            // sections item 4: the port's outcome, a shape's BRep text: 329 lines, SHA-256 FFA7DBF5263B84BB
            "90DC16B4DAFB920A",
            // sections item 4: ends short of the recording's item, after step 709; the arguments' running check 566F1970
            "C0D75A9D99BC8030");
        Tape.KnownItem("sections item 5", 830, new Tape.TapePoint(913, 799241, 4146234976, 520, 175), KnownCauses.SweepsBySections,
            // sections case 5 bspline kind 0 2 sections: ErrorOnSurface native 8.215827548039146E-05, port
            // 8.328953239059958E-05
            "8220FF6AA54BF348",
            // sections case 5 bspline kind 0 2 sections result: BRep texts differ at line 22: native "7 0 0 10 49 6
            // 3.4781595593983297 -0.30327774631859228 0.83384374293206687 3.1552270277208496 0.24417151465317499
            // 1.2795927289333593 2.8430444540251583 0.69672366601339608 1.7396778973782823 2.5415151889496608
            // 1.0641580638213346 2.2135083250195038 2.2492006294911633 1.3575296248111977 2.702536365981473
            // 1.9642857721772768 1.5855334334494529 3.2100960673329171 1.6855586817690484 1.7537934078495352
            // 3.7399673646965388 1.4131452600675465 1.8659848030318844 4.2946045012288465 1.1487406992552693
            // 1.9257003298901152 4.8739671129610809 0.89507900434819487 1.9379696683612646 5.4758924238592419
            // 0.65438196921257641 1.9093421531750299 6.0989469936344722 0.49911171715706815 1.9249245754985074
            // 6.6799839606947033 0.34632781754765435 1.9198841139939797 7.2743777479528999 0.19480558083068145
            // 1.8956430743569304 7.876218189435864 0.037825028184706677 1.8501573572272116 8.4779114013336567
            // -0.11604846018470828 1.7623717410276374 9.073144348758559 -0.24644415221104482 1.6346132207636039
            // 9.6620403910937469 -0.33892157688684205 1.4814046534680518 10.245802151573043 -0.38978737589589552
            // 1.3052910936693187 10.822448287283523 -0.38961478840746888 1.1146508116803762 11.39287779756437
            // -0.33184800377017026 0.91511207324930499 11.957439399767463 -0.30198032740708514 0.8125699649382836
            // 12.252667666675263 -0.25672504428295251 0.71043432192013489 12.551518052164111 -0.19693732339299094
            // 0.61056972205508264 12.853877285569903 -0.13202318593979098 0.51130346778424696 13.16185516503268
            // -0.039533560001732478 0.42437543289007656 13.468521135993294 0.021997763980378022 0.33728950415467834
            // 13.792834713301152 0.12717436795290515 0.26035742053244326 14.10569677707176 0.18614710519330596
            // 0.21534488389107315 14.450071551635135 0.24402500859294948 0.07469110530181465 15.148272187866645
            // 0.29423208526561206 -0.17018219387977238 15.810060683818651 0.34334196521746602 -0.32451556092830047
            // 16.117328860590796 0.47267922272787549 -0.45693697410168616 16.392593715402718 0.55840611711863297
            // -0.54483701086095393 16.693316060826373 0.68101483585594591 -0.65002508821025173 16.9658862800921
            // 0.78473303554873619 -0.7194126755129826 17.249051426743925 0.88657771174682953 -0.78268368149763456
            // 17.525685202729228 0.97844873821455847 -0.83123073086556654 17.801099192851748 1.058616766692076
            // -0.86642354281866429 18.075005465542457 1.2356337938866366 -0.92957882375304324 18.656945001041365
            // 1.3543322297856664 -0.94027223883857025 19.234580718397119 1.403781651315142 -0.89375243727098241
            // 19.810616693432795 1.375332715850373 -0.78585206014577147 20.384994267923261 1.2573328638330545
            // -0.60696598018364778 20.975831214106062 1.0277335300799408 -0.3426594747549318 21.580831446018767
            // 0.66961194323133744 0.016065321881706205 22.187074404365418 0.17828515873856579 0.47093708547402913
            // 22.794159930462733 -0.45949448650604419 1.0298116634208954 23.3989886890853 -1.2538047904399203
            // 1.6983753171276215 23.999999999999996 ", port "7 0 0 10 49 6 3.4781595593983292 -0.30327774631859228
            // 0.83384374293206642 3.155343227829392 0.2475975464910159 1.2758087028238234 2.8426817394877144
            // 0.70261723827616041 1.734396114782405 2.5404027009223475 1.0713756797281784 2.2084196458653986
            // 2.2474405475101076 1.3648414153286652 2.6985577235622875 1.9622201592379616 1.5919132353046639
            // 3.2074649358189715 1.6835879494532946 1.7586449321935738 3.738478767943707 1.4115860311629345
            // 1.869176525261349 4.2938813794707977 1.1477650652550404 1.927409715964592 4.8736761238797301
            // 0.89473139522861622 1.9384653376988044 5.4758385142523229 0.65462407283780832 1.9089605630334425
            // 6.0990013377919325 0.49990864906792482 1.9237876318493623 6.6801499907259272 0.34779431387154747
            // 1.9183677043609328 7.2746256743212996 0.19696674049495638 1.8940860280184926 7.8765503646669099
            // 0.040603024697801304 1.8488246488878826 8.4783220347844761 -0.11274866696467392 1.7613277069454378
            // 9.0735886617251733 -0.24260959125742201 1.633872507644256 9.6624810505106939 -0.33445586751528117
            // 1.4810447636649071 10.246196665912876 -0.38465187110621435 1.3054046028048221 10.822684315229683
            // -0.38388608592937207 1.1153327025202453 11.392808524506885 -0.32578870590752995 0.91636323804546749
            // 11.95697279551711 -0.29575152489153328 0.81413532949534584 12.252001083273518 -0.25040183327314147
            // 0.71234756840791313 12.550684694525222 -0.19059887554711125 0.61286984532994981 12.852924373758171
            // -0.12586360540299052 0.51400213465253541 13.160884612659103 -0.033368813800048538 0.4275786631293037
            // 13.46751957833696 0.027539970502163037 0.34103942023794659 13.792110861926046 0.13257992007729039
            // 0.26465924110553979 14.105083907214066 0.19073478309291858 0.22071070004837171 14.450046843656061
            // 0.2458137945668068 0.081517147292153008 15.149735917727158 0.29244130278157915 -0.16349729616394604
            // 15.812845211007915 0.33991063277848871 -0.3184370042491107 16.120529669221543 0.46864418758719922
            // -0.45134419748554677 16.39578267408546 0.55312656039313368 -0.53905819795121923 16.696917064237688
            // 0.67483215499375915 -0.64444808569816203 16.969557854822082 0.77732003891715795 -0.71355930122496825
            // 17.252956680486427 0.87777975174135514 -0.77654979880261699 17.529704667389073 0.96803303911355165
            // -0.82469485300126 17.805101009767856 1.0463744813428291 -0.85942172754312496 18.078757673451623
            // 1.219827909443445 -0.9209992933983453 18.660124715010173 1.3339986574064668 -0.92977354943817248
            // 19.236232128467723 1.3784011373869294 -0.88141635537731144 19.809069736763973 1.3442374057484414
            // -0.77169613346746668 20.377439252355178 1.2241131396042426 -0.59406770032138623 20.958864422061982
            // 0.99676476580306639 -0.33346310547942587 21.556215304557639 0.64332880477932963 0.02163205103840873
            // 22.160637796079744 0.15884796726787001 0.47324002251912639 22.770240874293528 -0.47012595073920493
            // 1.0300674634870639 23.383751429896282 -1.2538047904399201 1.6983753171276217 24 "; canonically canonically
            // different: unmatched TopAbs_VERTEX vertex (3.47815955939833 -0.303277746318592 0.833843742932066)
            // [V400BD34551AF15B4BFD368E71082BF7B3FEAAED912BBC230]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
            // (3.47815955939833 -0.303277746318592 0.833843742932067) [V400BD34551AF15B4BFD368E71082BF7B3FEAAED912BBC239]:
            // 1 native, 0 port unmatched TopAbs_VERTEX vertex (4.55895039262862 1.02561740367601 0.115240831543631)
            // [V40123C5D7DE1B4833FF068EDCB6FF3463FBD806C52A4CC2B]: 0 native, 1 port unmatched TopAbs_VERTEX vertex
            // (4.55895039262863 1.02561740367602 0.115240831543631) [V40123C5D7DE1B48F3FF068EDCB6FF3733FBD806C52A4CC2B]: 1
            // native, 0 port unmatched TopAbs_EDGE edge Geom_BSplineCurve [2, 3] [0145329DA07D53F60A621AA536377BB4]: 1
            // native, 0 port unmatched TopAbs_EDGE edge Geom_BSplineCurve [0, 27.2321024541726]
            // [07056E25918F5D2826857995ED5F5239]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_BSplineCurve [0,
            // 27.2321024541726] [4359C505CE8E0466FD3343DD6670854B]: 1 native, 0 port unmatched TopAbs_EDGE edge
            // Geom_BSplineCurve [0, 27.2321024541726] [468DE1143F95E773D562DAB23B9A9343]: 0 native, 1 port unmatched
            // TopAbs_EDGE edge Geom_BSplineCurve [0, 27.2321024541726] [585A1C57AD9AC0327D4B292C9398F9E3]: 1 native, 0
            // port unmatched TopAbs_EDGE edge Geom_BSplineCurve [0, 27.2321024541726] [5F7A0E7EA7D31088F9858C444AA6448A]:
            // 0 native, 1 port unmatched TopAbs_EDGE edge Geom_BSplineCurve [0, 1] [844092EE2949EF19314AD08D7FD332D9]: 0
            // native, 1 port unmatched TopAbs_EDGE edge Geom_BSplineCurve [0, 27.2321024541726]
            // [90FC14BA71CD8DDA56819FFA4CAD2F89]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_BSplineCurve [2, 3]
            // [BBD47137FDA23C21864C8FDFE34C8916]: 0 native, 1 port unmatched TopAbs_EDGE edge Geom_BSplineCurve [1, 2]
            // [C06E41A6E3704F1969207E24BC86EA82]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_BSplineCurve [0, 1]
            // [FA7002DA42681DD7FEDC5CB0AD3EC06F]: 1 native, 0 port unmatched TopAbs_EDGE edge Geom_BSplineCurve [1, 2]
            // [FB781928E1C36929C221BB3D327FD429]: 0 native, 1 port unmatched TopAbs_WIRE TopAbs_WIRE of 4 children
            // [2BB7A4558B649D732E6ACF4BAA06E1C6]: 1 native, 0 port unmatched TopAbs_WIRE TopAbs_WIRE of 4 children
            // [66C093692128DDB56E33581242D590F9]: 1 native, 0 port unmatched TopAbs_WIRE TopAbs_WIRE of 4 children
            // [8BF96B0D3F1DD3A73F6DA58D158F0317]: 0 native, 1 port unmatched TopAbs_WIRE TopAbs_WIRE of 4 children
            // [AFECD47C12CC13FFBCDFD3417106C228]: 0 native, 1 port ... 10 more unmatched TopAbs_VERTEX vertex
            // (2.17553056993919 0.18538401376787 -0.66007946705746): native tol=8.22582754805025E-05 closed=1 orientable=1
            // convex=1 infinite=0; port tol=8.33895323907106E-05 closed=1 orientable=1 convex=1 infinite=0 TopAbs_VERTEX
            // vertex (-1.25380479043992 1.69837531712762 24): native tol=8.22582754803915E-05 closed=1 orientable=1
            // convex=1 infinite=0; port tol=8.33895323905996E-05 closed=1 orientable=1 convex=1 infinite=0 volume: native
            // 11.983382171254393, port 12.081751657308622 area: native 90.29047782202016, port 91.63437670603966 centroid:
            // native (0.2692607000819402 2.0564223353853315 6.923279203335257), port (0.25771657745349547
            // 2.027033587822586 7.107334722608578), distance 0.18674420854618015
            "31F1D6DEA2F77017",
            // sections case 5 bspline kind 0 2 sections: the port's own result, checked against its inputs: valid True,
            // its sections 4.710277376051325E-16, 5.4840971920226826E-15 from it, its farthest point 1.5069257657997686
            // from the spine, within the sections' reach 1.8547574680043433
            "ECFDA78DAFC4AA40",
            // sections item 5: the port's outcome, a shape's BRep text: 40 lines, SHA-256 B777F3D4A6CD5242
            "D32C66DCFA0692A9",
            // sections item 5: the port's outcome, a shape's BRep text: 62 lines, SHA-256 F309F34662D815F9
            "EDAFF799350B169D",
            // sections item 5: the port's outcome, a shape's BRep text: 20 lines, SHA-256 A9239849B2CBE1D2
            "FF36F0EAF4911759",
            // sections item 5: the port's outcome, its history: FirstShape 109 lines, SHA-256 9686C7DD4DD3EE55, LastShape
            // 86 lines, SHA-256 C2BFBE7850016EBA; Generated 0.1: 0.2:2,11,17 0.3:7,13,19 0.4:10,16,20 1.1: 1.2:2 1.3:4
            // 1.4:9 1.5:11 1.6:15 1.7:17 2.1:4,9,15,4
            "8C6482606976D2EF",
            // sections item 5: the port's outcome, a shape's BRep text: 210 lines, SHA-256 3B155BCEA9BE2334
            "9B9F959765C71DC9",
            // sections item 5: ends short of the recording's item, after step 829; the arguments' running check 2FA3442C
            "7C17BB48F27E9208");
        int aCase = 0;
        foreach (int i in Tape.Budget(40))
        {
            Tape.Item($"sections item {i}", () =>
            {
                (Wire aSpine, string aKind) = RandomSpine(anOracle, anOracle.Int(0, 2));
                IndexedSet<Shape> aVertices = new(global::Kerf.Engine.Topology.ShapeHasher.Instance);
                global::Kerf.Engine.Topology.Exploration.MapShapes(aSpine, ShapeType.Vertex, aVertices);
                WireCurveAdaptor aC = new(aSpine);
                List<Section> aSections = [];
                int aShape = anOracle.Int(0, 3);
                if (aShape == 0)
                {
                    // a punctual section at the end
                    Frame3D aFrame = StartFrame(aSpine);
                    aSections.Add(new Section(RandomProfile(anOracle, aFrame, anOracle.Real(0.5, 1.5), true).Shape, -1, false, false));
                    aC.D0(aC.LastParameter(), out Point3D anEnd);
                    aSections.Add(new Section(new MakeVertex(anEnd).Vertex(), -1, false, false));
                }
                else
                {
                    // sections along the spine: at its start, at its vertices or between, sometimes off it or tilted
                    int aNb = anOracle.Int(2, 3);
                    for (int k = 0; k < aNb; k++)
                    {
                        double t = k == 0 ? aC.FirstParameter() : aC.FirstParameter() + (aC.LastParameter() - aC.FirstParameter()) * k / (aNb - 1);
                        aC.D1(t, out Point3D aP, out Vector3D aV);
                        bool isOff = aShape == 3;
                        Frame3D aFrame = new(isOff ? aP.Translated(new Vector3D(anOracle.Real(-0.5, 0.5), anOracle.Real(-0.5, 0.5), anOracle.Real(-0.5, 0.5))) : aP,
                                            new Direction3D(isOff ? aV + new Vector3D(anOracle.Real(-0.2, 0.2), anOracle.Real(-0.2, 0.2), 0) * aV.Magnitude : aV));
                        int aVertex = aShape == 2 && k > 0 ? (k == aNb - 1 ? aVertices.Count - 1 : anOracle.Int(0, aVertices.Count - 1)) : -1;
                        aSections.Add(new Section(RandomProfile(anOracle, aFrame, anOracle.Real(0.5, 1.5), true).Shape, aVertex,
                                                  isOff && anOracle.Bool(), isOff && anOracle.Bool()));
                    }
                }
                Run(new Case
                {
                    Name = $"sections case {aCase++} {aKind} kind {aShape} {aSections.Count} sections",
                    Spine = aSpine,
                    Sections = aSections,
                    Mode = anOracle.Int(0, 2) switch { 0 => Mode.Default, 1 => Mode.Frenet, _ => Mode.Discrete },
                    Transition = RandomTransition(anOracle),
                    Solid = anOracle.Bool(),
                });
            }, anOracle, () => [myDifferences]);
        }
        Report("sections");
        Assert.Empty(myDifferences);
    }

    [Fact]
    public void Build123d_sweeps()
    {
        // build123d.NET's sweep (SetMode(isFrenet), SetTransitionMode, Add(wire, false, rotate), Build, MakeSolid), its
        // sweep with a binormal (a fixed frame at the path's start: SetMode(gp_Ax2)), with an auxiliary wire
        // (SetMode(wire, true)), and its twisted extrusion (SetMode(auxSpine, false)).
        var anOracle = new Oracle(output, 20261105);
        int aCase = 0;
        foreach (int i in Tape.Budget(30))
        {
            (Wire aSpine, string aKind) = RandomSpine(anOracle, anOracle.Int(0, 2));
            Frame3D aFrame = StartFrame(aSpine);
            (Shape aProfile, string aProfKind) = RandomProfile(anOracle, aFrame, anOracle.Real(0.3, 1.2), true);
            int aStyle = anOracle.Int(0, 3);
            Case c = new()
            {
                Name = $"build123d case {aCase++} {aKind} {aProfKind} style {aStyle}",
                Spine = aSpine,
                Sections = [new Section(aProfile, -1, false, aStyle == 1)],
                Mode = aStyle switch { 0 => anOracle.Bool() ? Mode.Frenet : Mode.CorrectedFrenet, 1 => Mode.Fixed, _ => Mode.Auxiliary },
                Axe = new Frame3D(aFrame.Location, new Direction3D(anOracle.Real(-1, 1), anOracle.Real(-1, 1), 3)),
                Transition = RandomTransition(anOracle),
                Solid = true,
            };
            if (c.Mode == Mode.Auxiliary)
            {
                Transform3D aT = new Transform3D().WithTranslation(new Vector3D(aFrame.XDirection) * anOracle.Real(2, 5));
                c.Aux = global::Kerf.Engine.Topology.ShapeCasts.Wire(new Transform(aSpine, aT, true).Shape());
                c.Curvilinear = aStyle == 2;
            }
            Run(c);
        }
        Report("build123d");
        Assert.Empty(myDifferences);
    }

    [Fact]
    public void CorrectedFrenet_on_an_offset_free_form_spine_timing()
    {
        // The slow case of unit 5L1's notes: corrected Frenet along an offset B-spline. One representative case, timed on
        // both sides (the Release figure is recorded in decision 932).
        // a twisted B-spline through random points, offset along Z (5L1's slow kind: random offsets of B-splines)
        var anOracle = new Oracle(output, 20261106);
        NCollection_HArray1<Point3D> aPoints = new(1, 6);
        for (int i = 1; i <= 6; i++)
        {
            aPoints.SetValue(i, new Point3D(5.0 * (i - 1), anOracle.Real(-6, 6), anOracle.Real(-3, 3)));
        }
        ApiInterpolate anInt = new(aPoints, false, 1e-7);
        anInt.Perform();
        OffsetCurve3D anOffset = new(anInt.Curve(), 4.0, new Direction3D(0, 0, 1));
        Wire aSpine = Wire(new MakeEdge(anOffset).Edge());
        Frame3D aFrame = StartFrame(aSpine);
        Shape aProfile = Wire(new MakeEdge(new Circle3D(aFrame, 0.8)).Edge());
        (N.TopoDS_Shape[] aNIn, Shape[] aPIn) = Both(aSpine, aProfile);

        var aWatch = Stopwatch.StartNew();
        using var aN = new N.BRepOffsetAPI_MakePipeShell(N.TopoDS.Wire(aNIn[0]));
        aN.SetMode(false);
        aN.Add(aNIn[1]);
        aN.Build();
        double aNative = aWatch.Elapsed.TotalSeconds;
        aWatch.Restart();
        MakePipeShell aP = new(global::Kerf.Engine.Topology.ShapeCasts.Wire(aPIn[0]));
        aP.SetMode(false);
        aP.Add(aPIn[1]);
        aP.Build();
        double aPort = aWatch.Elapsed.TotalSeconds;
        output.WriteLine($"corrected Frenet on an offset B-spline: native {aNative:F2} s, port {aPort:F2} s");
        Assert.Equal(aN.IsDone(), aP.IsDone);
        if (aN.IsDone())
        {
            SameTopology(aN.Shape(), aP.Shape());
        }
    }

    // Plan 3.2's third level (occt-issues.md, the offset curves' CalculateD3; Kerf decision 1487): the sweep's
    // approximation uses the trihedron's derivatives, which OCCT computed from the offset spine's wrong D2 and D3. This
    // offset of a twisted B-spline has cusps where the tube isn't defined (points of both shapes are up to 0.7 from
    // the radius 0.8), so the two approximations differ by up to 0.09 and in area (native 210.5, the port 204.8, 2πrL
    // 198.7): both are valid, with the same topology.
    private void SameTopology(N.TopoDS_Shape theN, in Shape theP)
    {
        Assert.Equal(theN.IsNull(), theP.IsNull);
        string aFile = NewFile();
        File.WriteAllText(aFile, NativeText(theN));
        Assert.True(BrepTools.Read(out Shape aNP, aFile));
        File.Delete(aFile);
        foreach (ShapeType aType in new[] { ShapeType.Face, ShapeType.Edge, ShapeType.Vertex })
        {
            var aNMap = new IndexedSet<Shape>();
            var aPMap = new IndexedSet<Shape>();
            global::Kerf.Engine.Topology.Exploration.MapShapes(aNP, aType, aNMap);
            global::Kerf.Engine.Topology.Exploration.MapShapes(theP, aType, aPMap);
            Assert.Equal(aNMap.Count, aPMap.Count);
        }
        Assert.True(new global::Kerf.Engine.Healing.Checks.Analyzer(aNP).IsValid());
        Assert.True(new global::Kerf.Engine.Healing.Checks.Analyzer(theP).IsValid());
    }
}
