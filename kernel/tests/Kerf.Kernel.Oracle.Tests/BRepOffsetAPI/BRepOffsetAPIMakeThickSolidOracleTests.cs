// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans.Api;
using Kerf.Engine.Collections;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Healing.Upgrade;
using Kerf.Engine.Measurement;
using Kerf.Engine.Offsets;
using Kerf.Engine.Offsets.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using System.Diagnostics;
using System.Globalization;
using System.Text;
using Kerf.Kernel.TestHarness;
using Xunit.Abstractions;
using static Kerf.Engine.Offsets.OffsetMode;
using static Kerf.Geometry.JoinKind;
using static Kerf.Topology.ShapeKind;

namespace Kerf.Kernel.Oracle.Tests;

/// <summary>
/// The 3D offset (unit 7F) against native OCCT: BRepOffsetAPI_MakeOffsetShape (PerformByJoin), BRepOffsetAPI_MakeThickSolid
/// (MakeThickSolidByJoin) and BRepOffset_MakeOffset (the nine-argument Initialize, then MakeOffsetShape), on plan section
/// 3's cases: primitives, Boolean results and data/occ's shapes; both joins, both signs, with and without intersection;
/// thickening of faces and shells; build123d.NET's Hollow, Offset3D, Thicken, OffsetCore and OffsetTopodsFace calls.
/// </summary>
/// <remarks>
/// Both sides read the input from the same BRep text (the port's frozen, as a caller's). Compared: the exception, IsDone
/// and Error(); the result as BRep text (bytes, then the Free column masked, then canonically, rerunning native where it
/// differs to see whether native varies); <c>Generated</c>, <c>Modified</c> and <c>IsDeleted</c> of every vertex, edge and
/// face of the input, as indices of the result's sub-shapes (or canonical keys where the results agree only canonically).
/// The port's input is checked unchanged and its result frozen.
/// </remarks>
public sealed class BRepOffsetAPIMakeThickSolidOracleTests(ITestOutputHelper output)
{
    internal enum Kind { OffsetShape, ThickSolid, MakeOffset }

    internal sealed record Run(string Name, Kind Kind, double Offset, double Tol = 1.0e-7, JoinKind Join = Arc,
                               bool Inter = false, bool Thickening = false, bool RemoveIntEdges = false, int[]? Closing = null,
                               bool ThreeArgs = false);

    internal sealed class Tally
    {
        public int Runs, Done, NotDone, SameError, Identical, FreeMasked, Canonical, NativeVaries, NullResults, Histories,
                   HistoriesSame, HistoriesCanonical, InputsChanged, NotFrozen, NativeVariant, NativeVariesGeometric, NativeInputsChanged;
        public readonly SortedDictionary<string, int> Errors = new(StringComparer.Ordinal);
        public readonly List<string> Differences = [];
        public readonly List<string> HistoryDifferences = [];
        public readonly List<string> Attributed = [];

        // decision 2763's kept walls, and decision 74003's edges and corners, each with every line of the histories that differs,
        // checked exactly (decision 2994)
        public readonly List<string> KeptWalls = [];
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Inputs

    private static Shape Box(double x, double y, double z) => new MakeBox(x, y, z).Shape();

    private static Shape Fuse(in Shape a, in Shape b) => new Fuse(a, b).Shape();

    private static Shape Cut(in Shape a, in Shape b) => new Cut(a, b).Shape();

    private static Shape Unified(in Shape a)
    {
        var aU = new UnifySameDomain(a);
        aU.Build();
        return aU.Shape();
    }

    private static Shape Moved(in Shape theS, double x, double y, double z)
    {
        Transform3D aT = new Transform3D().WithTranslation(new Vector3D(x, y, z));
        return new Transform(theS, aT, true).Shape();
    }

    private static Frame3D Ax(double x, double y, double z) => new(new Point3D(x, y, z), new Direction3D(0, 0, 1));

    private static Shape Prism(double h, params (double X, double Y)[] thePoints)
    {
        var aP = new MakePolygon();
        foreach ((double x, double y) in thePoints)
        {
            aP.Add(new Point3D(x, y, 0));
        }
        aP.Close();
        Face aF = new MakeFace(aP.Wire()).Face();
        return new ApiMakePrism(aF, new Vector3D(0, 0, h)).Shape();
    }

    /// <summary>Solids: primitives and Boolean results.</summary>
    internal static List<(string Name, Shape Shape)> Solids() =>
    [
        ("box 10x20x30", Box(10, 20, 30)),
        ("cube 10", Box(10, 10, 10)),
        ("cylinder r5 h12", new ApiMakeCylinder(5, 12).Shape()),
        ("cone r6 r2 h10", new ApiMakeCone(6, 2, 10).Shape()),
        ("cone r5 r0 h10", new ApiMakeCone(5, 0, 10).Shape()),
        ("sphere r7", new MakeSphere(7).Shape()),
        ("torus 10 3", new MakeTorus(10, 3).Shape()),
        ("L prism", Prism(8, (0, 0), (20, 0), (20, 6), (6, 6), (6, 15), (0, 15))),
        ("hexagon prism", Prism(5, (4, 0), (2, 3.4641016151377544), (-2, 3.4641016151377544), (-4, 0), (-2, -3.4641016151377544),
                                (2, -3.4641016151377544))),
        ("wedge", new MakeWedge(10, 8, 6, 4).Shape()),
        ("L fuse", Unified(Fuse(Box(10, 10, 10), Box(20, 5, 5)))),
        ("stepped fuse", Unified(Fuse(Box(20, 20, 5), Moved(Box(10, 20, 5), 0, 0, 5)))),
        ("box with hole", Cut(Box(20, 20, 8), new ApiMakeCylinder(Ax(10, 10, -1), 4, 10).Shape())),
        ("box with pocket", Cut(Box(20, 20, 10), Moved(Box(10, 10, 10), 5, 5, 4))),
        ("box and cylinder fuse", Fuse(Box(20, 20, 5), new ApiMakeCylinder(Ax(10, 10, 5), 4, 8).Shape())),
        ("cylinder T", Fuse(new ApiMakeCylinder(Ax(0, 0, 0), 3, 20).Shape(),
                            new ApiMakeCylinder(new Frame3D(new Point3D(-10, 0, 10), new Direction3D(1, 0, 0)), 2, 20).Shape())),
        ("box common sphere", new Common(Box(10, 10, 10), new MakeSphere(new Point3D(5, 5, 5), 6.5).Shape()).Shape()),
        ("box minus sphere", Cut(Box(10, 10, 10), new MakeSphere(new Point3D(10, 10, 10), 5).Shape())),
    ];

    /// <summary>Faces and shells to offset and thicken.</summary>
    internal static List<(string Name, Shape Shape)> Sheets()
    {
        Shape aBox = Box(10, 20, 30);
        var aFaces = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(aBox, ShapeKind.Face, aFaces);
        Shape aCyl = new ApiMakeCylinder(5, 12).Shape();
        var aCylFaces = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(aCyl, ShapeKind.Face, aCylFaces);
        Shape aSph = new MakeSphere(new Point3D(0, 0, 0), 6, 0.3, 1.2, 2.0).Shape();
        var aSphFaces = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(aSph, ShapeKind.Face, aSphFaces);
        BrepBuilder aB = new();
        Shell aShell = new();
        aB.MakeShell(ref aShell);
        aB.Add(aShell, aFaces[0]);
        aB.Add(aShell, aFaces[2]);
        aB.Add(aShell, aFaces[4]);
        Shell aShell2 = new();
        aB.MakeShell(ref aShell2);
        for (int i = 1; i <= 5; i++)
        {
            aB.Add(aShell2, aFaces[i - 1]);
        }
        // a B-spline face: a lofted patch
        var aPoles = new NCollection_Array2<Point3D>(1, 4, 1, 4);
        for (int i = 1; i <= 4; i++)
        {
            for (int j = 1; j <= 4; j++)
            {
                aPoles[i, j] = new Point3D(i * 3, j * 3, ((i + j) % 3) * 0.8);
            }
        }
        var aSurf = new PointsToBSplineSurface(aPoles).Surface();
        Face aBsp = new MakeFace(aSurf, 1.0e-7).Face();
        return
        [
            ("planar face", aFaces[0]),
            ("planar face reversed", aFaces[1]),
            ("cylindrical face", aCylFaces[0]),
            ("spherical patch", aSphFaces[0]),
            ("B-spline face", aBsp),
            ("open shell of 3", aShell),
            ("open shell of 5", aShell2),
        ];
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Tests

    [Fact]
    public void Primitives_and_Boolean_results_as_native()
    {
        var aTally = new Tally();
        using var aRun = new ShapeFixOracleRun(output, "offset");
        foreach ((string aName, Shape aShape) in Tape.Budget(Solids()))
        {
            double aD = Diagonal(aShape) * 0.04;
            foreach (Run aCase in SolidRuns(aName, aD))
            {
                Compare(aRun, aTally, aCase, aShape);
            }
        }
        Report(aTally, "primitives and Boolean results", s_keptWallsOfSolids);
    }

    [Fact]
    public void Faces_and_shells_thickened_as_native()
    {
        var aTally = new Tally();
        using var aRun = new ShapeFixOracleRun(output, "offset");
        foreach ((string aName, Shape aShape) in Sheets())
        {
            double aD = Diagonal(aShape) * 0.04;
            foreach (double aSign in new[] { 1.0, -1.0 })
            {
                double d = aSign * aD;
                // build123d.NET's Thicken, OffsetCore and OffsetTopodsFace
                Compare(aRun, aTally, new Run($"{aName} thicken {d:g4}", Kind.MakeOffset, d, 1.0e-5, Intersection, true, true, true), aShape);
                Compare(aRun, aTally, new Run($"{aName} offset core {d:g4}", Kind.MakeOffset, d, 1.0e-5, Intersection, true, false, true), aShape);
                Compare(aRun, aTally, new Run($"{aName} offset face {d:g4}", Kind.MakeOffset, d, 1.0e-5, ThreeArgs: true), aShape);
                // the arc join, thickened and not
                Compare(aRun, aTally, new Run($"{aName} thicken arc {d:g4}", Kind.MakeOffset, d, 1.0e-5, Arc, false, true), aShape);
                Compare(aRun, aTally, new Run($"{aName} offset shape arc {d:g4}", Kind.OffsetShape, d, 1.0e-5, Arc), aShape);
                Compare(aRun, aTally, new Run($"{aName} offset shape inter {d:g4}", Kind.OffsetShape, d, 1.0e-5, Intersection), aShape);
            }
        }
        Report(aTally, "faces and shells", s_keptWallsOfSheets);
    }

    [Fact]
    public void Data_occ_shapes_as_native()
    {
        var aTally = new Tally();
        using var aRun = new ShapeFixOracleRun(output, "offset");
        string aDir = Path.Combine(ShapeFixOracleRun.Metadata("OcctSourceDir"), "data", "occ");
        var aWatch = Stopwatch.StartNew();
        foreach (string aFile in Tape.Budget(Directory.GetFiles(aDir, "*.brep").Order(StringComparer.Ordinal), isSpread: true))
        {
            if (new FileInfo(aFile).Length > 300_000)
            {
                continue;
            }
            Assert.True(BrepTools.Read(out Shape aShape, aFile));
            if (aShape.IsDefault || !new Explorer(aShape, ShapeKind.Face).More())
            {
                continue;
            }
            string aName = Path.GetFileNameWithoutExtension(aFile);
            double aD = Diagonal(aShape) * 0.02;
            bool isSolid = new Explorer(aShape, ShapeKind.Solid).More();
            foreach (double aSign in new[] { 1.0, -1.0 })
            {
                double d = aSign * aD;
                foreach (JoinKind aJoin in new[] { Arc, Intersection })
                {
                    Compare(aRun, aTally, new Run($"{aName} offset {aJoin} {d:g4}", Kind.OffsetShape, d, 1.0e-7, aJoin), aShape);
                }
                if (isSolid)
                {
                    Compare(aRun, aTally, new Run($"{aName} hollow arc {d:g4}", Kind.ThickSolid, d, 1.0e-4, Arc, true, Closing: [1]), aShape);
                    Compare(aRun, aTally, new Run($"{aName} hollow inter {d:g4}", Kind.ThickSolid, d, 1.0e-4, Intersection, true, Closing: [1]), aShape);
                    Compare(aRun, aTally, new Run($"{aName} offset3d inter {d:g4}", Kind.ThickSolid, d, 1.0e-4, Intersection, true, RemoveIntEdges: true, Closing: []), aShape);
                }
                else
                {
                    Compare(aRun, aTally, new Run($"{aName} thicken {d:g4}", Kind.MakeOffset, d, 1.0e-5, Intersection, true, true, true), aShape);
                }
            }
        }
        output.WriteLine($"time {aWatch.Elapsed.TotalSeconds:F0} s");
        Report(aTally, "data/occ shapes up to 300 kB");
    }

    internal static IEnumerable<Run> SolidRuns(string theName, double theD)
    {
        foreach (double aSign in new[] { 1.0, -1.0 })
        {
            double d = aSign * theD;
            foreach (JoinKind aJoin in new[] { Arc, Intersection })
            {
                string j = aJoin == Arc ? "arc" : "inter";
                yield return new Run($"{theName} offset {j} {d:g4}", Kind.OffsetShape, d, 1.0e-7, aJoin);
                yield return new Run($"{theName} offset {j} complete {d:g4}", Kind.OffsetShape, d, 1.0e-7, aJoin, true, RemoveIntEdges: true);
                // build123d.NET's Hollow (one opening) and Offset3D (no opening, remove the internal edges)
                yield return new Run($"{theName} hollow {j} {d:g4}", Kind.ThickSolid, d, 1.0e-4, aJoin, true, Closing: [1]);
                yield return new Run($"{theName} hollow2 {j} {d:g4}", Kind.ThickSolid, d, 1.0e-4, aJoin, true, Closing: [1, 2]);
                yield return new Run($"{theName} offset3d {j} {d:g4}", Kind.ThickSolid, d, 1.0e-4, aJoin, true, RemoveIntEdges: true, Closing: []);
                yield return new Run($"{theName} thick {j} no inter {d:g4}", Kind.ThickSolid, d, 1.0e-7, aJoin, false, Closing: [2]);
            }
        }
    }

    private static double Diagonal(in Shape theShape)
    {
        Box aBox = new();
        Bounds.Add(theShape, ref aBox);
        return Math.Sqrt(aBox.SquareExtent());
    }

    // ---------------------------------------------------------------------------------------------------------------
    // One comparison

    internal sealed record Outcome(string? Error, string Status, string? Text, string History, Shape? PortResult);

    internal void Compare(ShapeFixOracleRun theRun, Tally theTally, Run theCase, Shape theInput)
    {
        string aWhat = $"{theCase.Name} [{theCase.Kind} {theCase.Join} inter={theCase.Inter} thick={theCase.Thickening}]";
        if (theRun.Read(Native(theRun, theInput)) is not (N.TopoDS_Shape aNIn, Shape aPIn))
        {
            return;
        }
        theTally.Runs++;
        string aPInText = theRun.PortText(aPIn);

        string aNInText = theRun.NativeText(aNIn);
        Outcome aN = RunNative(theRun, theCase, aNIn);
        if (theRun.NativeText(aNIn) != aNInText)
        {
            theTally.NativeInputsChanged++;
        }
        Outcome aP = RunPort(theRun, theCase, aPIn);

        if (theRun.PortText(aPIn) != aPInText)
        {
            theTally.InputsChanged++;
            theTally.Differences.Add($"{aWhat}: the port's input changed");
        }
        if (aP.PortResult is Shape aPR && !aPR.IsDefault && !aPR.TShape()!.IsFrozen)
        {
            theTally.NotFrozen++;
            theTally.Differences.Add($"{aWhat}: the port's result isn't frozen");
        }
        if (aN.Error is not null || aP.Error is not null)
        {
            if (aN.Error == aP.Error || (aN.Error, aP.Error) is ("OSD_Exception_ACCESS_VIOLATION", "NullReferenceException"))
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
            theTally.Differences.Add($"{aWhat}: native {aN.Status}, port {aP.Status}");
            return;
        }
        if (aN.Text is null || aP.Text is null)
        {
            theTally.NotDone++;
            if ((aN.Text is null) != (aP.Text is null))
            {
                theTally.Differences.Add($"{aWhat}: native result {(aN.Text is null ? "none" : "present")}, port {(aP.Text is null ? "none" : "present")}");
            }
            return;
        }
        theTally.Done++;
        if (aN.Text.Length == 0)
        {
            theTally.NullResults++;
        }
        BRepTextDiff aDiff = BRepTextComparison.Compare(aN.Text, aP.Text);
        bool isSameMap = true;
        if (aDiff.IsIdentical)
        {
            theTally.Identical++;
        }
        else if (aDiff.IsIdenticalMaskingFree)
        {
            theTally.FreeMasked++;
        }
        else
        {
            isSameMap = false;
            Shape aNResP = BooleanOracleTests.ReadPort(aN.Text), aPResP = BooleanOracleTests.ReadPort(aP.Text);
            CanonicalComparison aCanon = CanonicalShapeComparer.Compare(aNResP, aPResP, new CanonicalOptions { CheckValidity = false });
            if (aCanon.IsIdentical)
            {
                theTally.Canonical++;
            }
            else
            {
                // native's other runs: where native varies (its maps keyed by address), the port's result is compared
                // with each variant, then geometrically
                bool isNativeVarying = false, isVariant = false, isGeometricVariant = false;
                var aVolumes = new SortedSet<string>(StringComparer.Ordinal);
                for (int k = 0; k < 8 && !isVariant; k++)
                {
                    Outcome aN2 = RunNative(theRun, theCase, theRun.Read(Native(theRun, theInput))!.Value.N);
                    if (aN2.Text == aN.Text)
                    {
                        continue;
                    }
                    isNativeVarying = true;
                    if (aN2.Text is not null && aN2.Status == aP.Status)
                    {
                        BRepTextDiff aDiff2 = BRepTextComparison.Compare(aN2.Text, aP.Text);
                        Shape aN2ResP = BooleanOracleTests.ReadPort(aN2.Text);
                        CanonicalComparison aCanon2 = CanonicalShapeComparer.Compare(aN2ResP, aPResP, new CanonicalOptions { CheckValidity = false });
                        isVariant = aDiff2.IsIdenticalMaskingFree || aCanon2.IsIdentical;
                        isGeometricVariant |= Geometric(aN2ResP, aPResP, aCanon2) is null;
                        aVolumes.Add(Geometric(aN2ResP, aPResP, aCanon2) ?? "same");
                    }
                }
                if (isNativeVarying)
                {
                    theTally.NativeVaries++;
                }
                if (isVariant)
                {
                    theTally.NativeVariant++;
                    return;
                }
                if (isNativeVarying && (isGeometricVariant || Geometric(aNResP, aPResP, aCanon) is null))
                {
                    theTally.NativeVariesGeometric++;
                    theTally.Attributed.Add($"{aWhat}: native varies; the port's result is geometrically native's");
                    return;
                }
                theTally.Differences.Add($"{aWhat}: {aDiff}; canonically {aCanon}{(isNativeVarying ? " (native varies; geometrically: " + Geometric(aNResP, aPResP, aCanon) + "; native's variants: " + string.Join(" | ", aVolumes) + ")" : "")}");
                return;
            }
        }
        // the histories
        theTally.Histories++;
        if (isSameMap)
        {
            if (aN.History == aP.History)
            {
                theTally.HistoriesSame++;
            }
            else if ((KeptWalls(aN.History, aP.History)
                      ?? OffsetRecordTruth.Named(aN.History, aP.History, aP.History, [aPIn], aP.PortResult!.Value, theCase.Offset)) is { } aNamed)
            {
                theTally.KeptWalls.Add($"{aWhat}: {aNamed}");
            }
            else
            {
                theTally.HistoryDifferences.Add($"{aWhat}: histories differ: {DeterminismHarness.FirstDifference(aN.History, aP.History)}");
            }
            return;
        }
        string aNKeyed = Keyed(aN.History, BooleanOracleTests.ReadPort(aN.Text));
        string aPKeyed = Keyed(aP.History, BooleanOracleTests.ReadPort(aP.Text));
        if (aNKeyed == aPKeyed)
        {
            theTally.HistoriesCanonical++;
        }
        else if ((KeptWalls(aNKeyed, aPKeyed)
                  ?? OffsetRecordTruth.Named(aNKeyed, aPKeyed, aP.History, [aPIn], aP.PortResult!.Value, theCase.Offset)) is { } aNamed)
        {
            theTally.KeptWalls.Add($"{aWhat}: canonically {aNamed}");
        }
        else
        {
            theTally.HistoryDifferences.Add($"{aWhat}: histories differ canonically: {DeterminismHarness.FirstDifference(aNKeyed, aPKeyed)}");
        }
    }

    internal const string KeptWallsCause = "decision 2763 (816b95c18..8a924d7cc): the offset's history names the caller's faces it keeps as walls";

    // Decision 2763's kept walls (KeptWalls), each listed by the hash of its whole text (KnownDifferences), the words beside
    // it: every history line that differs, native's and the port's
    private static readonly Dictionary<string, string> s_keptWallsOfSolids = new(StringComparer.Ordinal)
    {
        // box 10x20x30 hollow arc 1.497 [ThickSolid Arc inter=True thick=False]: canonically the kept walls named modified
        // (decision 2763): line 2: '5:G[2E389B917218DC85464C6EBC71D455E9]M[]' /
        // '5:G[2E389B917218DC85464C6EBC71D455E9]M[DC0F7E7C2B61485E706E86C169DE4651]'; line 3:
        // '6:G[CAE44CD50269B923A59A785C43884838]M[]' /
        // '6:G[CAE44CD50269B923A59A785C43884838]M[V00000000000000000000000000000000403E000000000000r]'; line 4:
        // '7:G[48B792B42BCA66D329F88A2287158D75]M[]' /
        // '7:G[48B792B42BCA66D329F88A2287158D75]M[V000000000000000000000000000000000000000000000000]'; line 5:
        // '8:G[8ED17053D46ED662876603B342AFC00Br]M[]' /
        // '8:G[8ED17053D46ED662876603B342AFC00Br]M[1F099675AD46F674D6924510B1E5E7F1]'; line 6:
        // '9:G[C3C6FB65DE8AA547A2DB4B6889ECBE3D]M[]' /
        // '9:G[C3C6FB65DE8AA547A2DB4B6889ECBE3D]M[V00000000000000004034000000000000403E000000000000r]'; line 7:
        // '10:G[EA1ADE6B43E4AE8DF8166254BD17A45C]M[]' /
        // '10:G[EA1ADE6B43E4AE8DF8166254BD17A45C]M[A11554D4A40F93F5DE320872D8FF18A7r]'; line 8:
        // '11:G[E105DD47DC69EA0E57845925D008EBC3]M[]' /
        // '11:G[E105DD47DC69EA0E57845925D008EBC3]M[V000000000000000040340000000000000000000000000000r]'; line 9:
        // '12:G[940BE3596FD08B824D4626FD61892D92r]M[]' /
        // '12:G[940BE3596FD08B824D4626FD61892D92r]M[302CE11D6805438A5233152E83B29143r]'; line 19:
        // '23:G[5013999FCEC0CD5C224EBF149B5A1B3B]M[]' /
        // '23:G[5013999FCEC0CD5C224EBF149B5A1B3B]M[A227908D4692B4D1A2F8A87446293CA0r]'; line 20:
        // '25:G[3C2813B6236907AA039497086DDA8D39r]M[]' /
        // '25:G[3C2813B6236907AA039497086DDA8D39r]M[7890200753A4581940DA25A5B052DC4A]'; line 21:
        // '26:G[7D443313D251E5BE6B38BEEB232135CC]M[]' /
        // '26:G[7D443313D251E5BE6B38BEEB232135CC]M[69E99B306BF5E99110B2044BFB2C8457r]'; line 22:
        // '27:G[03AE304CDC9554A4CC86317EC375920Fr]M[]' /
        // '27:G[03AE304CDC9554A4CC86317EC375920Fr]M[97384356F21F660261C6351C6E01F289]'; line 23:
        // '29:G[7C7052743BF3854376EF7B836B3A2C14]M[]' /
        // '29:G[7C7052743BF3854376EF7B836B3A2C14]M[98A54AF19F73F0F637701464AF937736r]'; line 24:
        // '30:G[C433BBF49592FBCEEFB98E326A1F4B5Fr]M[]' /
        // '30:G[C433BBF49592FBCEEFB98E326A1F4B5Fr]M[3A135F69344ED998A83DDD10C363F860]'; line 25:
        // '31:G[224029B3C6E4EDDE6EFDB361253EF6E1]M[]' /
        // '31:G[224029B3C6E4EDDE6EFDB361253EF6E1]M[0A18C227DDADB72B1F8EAE84E7EBE3EEr]'; line 26:
        // '33:G[3E6FF337E09CD6031F8D62807994B5A4r]M[]' /
        // '33:G[3E6FF337E09CD6031F8D62807994B5A4r]M[934329F24B558E342C9FFDAC7D866E17]'
        ["A48AC25BADF1D505"] = KeptWallsCause,
        // box 10x20x30 hollow inter -1.497 [ThickSolid Intersection inter=True thick=False]: the kept walls named modified
        // (decision 2763): line 2: '5:G[41r]M[]' / '5:G[41r]M[19]'; line 3: '6:G[42]M[]' / '6:G[42]M[18r]'; line 4:
        // '7:G[40r]M[]' / '7:G[40r]M[16]'; line 5: '8:G[43]M[]' / '8:G[43]M[32]'; line 6: '9:G[38r]M[]' / '9:G[38r]M[25r]';
        // line 7: '10:G[36]M[]' / '10:G[36]M[26r]'; line 8: '11:G[37]M[]' / '11:G[37]M[23r]'; line 9: '12:G[39r]M[]' /
        // '12:G[39r]M[29r]'; line 19: '23:G[54]M[]' / '23:G[54]M[13r]'; line 20: '25:G[57r]M[]' / '25:G[57r]M[15]'; line 21:
        // '26:G[56]M[]' / '26:G[56]M[17r]'; line 22: '27:G[58r]M[]' / '27:G[58r]M[20]'; line 23: '29:G[61r]M[]' /
        // '29:G[61r]M[22r]'; line 24: '30:G[60]M[]' / '30:G[60]M[24]'; line 25: '31:G[62]M[]' / '31:G[62]M[27r]'; line 26:
        // '33:G[64r]M[]' / '33:G[64r]M[30]'
        ["19D6C170720FA448"] = KeptWallsCause,
        // box 10x20x30 hollow inter 1.497 [ThickSolid Intersection inter=True thick=False]: the kept walls named modified
        // (decision 2763): line 2: '5:G[36r]M[]' / '5:G[36r]M[19]'; line 3: '6:G[38]M[]' / '6:G[38]M[18r]'; line 4:
        // '7:G[37r]M[]' / '7:G[37r]M[16]'; line 5: '8:G[43]M[]' / '8:G[43]M[32]'; line 6: '9:G[42r]M[]' / '9:G[42r]M[25r]';
        // line 7: '10:G[41]M[]' / '10:G[41]M[26r]'; line 8: '11:G[40]M[]' / '11:G[40]M[23r]'; line 9: '12:G[39r]M[]' /
        // '12:G[39r]M[29r]'; line 19: '23:G[54]M[]' / '23:G[54]M[13r]'; line 20: '25:G[57r]M[]' / '25:G[57r]M[15]'; line 21:
        // '26:G[56]M[]' / '26:G[56]M[17r]'; line 22: '27:G[58r]M[]' / '27:G[58r]M[20]'; line 23: '29:G[61r]M[]' /
        // '29:G[61r]M[22r]'; line 24: '30:G[60]M[]' / '30:G[60]M[24]'; line 25: '31:G[62]M[]' / '31:G[62]M[27r]'; line 26:
        // '33:G[64r]M[]' / '33:G[64r]M[30]'
        ["CA54B496A316F34D"] = KeptWallsCause,
        // box 10x20x30 hollow2 arc 1.497 [ThickSolid Arc inter=True thick=False]: the kept walls named modified (decision
        // 2763): line 2: '5:G[39]M[]' / '5:G[39]M[26]'; line 3: '6:G[37]M[]' / '6:G[37]M[25r]'; line 4: '7:G[41]M[]' /
        // '7:G[41]M[16]'; line 5: '8:G[34r]M[]' / '8:G[34r]M[29]'; line 6: '9:G[49]M[]' / '9:G[49]M[11r]'; line 7:
        // '10:G[47]M[]' / '10:G[47]M[12r]'; line 8: '11:G[45]M[]' / '11:G[45]M[7r]'; line 9: '12:G[43r]M[]' /
        // '12:G[43r]M[15r]'; line 11: '15:G[56r]M[]' / '15:G[56r]M[22r]'; line 12: '16:G[63r]M[]' / '16:G[63r]M[23]'; line 13:
        // '17:G[64r]M[]' / '17:G[64r]M[18r]'; line 14: '18:G[60]M[]' / '18:G[60]M[30r]'; line 15: '19:G[72r]M[]' /
        // '19:G[72r]M[9]'; line 16: '20:G[70r]M[]' / '20:G[70r]M[8]'; line 17: '21:G[68r]M[]' / '21:G[68r]M[6]'; line 18:
        // '22:G[66]M[]' / '22:G[66]M[17]'; line 19: '23:G[50]M[]' / '23:G[50]M[20r]'; line 20: '25:G[73r]M[]' /
        // '25:G[73r]M[19]'; line 21: '26:G[76]M[]' / '26:G[76]M[24r]'; line 22: '27:G[85r]M[]' / '27:G[85r]M[3]'; line 23:
        // '29:G[88]M[]' / '29:G[88]M[5r]'; line 24: '30:G[82r]M[]' / '30:G[82r]M[10]'; line 25: '31:G[91]M[]' /
        // '31:G[91]M[13r]'; line 26: '33:G[79r]M[]' / '33:G[79r]M[27]'
        ["5D73516C31715795"] = KeptWallsCause,
        // box 10x20x30 hollow2 inter -1.497 [ThickSolid Intersection inter=True thick=False]: the kept walls named modified
        // (decision 2763): line 2: '5:G[48r]M[]' / '5:G[48r]M[26]'; line 3: '6:G[47]M[]' / '6:G[47]M[25r]'; line 4:
        // '7:G[45r]M[]' / '7:G[45r]M[16]'; line 5: '8:G[56]M[]' / '8:G[56]M[29]'; line 6: '9:G[54r]M[]' / '9:G[54r]M[11r]';
        // line 7: '10:G[52]M[]' / '10:G[52]M[12r]'; line 8: '11:G[53]M[]' / '11:G[53]M[7r]'; line 9: '12:G[55r]M[]' /
        // '12:G[55r]M[15r]'; line 11: '15:G[39r]M[]' / '15:G[39r]M[22r]'; line 12: '16:G[40r]M[]' / '16:G[40r]M[23]'; line 13:
        // '17:G[38r]M[]' / '17:G[38r]M[18r]'; line 14: '18:G[41]M[]' / '18:G[41]M[30r]'; line 15: '19:G[36r]M[]' /
        // '19:G[36r]M[9]'; line 16: '20:G[34]M[]' / '20:G[34]M[8]'; line 17: '21:G[35]M[]' / '21:G[35]M[6]'; line 18:
        // '22:G[37r]M[]' / '22:G[37r]M[17]'; line 19: '23:G[42]M[]' / '23:G[42]M[20r]'; line 20: '25:G[44r]M[]' /
        // '25:G[44r]M[19]'; line 21: '26:G[46]M[]' / '26:G[46]M[24r]'; line 22: '27:G[57r]M[]' / '27:G[57r]M[3]'; line 23:
        // '29:G[59r]M[]' / '29:G[59r]M[5r]'; line 24: '30:G[60]M[]' / '30:G[60]M[10]'; line 25: '31:G[61]M[]' /
        // '31:G[61]M[13r]'; line 26: '33:G[63r]M[]' / '33:G[63r]M[27]'
        ["74700CD6EFA8609F"] = KeptWallsCause,
        // box 10x20x30 hollow2 inter 1.497 [ThickSolid Intersection inter=True thick=False]: the kept walls named modified
        // (decision 2763): line 2: '5:G[48r]M[]' / '5:G[48r]M[26]'; line 3: '6:G[47]M[]' / '6:G[47]M[25r]'; line 4:
        // '7:G[45r]M[]' / '7:G[45r]M[16]'; line 5: '8:G[56]M[]' / '8:G[56]M[29]'; line 6: '9:G[55r]M[]' / '9:G[55r]M[11r]';
        // line 7: '10:G[54]M[]' / '10:G[54]M[12r]'; line 8: '11:G[53]M[]' / '11:G[53]M[7r]'; line 9: '12:G[52r]M[]' /
        // '12:G[52r]M[15r]'; line 11: '15:G[34r]M[]' / '15:G[34r]M[22r]'; line 12: '16:G[36r]M[]' / '16:G[36r]M[23]'; line 13:
        // '17:G[35r]M[]' / '17:G[35r]M[18r]'; line 14: '18:G[41]M[]' / '18:G[41]M[30r]'; line 15: '19:G[40r]M[]' /
        // '19:G[40r]M[9]'; line 16: '20:G[39]M[]' / '20:G[39]M[8]'; line 17: '21:G[38]M[]' / '21:G[38]M[6]'; line 18:
        // '22:G[37r]M[]' / '22:G[37r]M[17]'; line 19: '23:G[42]M[]' / '23:G[42]M[20r]'; line 20: '25:G[44r]M[]' /
        // '25:G[44r]M[19]'; line 21: '26:G[46]M[]' / '26:G[46]M[24r]'; line 22: '27:G[57r]M[]' / '27:G[57r]M[3]'; line 23:
        // '29:G[59r]M[]' / '29:G[59r]M[5r]'; line 24: '30:G[60]M[]' / '30:G[60]M[10]'; line 25: '31:G[61]M[]' /
        // '31:G[61]M[13r]'; line 26: '33:G[63r]M[]' / '33:G[63r]M[27]'
        ["AC9DBD6F0B0FCBF0"] = KeptWallsCause,
        // box 10x20x30 thick arc no inter 1.497 [ThickSolid Arc inter=False thick=False]: canonically the kept walls named
        // modified (decision 2763): line 11: '15:G[4A8D0E23864CB0C9A3B8C211A4D6197Dr]M[]' /
        // '15:G[4A8D0E23864CB0C9A3B8C211A4D6197Dr]M[1726CFEB9B2C3114950CEB56B47BA2A5r]'; line 12:
        // '16:G[3550154A9A86BBEA8FF4AF4231B92072r]M[]' /
        // '16:G[3550154A9A86BBEA8FF4AF4231B92072r]M[V40240000000000000000000000000000403E000000000000]'; line 13:
        // '17:G[A90F8C265887E822CCF1E0147A11CA87r]M[]' /
        // '17:G[A90F8C265887E822CCF1E0147A11CA87r]M[V402400000000000000000000000000000000000000000000r]'; line 14:
        // '18:G[986BFC1A388828C030274A6D36F9A1ED]M[]' /
        // '18:G[986BFC1A388828C030274A6D36F9A1ED]M[4107A7E9EF9F606D927590F17CF4AC18r]'; line 15:
        // '19:G[859F426B21FD1A0C607255CE47C3572Cr]M[]' /
        // '19:G[859F426B21FD1A0C607255CE47C3572Cr]M[V40240000000000004034000000000000403E000000000000]'; line 16:
        // '20:G[0E503B55E4237B523D2F006DC13FF7F2r]M[]' /
        // '20:G[0E503B55E4237B523D2F006DC13FF7F2r]M[349AF957CC04806D4C014F6BE7CA56C1]'; line 17:
        // '21:G[317A0EE70803CBC5D95074983CAFBB85r]M[]' /
        // '21:G[317A0EE70803CBC5D95074983CAFBB85r]M[V402400000000000040340000000000000000000000000000]'; line 18:
        // '22:G[ACF73BB87F9EE1558CA5C48EE8CCE5A6]M[]' /
        // '22:G[ACF73BB87F9EE1558CA5C48EE8CCE5A6]M[6E37992896F96C1ACE99ACC5427AFD6C]'; line 19:
        // '23:G[5013999FCEC0CD5C224EBF149B5A1B3B]M[]' /
        // '23:G[5013999FCEC0CD5C224EBF149B5A1B3B]M[A227908D4692B4D1A2F8A87446293CA0r]'; line 20:
        // '25:G[3C2813B6236907AA039497086DDA8D39r]M[]' /
        // '25:G[3C2813B6236907AA039497086DDA8D39r]M[7890200753A4581940DA25A5B052DC4A]'; line 21:
        // '26:G[7D443313D251E5BE6B38BEEB232135CC]M[]' /
        // '26:G[7D443313D251E5BE6B38BEEB232135CC]M[69E99B306BF5E99110B2044BFB2C8457r]'; line 22:
        // '27:G[03AE304CDC9554A4CC86317EC375920Fr]M[]' /
        // '27:G[03AE304CDC9554A4CC86317EC375920Fr]M[97384356F21F660261C6351C6E01F289]'; line 23:
        // '29:G[7C7052743BF3854376EF7B836B3A2C14]M[]' /
        // '29:G[7C7052743BF3854376EF7B836B3A2C14]M[98A54AF19F73F0F637701464AF937736r]'; line 24:
        // '30:G[C433BBF49592FBCEEFB98E326A1F4B5Fr]M[]' /
        // '30:G[C433BBF49592FBCEEFB98E326A1F4B5Fr]M[3A135F69344ED998A83DDD10C363F860]'; line 25:
        // '31:G[224029B3C6E4EDDE6EFDB361253EF6E1]M[]' /
        // '31:G[224029B3C6E4EDDE6EFDB361253EF6E1]M[0A18C227DDADB72B1F8EAE84E7EBE3EEr]'; line 26:
        // '33:G[3E6FF337E09CD6031F8D62807994B5A4r]M[]' /
        // '33:G[3E6FF337E09CD6031F8D62807994B5A4r]M[934329F24B558E342C9FFDAC7D866E17]'
        ["51E77E333C2E2670"] = KeptWallsCause,
        // box 10x20x30 thick inter no inter -1.497 [ThickSolid Intersection inter=False thick=False]: the kept walls named
        // modified (decision 2763): line 11: '15:G[41r]M[]' / '15:G[41r]M[17r]'; line 12: '16:G[42r]M[]' / '16:G[42r]M[18]';
        // line 13: '17:G[40r]M[]' / '17:G[40r]M[16r]'; line 14: '18:G[43r]M[]' / '18:G[43r]M[32r]'; line 15: '19:G[38r]M[]' /
        // '19:G[38r]M[25]'; line 16: '20:G[36r]M[]' / '20:G[36r]M[24]'; line 17: '21:G[37r]M[]' / '21:G[37r]M[23]'; line 18:
        // '22:G[39r]M[]' / '22:G[39r]M[29]'; line 19: '23:G[54]M[]' / '23:G[54]M[13r]'; line 20: '25:G[56r]M[]' /
        // '25:G[56r]M[15]'; line 21: '26:G[57]M[]' / '26:G[57]M[19r]'; line 22: '27:G[58r]M[]' / '27:G[58r]M[20]'; line 23:
        // '29:G[60r]M[]' / '29:G[60r]M[22r]'; line 24: '30:G[61]M[]' / '30:G[61]M[26]'; line 25: '31:G[62]M[]' /
        // '31:G[62]M[27r]'; line 26: '33:G[64r]M[]' / '33:G[64r]M[30]'
        ["C3A066AA11BF6F16"] = KeptWallsCause,
        // box 10x20x30 thick inter no inter 1.497 [ThickSolid Intersection inter=False thick=False]: the kept walls named
        // modified (decision 2763): line 11: '15:G[36r]M[]' / '15:G[36r]M[17r]'; line 12: '16:G[38r]M[]' / '16:G[38r]M[18]';
        // line 13: '17:G[37r]M[]' / '17:G[37r]M[16r]'; line 14: '18:G[43r]M[]' / '18:G[43r]M[32r]'; line 15: '19:G[42r]M[]' /
        // '19:G[42r]M[25]'; line 16: '20:G[41r]M[]' / '20:G[41r]M[24]'; line 17: '21:G[40r]M[]' / '21:G[40r]M[23]'; line 18:
        // '22:G[39r]M[]' / '22:G[39r]M[29]'; line 19: '23:G[54]M[]' / '23:G[54]M[13r]'; line 20: '25:G[56r]M[]' /
        // '25:G[56r]M[15]'; line 21: '26:G[57]M[]' / '26:G[57]M[19r]'; line 22: '27:G[58r]M[]' / '27:G[58r]M[20]'; line 23:
        // '29:G[60r]M[]' / '29:G[60r]M[22r]'; line 24: '30:G[61]M[]' / '30:G[61]M[26]'; line 25: '31:G[62]M[]' /
        // '31:G[62]M[27r]'; line 26: '33:G[64r]M[]' / '33:G[64r]M[30]'
        ["F4BDD4D179BEB2EF"] = KeptWallsCause,
        // cube 10 hollow arc 0.6928 [ThickSolid Arc inter=True thick=False]: canonically the kept walls named modified
        // (decision 2763): line 2: '5:G[7F80E5F29A896AD7D7FBA308B60E9F59]M[]' /
        // '5:G[7F80E5F29A896AD7D7FBA308B60E9F59]M[2DDF096D08B978BD45DD714E336B7604]'; line 3:
        // '6:G[3EB18432D4E2FB1B949F81BCB359B64A]M[]' /
        // '6:G[3EB18432D4E2FB1B949F81BCB359B64A]M[V000000000000000000000000000000004024000000000000r]'; line 4:
        // '7:G[35502B5696D303CD02272534C1A4F69B]M[]' /
        // '7:G[35502B5696D303CD02272534C1A4F69B]M[V000000000000000000000000000000000000000000000000]'; line 5:
        // '8:G[43A5142095AE2BD7E8AEA0047C81F3AFr]M[]' /
        // '8:G[43A5142095AE2BD7E8AEA0047C81F3AFr]M[DFED15C7C1442E26688E1C3D78A67AD6]'; line 6:
        // '9:G[9EF267C4AC85AED3CFC9A9886A495D49]M[]' /
        // '9:G[9EF267C4AC85AED3CFC9A9886A495D49]M[V000000000000000040240000000000004024000000000000r]'; line 7:
        // '10:G[CDE3CA11D2334FC47F4104E569636E90]M[]' /
        // '10:G[CDE3CA11D2334FC47F4104E569636E90]M[9549826923BFF8B2650F8432205F8794r]'; line 8:
        // '11:G[C7BCBBD1C575FC4054630C6F5B4734B9]M[]' /
        // '11:G[C7BCBBD1C575FC4054630C6F5B4734B9]M[V000000000000000040240000000000000000000000000000r]'; line 9:
        // '12:G[E330505377E9CF78B655F4121F3D3DD3r]M[]' /
        // '12:G[E330505377E9CF78B655F4121F3D3DD3r]M[E63E666D014CF8D3254D1B262FAFD0F0r]'; line 19:
        // '23:G[519E2EC0E931E6ABD175BA06A8AF8CB5]M[]' /
        // '23:G[519E2EC0E931E6ABD175BA06A8AF8CB5]M[E7CF25F01EA52E440BE10514090ECD7Fr]'; line 20:
        // '25:G[FAEAB5F38F63FBF9247E98FA05C48056r]M[]' /
        // '25:G[FAEAB5F38F63FBF9247E98FA05C48056r]M[7890200753A4581940DA25A5B052DC4A]'; line 21:
        // '26:G[A6F4C34A8FB2DE0FF4117E96C9363A28]M[]' /
        // '26:G[A6F4C34A8FB2DE0FF4117E96C9363A28]M[B056AC00175239EEB6D2D3E916DEE852r]'; line 22:
        // '27:G[30CCFC7AC6443E9790C14D0155250EBEr]M[]' /
        // '27:G[30CCFC7AC6443E9790C14D0155250EBEr]M[BD9D89D14A374A907C6F71DC9F36CEFC]'; line 23:
        // '29:G[D0D46FCBD15744DECD3131CB7F333B0D]M[]' /
        // '29:G[D0D46FCBD15744DECD3131CB7F333B0D]M[D2D4A59AE7E5797F7255FE910E06F68Fr]'; line 24:
        // '30:G[595351225B6095CF7377A98EC45FAA8Dr]M[]' /
        // '30:G[595351225B6095CF7377A98EC45FAA8Dr]M[65A6D2EA3DFA9FA36AE9E3C97430DB40]'; line 25:
        // '31:G[B4078C5ED23A8384542E19F12CA2AF2D]M[]' /
        // '31:G[B4078C5ED23A8384542E19F12CA2AF2D]M[B38A1123BB252A9D455758FD83EC88F7r]'; line 26:
        // '33:G[FB2587C3C15363CAC394E6BC4D8B3835r]M[]' /
        // '33:G[FB2587C3C15363CAC394E6BC4D8B3835r]M[D3EE35547F64C4C33AD7AD2645D1152F]'
        ["F4EC2C7CA4C3DD9A"] = KeptWallsCause,
        // cube 10 hollow inter -0.6928 [ThickSolid Intersection inter=True thick=False]: the kept walls named modified
        // (decision 2763): line 2: '5:G[41r]M[]' / '5:G[41r]M[19]'; line 3: '6:G[42]M[]' / '6:G[42]M[18r]'; line 4:
        // '7:G[40r]M[]' / '7:G[40r]M[16]'; line 5: '8:G[43]M[]' / '8:G[43]M[32]'; line 6: '9:G[38r]M[]' / '9:G[38r]M[25r]';
        // line 7: '10:G[36]M[]' / '10:G[36]M[26r]'; line 8: '11:G[37]M[]' / '11:G[37]M[23r]'; line 9: '12:G[39r]M[]' /
        // '12:G[39r]M[29r]'; line 19: '23:G[54]M[]' / '23:G[54]M[13r]'; line 20: '25:G[57r]M[]' / '25:G[57r]M[15]'; line 21:
        // '26:G[56]M[]' / '26:G[56]M[17r]'; line 22: '27:G[58r]M[]' / '27:G[58r]M[20]'; line 23: '29:G[61r]M[]' /
        // '29:G[61r]M[22r]'; line 24: '30:G[60]M[]' / '30:G[60]M[24]'; line 25: '31:G[62]M[]' / '31:G[62]M[27r]'; line 26:
        // '33:G[64r]M[]' / '33:G[64r]M[30]'
        ["32613617F3319155"] = KeptWallsCause,
        // cube 10 hollow inter 0.6928 [ThickSolid Intersection inter=True thick=False]: the kept walls named modified
        // (decision 2763): line 2: '5:G[36r]M[]' / '5:G[36r]M[19]'; line 3: '6:G[38]M[]' / '6:G[38]M[18r]'; line 4:
        // '7:G[37r]M[]' / '7:G[37r]M[16]'; line 5: '8:G[43]M[]' / '8:G[43]M[32]'; line 6: '9:G[42r]M[]' / '9:G[42r]M[25r]';
        // line 7: '10:G[41]M[]' / '10:G[41]M[26r]'; line 8: '11:G[40]M[]' / '11:G[40]M[23r]'; line 9: '12:G[39r]M[]' /
        // '12:G[39r]M[29r]'; line 19: '23:G[54]M[]' / '23:G[54]M[13r]'; line 20: '25:G[57r]M[]' / '25:G[57r]M[15]'; line 21:
        // '26:G[56]M[]' / '26:G[56]M[17r]'; line 22: '27:G[58r]M[]' / '27:G[58r]M[20]'; line 23: '29:G[61r]M[]' /
        // '29:G[61r]M[22r]'; line 24: '30:G[60]M[]' / '30:G[60]M[24]'; line 25: '31:G[62]M[]' / '31:G[62]M[27r]'; line 26:
        // '33:G[64r]M[]' / '33:G[64r]M[30]'
        ["9F68FE3E4C6C29AE"] = KeptWallsCause,
        // cube 10 hollow2 arc 0.6928 [ThickSolid Arc inter=True thick=False]: the kept walls named modified (decision 2763):
        // line 2: '5:G[39]M[]' / '5:G[39]M[26]'; line 3: '6:G[37]M[]' / '6:G[37]M[25r]'; line 4: '7:G[41]M[]' /
        // '7:G[41]M[16]'; line 5: '8:G[34r]M[]' / '8:G[34r]M[29]'; line 6: '9:G[49]M[]' / '9:G[49]M[11r]'; line 7:
        // '10:G[47]M[]' / '10:G[47]M[12r]'; line 8: '11:G[45]M[]' / '11:G[45]M[7r]'; line 9: '12:G[43r]M[]' /
        // '12:G[43r]M[15r]'; line 11: '15:G[56r]M[]' / '15:G[56r]M[22r]'; line 12: '16:G[63r]M[]' / '16:G[63r]M[23]'; line 13:
        // '17:G[64r]M[]' / '17:G[64r]M[18r]'; line 14: '18:G[60]M[]' / '18:G[60]M[30r]'; line 15: '19:G[72r]M[]' /
        // '19:G[72r]M[9]'; line 16: '20:G[70r]M[]' / '20:G[70r]M[8]'; line 17: '21:G[68r]M[]' / '21:G[68r]M[6]'; line 18:
        // '22:G[66]M[]' / '22:G[66]M[17]'; line 19: '23:G[50]M[]' / '23:G[50]M[20r]'; line 20: '25:G[73r]M[]' /
        // '25:G[73r]M[19]'; line 21: '26:G[76]M[]' / '26:G[76]M[24r]'; line 22: '27:G[85r]M[]' / '27:G[85r]M[3]'; line 23:
        // '29:G[88]M[]' / '29:G[88]M[5r]'; line 24: '30:G[82r]M[]' / '30:G[82r]M[10]'; line 25: '31:G[91]M[]' /
        // '31:G[91]M[13r]'; line 26: '33:G[79r]M[]' / '33:G[79r]M[27]'
        ["C1506B1D7204C89A"] = KeptWallsCause,
        // cube 10 hollow2 inter -0.6928 [ThickSolid Intersection inter=True thick=False]: the kept walls named modified
        // (decision 2763): line 2: '5:G[48r]M[]' / '5:G[48r]M[26]'; line 3: '6:G[47]M[]' / '6:G[47]M[25r]'; line 4:
        // '7:G[45r]M[]' / '7:G[45r]M[16]'; line 5: '8:G[56]M[]' / '8:G[56]M[29]'; line 6: '9:G[54r]M[]' / '9:G[54r]M[11r]';
        // line 7: '10:G[52]M[]' / '10:G[52]M[12r]'; line 8: '11:G[53]M[]' / '11:G[53]M[7r]'; line 9: '12:G[55r]M[]' /
        // '12:G[55r]M[15r]'; line 11: '15:G[39r]M[]' / '15:G[39r]M[22r]'; line 12: '16:G[40r]M[]' / '16:G[40r]M[23]'; line 13:
        // '17:G[38r]M[]' / '17:G[38r]M[18r]'; line 14: '18:G[41]M[]' / '18:G[41]M[30r]'; line 15: '19:G[36r]M[]' /
        // '19:G[36r]M[9]'; line 16: '20:G[34]M[]' / '20:G[34]M[8]'; line 17: '21:G[35]M[]' / '21:G[35]M[6]'; line 18:
        // '22:G[37r]M[]' / '22:G[37r]M[17]'; line 19: '23:G[42]M[]' / '23:G[42]M[20r]'; line 20: '25:G[44r]M[]' /
        // '25:G[44r]M[19]'; line 21: '26:G[46]M[]' / '26:G[46]M[24r]'; line 22: '27:G[57r]M[]' / '27:G[57r]M[3]'; line 23:
        // '29:G[59r]M[]' / '29:G[59r]M[5r]'; line 24: '30:G[60]M[]' / '30:G[60]M[10]'; line 25: '31:G[61]M[]' /
        // '31:G[61]M[13r]'; line 26: '33:G[63r]M[]' / '33:G[63r]M[27]'
        ["3094A08557A701A2"] = KeptWallsCause,
        // cube 10 hollow2 inter 0.6928 [ThickSolid Intersection inter=True thick=False]: the kept walls named modified
        // (decision 2763): line 2: '5:G[48r]M[]' / '5:G[48r]M[26]'; line 3: '6:G[47]M[]' / '6:G[47]M[25r]'; line 4:
        // '7:G[45r]M[]' / '7:G[45r]M[16]'; line 5: '8:G[56]M[]' / '8:G[56]M[29]'; line 6: '9:G[55r]M[]' / '9:G[55r]M[11r]';
        // line 7: '10:G[54]M[]' / '10:G[54]M[12r]'; line 8: '11:G[53]M[]' / '11:G[53]M[7r]'; line 9: '12:G[52r]M[]' /
        // '12:G[52r]M[15r]'; line 11: '15:G[34r]M[]' / '15:G[34r]M[22r]'; line 12: '16:G[36r]M[]' / '16:G[36r]M[23]'; line 13:
        // '17:G[35r]M[]' / '17:G[35r]M[18r]'; line 14: '18:G[41]M[]' / '18:G[41]M[30r]'; line 15: '19:G[40r]M[]' /
        // '19:G[40r]M[9]'; line 16: '20:G[39]M[]' / '20:G[39]M[8]'; line 17: '21:G[38]M[]' / '21:G[38]M[6]'; line 18:
        // '22:G[37r]M[]' / '22:G[37r]M[17]'; line 19: '23:G[42]M[]' / '23:G[42]M[20r]'; line 20: '25:G[44r]M[]' /
        // '25:G[44r]M[19]'; line 21: '26:G[46]M[]' / '26:G[46]M[24r]'; line 22: '27:G[57r]M[]' / '27:G[57r]M[3]'; line 23:
        // '29:G[59r]M[]' / '29:G[59r]M[5r]'; line 24: '30:G[60]M[]' / '30:G[60]M[10]'; line 25: '31:G[61]M[]' /
        // '31:G[61]M[13r]'; line 26: '33:G[63r]M[]' / '33:G[63r]M[27]'
        ["FBBB042F46A36094"] = KeptWallsCause,
        // cube 10 thick arc no inter 0.6928 [ThickSolid Arc inter=False thick=False]: canonically the kept walls named
        // modified (decision 2763): line 11: '15:G[5818C52AE0E56C6C23BC2DB27216AA16r]M[]' /
        // '15:G[5818C52AE0E56C6C23BC2DB27216AA16r]M[15CFC2809BE4895DD41C264A34192312r]'; line 12:
        // '16:G[F60F74B349837CE53F8989BB66C9CFB3r]M[]' /
        // '16:G[F60F74B349837CE53F8989BB66C9CFB3r]M[V402400000000000000000000000000004024000000000000]'; line 13:
        // '17:G[A8203BDABADB7585AFE6CCC6F875DCC8r]M[]' /
        // '17:G[A8203BDABADB7585AFE6CCC6F875DCC8r]M[V402400000000000000000000000000000000000000000000r]'; line 14:
        // '18:G[FF6E8A4C551EF98D58BF08B6F743DAB0]M[]' /
        // '18:G[FF6E8A4C551EF98D58BF08B6F743DAB0]M[A3A778D00DD9E505A6D572360F50A072r]'; line 15:
        // '19:G[A6B1441FA16B9F2338605A8C52AA8740r]M[]' /
        // '19:G[A6B1441FA16B9F2338605A8C52AA8740r]M[V402400000000000040240000000000004024000000000000]'; line 16:
        // '20:G[94ECD39E3959E69A5E0F60C6C8D7214Br]M[]' /
        // '20:G[94ECD39E3959E69A5E0F60C6C8D7214Br]M[0A0EFDAD7C58E74DBD745B5D0B2CFF08]'; line 17:
        // '21:G[76310294004B99B257B0213E0BEBED23r]M[]' /
        // '21:G[76310294004B99B257B0213E0BEBED23r]M[V402400000000000040240000000000000000000000000000]'; line 18:
        // '22:G[CB7739AE710D19129CDFD9D4E7F1E53E]M[]' /
        // '22:G[CB7739AE710D19129CDFD9D4E7F1E53E]M[20FA10E68C50C54F0AB3BE830E8E17A9]'; line 19:
        // '23:G[519E2EC0E931E6ABD175BA06A8AF8CB5]M[]' /
        // '23:G[519E2EC0E931E6ABD175BA06A8AF8CB5]M[E7CF25F01EA52E440BE10514090ECD7Fr]'; line 20:
        // '25:G[FAEAB5F38F63FBF9247E98FA05C48056r]M[]' /
        // '25:G[FAEAB5F38F63FBF9247E98FA05C48056r]M[7890200753A4581940DA25A5B052DC4A]'; line 21:
        // '26:G[A6F4C34A8FB2DE0FF4117E96C9363A28]M[]' /
        // '26:G[A6F4C34A8FB2DE0FF4117E96C9363A28]M[B056AC00175239EEB6D2D3E916DEE852r]'; line 22:
        // '27:G[30CCFC7AC6443E9790C14D0155250EBEr]M[]' /
        // '27:G[30CCFC7AC6443E9790C14D0155250EBEr]M[BD9D89D14A374A907C6F71DC9F36CEFC]'; line 23:
        // '29:G[D0D46FCBD15744DECD3131CB7F333B0D]M[]' /
        // '29:G[D0D46FCBD15744DECD3131CB7F333B0D]M[D2D4A59AE7E5797F7255FE910E06F68Fr]'; line 24:
        // '30:G[595351225B6095CF7377A98EC45FAA8Dr]M[]' /
        // '30:G[595351225B6095CF7377A98EC45FAA8Dr]M[65A6D2EA3DFA9FA36AE9E3C97430DB40]'; line 25:
        // '31:G[B4078C5ED23A8384542E19F12CA2AF2D]M[]' /
        // '31:G[B4078C5ED23A8384542E19F12CA2AF2D]M[B38A1123BB252A9D455758FD83EC88F7r]'; line 26:
        // '33:G[FB2587C3C15363CAC394E6BC4D8B3835r]M[]' /
        // '33:G[FB2587C3C15363CAC394E6BC4D8B3835r]M[D3EE35547F64C4C33AD7AD2645D1152F]'
        ["689C9F6E0FA4EBA8"] = KeptWallsCause,
        // cube 10 thick inter no inter -0.6928 [ThickSolid Intersection inter=False thick=False]: the kept walls named
        // modified (decision 2763): line 11: '15:G[41r]M[]' / '15:G[41r]M[17r]'; line 12: '16:G[42r]M[]' / '16:G[42r]M[18]';
        // line 13: '17:G[40r]M[]' / '17:G[40r]M[16r]'; line 14: '18:G[43r]M[]' / '18:G[43r]M[32r]'; line 15: '19:G[38r]M[]' /
        // '19:G[38r]M[25]'; line 16: '20:G[36r]M[]' / '20:G[36r]M[24]'; line 17: '21:G[37r]M[]' / '21:G[37r]M[23]'; line 18:
        // '22:G[39r]M[]' / '22:G[39r]M[29]'; line 19: '23:G[54]M[]' / '23:G[54]M[13r]'; line 20: '25:G[56r]M[]' /
        // '25:G[56r]M[15]'; line 21: '26:G[57]M[]' / '26:G[57]M[19r]'; line 22: '27:G[58r]M[]' / '27:G[58r]M[20]'; line 23:
        // '29:G[60r]M[]' / '29:G[60r]M[22r]'; line 24: '30:G[61]M[]' / '30:G[61]M[26]'; line 25: '31:G[62]M[]' /
        // '31:G[62]M[27r]'; line 26: '33:G[64r]M[]' / '33:G[64r]M[30]'
        ["FB3C6CF3838B8992"] = KeptWallsCause,
        // cube 10 thick inter no inter 0.6928 [ThickSolid Intersection inter=False thick=False]: the kept walls named modified
        // (decision 2763): line 11: '15:G[36r]M[]' / '15:G[36r]M[17r]'; line 12: '16:G[38r]M[]' / '16:G[38r]M[18]'; line 13:
        // '17:G[37r]M[]' / '17:G[37r]M[16r]'; line 14: '18:G[43r]M[]' / '18:G[43r]M[32r]'; line 15: '19:G[42r]M[]' /
        // '19:G[42r]M[25]'; line 16: '20:G[41r]M[]' / '20:G[41r]M[24]'; line 17: '21:G[40r]M[]' / '21:G[40r]M[23]'; line 18:
        // '22:G[39r]M[]' / '22:G[39r]M[29]'; line 19: '23:G[54]M[]' / '23:G[54]M[13r]'; line 20: '25:G[56r]M[]' /
        // '25:G[56r]M[15]'; line 21: '26:G[57]M[]' / '26:G[57]M[19r]'; line 22: '27:G[58r]M[]' / '27:G[58r]M[20]'; line 23:
        // '29:G[60r]M[]' / '29:G[60r]M[22r]'; line 24: '30:G[61]M[]' / '30:G[61]M[26]'; line 25: '31:G[62]M[]' /
        // '31:G[62]M[27r]'; line 26: '33:G[64r]M[]' / '33:G[64r]M[30]'
        ["17CDF5B7541585AD"] = KeptWallsCause,
        // box 10x20x30 offset arc -1.497 [OffsetShape Arc inter=False thick=False]: canonically the edges and corners a round
        // offset moved named (decision 74003), kept walls with them: line 2: '5:G[]M[]D' /
        // '5:G[778E8784059A5726811D7A33E38A868B]M[]'; line 3: '6:G[]M[]D' /
        // '6:G[V3FF7F254DE2B5E5A3FF7F254DE2B5E5A403C80DAB21D4A20]M[]'; line 4: '7:G[]M[]D' /
        // '7:G[V3FF7F254DE2B5E5A3FF7F254DE2B5E5A3FF7F254DE2B5E5A]M[]'; line 5: '8:G[]M[]D' /
        // '8:G[9F8FB812DD44F7BADB9D5CF3443B83B9r]M[]'; line 6: '9:G[]M[]D' /
        // '9:G[V3FF7F254DE2B5E5A403280DAB21D4A20403C80DAB21D4A20]M[]'; line 7: '10:G[]M[]D' /
        // '10:G[B2C6032BC455BD1FD1A14DA544054D5Er]M[]'; line 8: '11:G[]M[]D' /
        // '11:G[V3FF7F254DE2B5E5A403280DAB21D4A203FF7F254DE2B5E5A]M[]'; line 9: '12:G[]M[]D' /
        // '12:G[270934F6B7CEC7045C05D8BA06C0938C]M[]'; line 11: '15:G[]M[]D' / '15:G[2F17B7FE532A656BC16B14868052413Er]M[]';
        // line 12: '16:G[]M[]D' / '16:G[V402101B5643A94353FF7F254DE2B5E5A403C80DAB21D4A20]M[]'; line 13: '17:G[]M[]D' /
        // '17:G[V402101B5643A94353FF7F254DE2B5E5A3FF7F254DE2B5E5Ar]M[]'; line 14: '18:G[]M[]D' /
        // '18:G[1F7D850F8E766842F58DE9A4E39397F8]M[]'; line 15: '19:G[]M[]D' /
        // '19:G[V402101B5643A9435403280DAB21D4A20403C80DAB21D4A20r]M[]'; line 16: '20:G[]M[]D' /
        // '20:G[4B78E92F92CC5B5023D3A11E70792B9F]M[]'; line 17: '21:G[]M[]D' /
        // '21:G[V402101B5643A9435403280DAB21D4A203FF7F254DE2B5E5Ar]M[]'; line 18: '22:G[]M[]D' /
        // '22:G[EA1F49243CA46EDDD6F9D430CAC28D05r]M[]'; line 20: '25:G[]M[]D' / '25:G[5E480B9940FFCE4EA50ACAE253B0ECCA]M[]';
        // line 21: '26:G[]M[]D' / '26:G[E1D22C9A14C3A3763C2461E29731AF14r]M[]'; line 23: '29:G[]M[]D' /
        // '29:G[F3E1465593B88906DB82084D2D10F513r]M[]'; line 24: '30:G[]M[]D' / '30:G[0025CC63891C57A0EC9CC51C66DFE25A]M[]'
        ["76B8C52533BF8149"] = OffsetRecordTruth.Cause,
        // box 10x20x30 hollow arc -1.497 [ThickSolid Arc inter=True thick=False]: the edges and corners a round offset moved
        // named (decision 74003), kept walls with them: line 2: '5:G[41]M[]' / '5:G[41]M[19]'; line 3: '6:G[42r]M[]' /
        // '6:G[42r]M[18r]'; line 4: '7:G[40r]M[]' / '7:G[40r]M[16]'; line 5: '8:G[43r]M[]' / '8:G[43r]M[32]'; line 6:
        // '9:G[38]M[]' / '9:G[38]M[25r]'; line 7: '10:G[36]M[]' / '10:G[36]M[26r]'; line 8: '11:G[37]M[]' / '11:G[37]M[23r]';
        // line 9: '12:G[39r]M[]' / '12:G[39r]M[29r]'; line 11: '15:G[]M[]' / '15:G[48r]M[]'; line 12: '16:G[]M[]' /
        // '16:G[47r]M[]'; line 13: '17:G[]M[]' / '17:G[49r]M[]'; line 14: '18:G[]M[]' / '18:G[53]M[]'; line 15: '19:G[]M[]' /
        // '19:G[54]M[]'; line 16: '20:G[]M[]' / '20:G[58]M[]'; line 17: '21:G[]M[]' / '21:G[59]M[]'; line 18: '22:G[]M[]' /
        // '22:G[63r]M[]'; line 19: '23:G[44]M[]' / '23:G[44]M[13r]'; line 20: '25:G[]M[]' / '25:G[50r]M[15]'; line 21:
        // '26:G[]M[]' / '26:G[46]M[17r]'; line 22: '27:G[56r]M[]' / '27:G[56r]M[20]'; line 23: '29:G[]M[]' /
        // '29:G[60]M[22r]'; line 24: '30:G[]M[]' / '30:G[55]M[24]'; line 25: '31:G[61]M[]' / '31:G[61]M[27r]'; line 26:
        // '33:G[51r]M[]' / '33:G[51r]M[30]'
        ["849E2B39C4FED85D"] = OffsetRecordTruth.Cause,
        // box 10x20x30 hollow2 arc -1.497 [ThickSolid Arc inter=True thick=False]: the edges and corners a round offset moved
        // named (decision 74003), kept walls with them: line 2: '5:G[46]M[]' / '5:G[46]M[26]'; line 3: '6:G[47r]M[]' /
        // '6:G[47r]M[25r]'; line 4: '7:G[45r]M[]' / '7:G[45r]M[16]'; line 5: '8:G[56r]M[]' / '8:G[56r]M[29]'; line 6:
        // '9:G[54]M[]' / '9:G[54]M[11r]'; line 7: '10:G[52]M[]' / '10:G[52]M[12r]'; line 8: '11:G[53]M[]' / '11:G[53]M[7r]';
        // line 9: '12:G[55r]M[]' / '12:G[55r]M[15r]'; line 11: '15:G[39r]M[]' / '15:G[39r]M[22r]'; line 12: '16:G[40]M[]' /
        // '16:G[40]M[23]'; line 13: '17:G[38]M[]' / '17:G[38]M[18r]'; line 14: '18:G[41]M[]' / '18:G[41]M[30r]'; line 15:
        // '19:G[36r]M[]' / '19:G[36r]M[9]'; line 16: '20:G[34r]M[]' / '20:G[34r]M[8]'; line 17: '21:G[35r]M[]' /
        // '21:G[35r]M[6]'; line 18: '22:G[37]M[]' / '22:G[37]M[17]'; line 19: '23:G[42]M[]' / '23:G[42]M[20r]'; line 20:
        // '25:G[]M[]' / '25:G[44r]M[19]'; line 21: '26:G[]M[]' / '26:G[48]M[24r]'; line 22: '27:G[60r]M[]' / '27:G[60r]M[3]';
        // line 23: '29:G[]M[]' / '29:G[62]M[5r]'; line 24: '30:G[]M[]' / '30:G[59]M[10]'; line 25: '31:G[63]M[]' /
        // '31:G[63]M[13r]'; line 26: '33:G[57r]M[]' / '33:G[57r]M[27]'
        ["1334F4ADAD21DDEA"] = OffsetRecordTruth.Cause,
        // box 10x20x30 thick arc no inter -1.497 [ThickSolid Arc inter=False thick=False]: the edges and corners a round
        // offset moved named (decision 74003), kept walls with them: line 2: '5:G[]M[]' / '5:G[48r]M[]'; line 3: '6:G[]M[]' /
        // '6:G[49r]M[]'; line 4: '7:G[]M[]' / '7:G[47r]M[]'; line 5: '8:G[]M[]' / '8:G[55]M[]'; line 6: '9:G[]M[]' /
        // '9:G[54]M[]'; line 7: '10:G[]M[]' / '10:G[60]M[]'; line 8: '11:G[]M[]' / '11:G[59]M[]'; line 9: '12:G[]M[]' /
        // '12:G[63r]M[]'; line 11: '15:G[41r]M[]' / '15:G[41r]M[17r]'; line 12: '16:G[42]M[]' / '16:G[42]M[18]'; line 13:
        // '17:G[40]M[]' / '17:G[40]M[16r]'; line 14: '18:G[43]M[]' / '18:G[43]M[32r]'; line 15: '19:G[38r]M[]' /
        // '19:G[38r]M[25]'; line 16: '20:G[36r]M[]' / '20:G[36r]M[24]'; line 17: '21:G[37r]M[]' / '21:G[37r]M[23]'; line 18:
        // '22:G[39]M[]' / '22:G[39]M[29]'; line 19: '23:G[44]M[]' / '23:G[44]M[13r]'; line 20: '25:G[]M[]' /
        // '25:G[46r]M[15]'; line 21: '26:G[]M[]' / '26:G[50]M[19r]'; line 22: '27:G[56r]M[]' / '27:G[56r]M[20]'; line 23:
        // '29:G[]M[]' / '29:G[58]M[22r]'; line 24: '30:G[]M[]' / '30:G[53r]M[26]'; line 25: '31:G[61]M[]' / '31:G[61]M[27r]';
        // line 26: '33:G[51r]M[]' / '33:G[51r]M[30]'
        ["0EB79C17900AAC14"] = OffsetRecordTruth.Cause,
        // cube 10 offset arc -0.6928 [OffsetShape Arc inter=False thick=False]: canonically the edges and corners a round
        // offset moved named (decision 74003), kept walls with them: line 2: '5:G[]M[]D' /
        // '5:G[1320F3788E106A653730E5DD6878DCFB]M[]'; line 3: '6:G[]M[]D' /
        // '6:G[V3FE62B958E1D73153FE62B958E1D731540229D46A71E28CD]M[]'; line 4: '7:G[]M[]D' /
        // '7:G[V3FE62B958E1D73153FE62B958E1D73153FE62B958E1D7315]M[]'; line 5: '8:G[]M[]D' /
        // '8:G[76F9FF850DA17FAC2413D9D0CADBC722r]M[]'; line 6: '9:G[]M[]D' /
        // '9:G[V3FE62B958E1D731540229D46A71E28CD40229D46A71E28CD]M[]'; line 7: '10:G[]M[]D' /
        // '10:G[FD41BD9747B5DEF6327C77E0F30094CFr]M[]'; line 8: '11:G[]M[]D' /
        // '11:G[V3FE62B958E1D731540229D46A71E28CD3FE62B958E1D7315]M[]'; line 9: '12:G[]M[]D' /
        // '12:G[39BC6A402884C30F698AFDE1FDB35135]M[]'; line 11: '15:G[]M[]D' / '15:G[32A732E335C6C3FC072C3EFF143CBF60r]M[]';
        // line 12: '16:G[]M[]D' / '16:G[V40229D46A71E28CD3FE62B958E1D731540229D46A71E28CD]M[]'; line 13: '17:G[]M[]D' /
        // '17:G[V40229D46A71E28CD3FE62B958E1D73153FE62B958E1D7315r]M[]'; line 14: '18:G[]M[]D' /
        // '18:G[E1045AF0F9D9AE265FB3EC2703E4E7C4]M[]'; line 15: '19:G[]M[]D' /
        // '19:G[V40229D46A71E28CD40229D46A71E28CD40229D46A71E28CDr]M[]'; line 16: '20:G[]M[]D' /
        // '20:G[AAEB5F0117A530410D630BB94F47B297]M[]'; line 17: '21:G[]M[]D' /
        // '21:G[V40229D46A71E28CD40229D46A71E28CD3FE62B958E1D7315r]M[]'; line 18: '22:G[]M[]D' /
        // '22:G[28E657AA1EA791AE58D3B4360A2E411Er]M[]'; line 20: '25:G[]M[]D' / '25:G[454810FEA63D6A121704A0D49CAC178A]M[]';
        // line 21: '26:G[]M[]D' / '26:G[570671F53ECFD3C33673501A0D67557Br]M[]'; line 23: '29:G[]M[]D' /
        // '29:G[4C2D20560C58C22FA32BE497E72450FAr]M[]'; line 24: '30:G[]M[]D' / '30:G[E3D022546195EAC1DAFD1C7F508BFE1B]M[]'
        ["090640E6D76DBFA1"] = OffsetRecordTruth.Cause,
        // cube 10 hollow arc -0.6928 [ThickSolid Arc inter=True thick=False]: the edges and corners a round offset moved
        // named (decision 74003), kept walls with them: line 2: '5:G[41]M[]' / '5:G[41]M[19]'; line 3: '6:G[42r]M[]' /
        // '6:G[42r]M[18r]'; line 4: '7:G[40r]M[]' / '7:G[40r]M[16]'; line 5: '8:G[43r]M[]' / '8:G[43r]M[32]'; line 6:
        // '9:G[38]M[]' / '9:G[38]M[25r]'; line 7: '10:G[36]M[]' / '10:G[36]M[26r]'; line 8: '11:G[37]M[]' / '11:G[37]M[23r]';
        // line 9: '12:G[39r]M[]' / '12:G[39r]M[29r]'; line 11: '15:G[]M[]' / '15:G[48r]M[]'; line 12: '16:G[]M[]' /
        // '16:G[47r]M[]'; line 13: '17:G[]M[]' / '17:G[49r]M[]'; line 14: '18:G[]M[]' / '18:G[53]M[]'; line 15: '19:G[]M[]' /
        // '19:G[54]M[]'; line 16: '20:G[]M[]' / '20:G[58]M[]'; line 17: '21:G[]M[]' / '21:G[59]M[]'; line 18: '22:G[]M[]' /
        // '22:G[63r]M[]'; line 19: '23:G[44]M[]' / '23:G[44]M[13r]'; line 20: '25:G[]M[]' / '25:G[50r]M[15]'; line 21:
        // '26:G[]M[]' / '26:G[46]M[17r]'; line 22: '27:G[56r]M[]' / '27:G[56r]M[20]'; line 23: '29:G[]M[]' /
        // '29:G[60]M[22r]'; line 24: '30:G[]M[]' / '30:G[55]M[24]'; line 25: '31:G[61]M[]' / '31:G[61]M[27r]'; line 26:
        // '33:G[51r]M[]' / '33:G[51r]M[30]'
        ["76E93469741DB1FC"] = OffsetRecordTruth.Cause,
        // cube 10 hollow2 arc -0.6928 [ThickSolid Arc inter=True thick=False]: the edges and corners a round offset moved
        // named (decision 74003), kept walls with them: line 2: '5:G[46]M[]' / '5:G[46]M[26]'; line 3: '6:G[47r]M[]' /
        // '6:G[47r]M[25r]'; line 4: '7:G[45r]M[]' / '7:G[45r]M[16]'; line 5: '8:G[56r]M[]' / '8:G[56r]M[29]'; line 6:
        // '9:G[54]M[]' / '9:G[54]M[11r]'; line 7: '10:G[52]M[]' / '10:G[52]M[12r]'; line 8: '11:G[53]M[]' / '11:G[53]M[7r]';
        // line 9: '12:G[55r]M[]' / '12:G[55r]M[15r]'; line 11: '15:G[39r]M[]' / '15:G[39r]M[22r]'; line 12: '16:G[40]M[]' /
        // '16:G[40]M[23]'; line 13: '17:G[38]M[]' / '17:G[38]M[18r]'; line 14: '18:G[41]M[]' / '18:G[41]M[30r]'; line 15:
        // '19:G[36r]M[]' / '19:G[36r]M[9]'; line 16: '20:G[34r]M[]' / '20:G[34r]M[8]'; line 17: '21:G[35r]M[]' /
        // '21:G[35r]M[6]'; line 18: '22:G[37]M[]' / '22:G[37]M[17]'; line 19: '23:G[42]M[]' / '23:G[42]M[20r]'; line 20:
        // '25:G[]M[]' / '25:G[44r]M[19]'; line 21: '26:G[]M[]' / '26:G[48]M[24r]'; line 22: '27:G[60r]M[]' / '27:G[60r]M[3]';
        // line 23: '29:G[]M[]' / '29:G[62]M[5r]'; line 24: '30:G[]M[]' / '30:G[59]M[10]'; line 25: '31:G[63]M[]' /
        // '31:G[63]M[13r]'; line 26: '33:G[57r]M[]' / '33:G[57r]M[27]'
        ["49B51A73A2FE0130"] = OffsetRecordTruth.Cause,
        // cube 10 thick arc no inter -0.6928 [ThickSolid Arc inter=False thick=False]: the edges and corners a round offset
        // moved named (decision 74003), kept walls with them: line 2: '5:G[]M[]' / '5:G[48r]M[]'; line 3: '6:G[]M[]' /
        // '6:G[49r]M[]'; line 4: '7:G[]M[]' / '7:G[47r]M[]'; line 5: '8:G[]M[]' / '8:G[55]M[]'; line 6: '9:G[]M[]' /
        // '9:G[54]M[]'; line 7: '10:G[]M[]' / '10:G[60]M[]'; line 8: '11:G[]M[]' / '11:G[59]M[]'; line 9: '12:G[]M[]' /
        // '12:G[63r]M[]'; line 11: '15:G[41r]M[]' / '15:G[41r]M[17r]'; line 12: '16:G[42]M[]' / '16:G[42]M[18]'; line 13:
        // '17:G[40]M[]' / '17:G[40]M[16r]'; line 14: '18:G[43]M[]' / '18:G[43]M[32r]'; line 15: '19:G[38r]M[]' /
        // '19:G[38r]M[25]'; line 16: '20:G[36r]M[]' / '20:G[36r]M[24]'; line 17: '21:G[37r]M[]' / '21:G[37r]M[23]'; line 18:
        // '22:G[39]M[]' / '22:G[39]M[29]'; line 19: '23:G[44]M[]' / '23:G[44]M[13r]'; line 20: '25:G[]M[]' /
        // '25:G[46r]M[15]'; line 21: '26:G[]M[]' / '26:G[50]M[19r]'; line 22: '27:G[56r]M[]' / '27:G[56r]M[20]'; line 23:
        // '29:G[]M[]' / '29:G[58]M[22r]'; line 24: '30:G[]M[]' / '30:G[53r]M[26]'; line 25: '31:G[61]M[]' / '31:G[61]M[27r]';
        // line 26: '33:G[51r]M[]' / '33:G[51r]M[30]'
        ["503400F5D258365D"] = OffsetRecordTruth.Cause,
    };

    private static readonly Dictionary<string, string> s_keptWallsOfSheets = new(StringComparer.Ordinal)
    {
        // B-spline face thicken -1.213 [MakeOffset Intersection inter=True thick=True]: the kept walls named modified
        // (decision 2763): line 1: '1:G[20]M[]' / '1:G[20]M[3]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3:
        // '4:G[16]M[]' / '4:G[16]M[6r]'; line 4: '5:G[18r]M[]' / '5:G[18r]M[7]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6:
        // '7:G[23]M[]' / '7:G[23]M[9r]'; line 7: '8:G[24]M[]' / '8:G[24]M[10]'; line 8: '9:G[25]M[]' / '9:G[25]M[11r]'; line
        // 9: '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["DEEEF1CC76719144"] = KeptWallsCause,
        // B-spline face thicken 1.213 [MakeOffset Intersection inter=True thick=True]: the kept walls named modified (decision
        // 2763): line 1: '1:G[20]M[]' / '1:G[20]M[3]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3: '4:G[16]M[]' /
        // '4:G[16]M[6r]'; line 4: '5:G[18r]M[]' / '5:G[18r]M[7]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6: '7:G[23]M[]' /
        // '7:G[23]M[9r]'; line 7: '8:G[24]M[]' / '8:G[24]M[10]'; line 8: '9:G[25]M[]' / '9:G[25]M[11r]'; line 9:
        // '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["A979FEA0D92320BB"] = KeptWallsCause,
        // B-spline face thicken arc -1.213 [MakeOffset Arc inter=False thick=True]: the kept walls named modified (decision
        // 2763): line 1: '1:G[20]M[]' / '1:G[20]M[3]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3: '4:G[16]M[]' /
        // '4:G[16]M[6r]'; line 4: '5:G[18r]M[]' / '5:G[18r]M[7]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6: '7:G[23]M[]' /
        // '7:G[23]M[9r]'; line 7: '8:G[24]M[]' / '8:G[24]M[10]'; line 8: '9:G[25]M[]' / '9:G[25]M[11r]'; line 9:
        // '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["7240635A67283B3F"] = KeptWallsCause,
        // B-spline face thicken arc 1.213 [MakeOffset Arc inter=False thick=True]: the kept walls named modified (decision
        // 2763): line 1: '1:G[20]M[]' / '1:G[20]M[3]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3: '4:G[16]M[]' /
        // '4:G[16]M[6r]'; line 4: '5:G[18r]M[]' / '5:G[18r]M[7]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6: '7:G[23]M[]' /
        // '7:G[23]M[9r]'; line 7: '8:G[24]M[]' / '8:G[24]M[10]'; line 8: '9:G[25]M[]' / '9:G[25]M[11r]'; line 9:
        // '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["5199DF25F9215A64"] = KeptWallsCause,
        // cylindrical face thicken -0.7419 [MakeOffset Intersection inter=True thick=True]: the kept walls named modified
        // (decision 2763): line 1: '1:G[15]M[]' / '1:G[15]M[3]'; line 2: '3:G[13r]M[]' / '3:G[13r]M[5r]'; line 3:
        // '4:G[14]M[]' / '4:G[14]M[6r]'; line 4: '5:G[17]M[]' / '5:G[17]M[7]'; line 5: '6:G[18]M[]' / '6:G[18]M[8]'; line 6:
        // '7:G[19]M[]' / '7:G[19]M[9]'
        ["1D039C565BC41E3E"] = KeptWallsCause,
        // cylindrical face thicken 0.7419 [MakeOffset Intersection inter=True thick=True]: the kept walls named modified
        // (decision 2763): line 1: '1:G[3]M[]' / '1:G[3]M[15]'; line 2: '3:G[5r]M[]' / '3:G[5r]M[13r]'; line 3: '4:G[6]M[]' /
        // '4:G[6]M[14r]'; line 4: '5:G[7]M[]' / '5:G[7]M[17]'; line 5: '6:G[8]M[]' / '6:G[8]M[18]'; line 6: '7:G[9]M[]' /
        // '7:G[9]M[19]'
        ["F880A1D30A5A5EED"] = KeptWallsCause,
        // cylindrical face thicken arc -0.7419 [MakeOffset Arc inter=False thick=True]: the kept walls named modified
        // (decision 2763): line 1: '1:G[15]M[]' / '1:G[15]M[3]'; line 2: '3:G[13r]M[]' / '3:G[13r]M[5r]'; line 3:
        // '4:G[14]M[]' / '4:G[14]M[6r]'; line 4: '5:G[17]M[]' / '5:G[17]M[7]'; line 5: '6:G[18]M[]' / '6:G[18]M[8]'; line 6:
        // '7:G[19]M[]' / '7:G[19]M[9]'
        ["6C411F07CCDC990B"] = KeptWallsCause,
        // cylindrical face thicken arc 0.7419 [MakeOffset Arc inter=False thick=True]: the kept walls named modified (decision
        // 2763): line 1: '1:G[3]M[]' / '1:G[3]M[15]'; line 2: '3:G[5r]M[]' / '3:G[5r]M[13r]'; line 3: '4:G[6]M[]' /
        // '4:G[6]M[14r]'; line 4: '5:G[7]M[]' / '5:G[7]M[17]'; line 5: '6:G[8]M[]' / '6:G[8]M[18]'; line 6: '7:G[9]M[]' /
        // '7:G[9]M[19]'
        ["986B11DC4DD7A07F"] = KeptWallsCause,
        // open shell of 3 thicken -1.497 [MakeOffset Intersection inter=True thick=True]: the kept walls named modified
        // (decision 2763): line 1: '2:G[32r]M[]' / '2:G[32r]M[3r]'; line 2: '4:G[34r]M[]' / '4:G[34r]M[5]'; line 3:
        // '5:G[30]M[]' / '5:G[30]M[6r]'; line 4: '6:G[35]M[]' / '6:G[35]M[7]'; line 5: '7:G[29]M[]' / '7:G[29]M[8]'; line 6:
        // '8:G[28]M[]' / '8:G[28]M[9r]'; line 7: '9:G[36r]M[]' / '9:G[36r]M[10r]'; line 8: '10:G[37r]M[]' / '10:G[37r]M[11r]';
        // line 9: '11:G[38r]M[]' / '11:G[38r]M[12r]'; line 10: '12:G[39r]M[]' / '12:G[39r]M[13r]'; line 11: '14:G[41r]M[]' /
        // '14:G[41r]M[15]'; line 12: '15:G[42]M[]' / '15:G[42]M[16r]'; line 13: '16:G[43]M[]' / '16:G[43]M[17]'; line 14:
        // '17:G[44]M[]' / '17:G[44]M[18r]'; line 15: '18:G[45r]M[]' / '18:G[45r]M[19r]'; line 16: '19:G[46r]M[]' /
        // '19:G[46r]M[20r]'; line 17: '21:G[48]M[]' / '21:G[48]M[22]'; line 18: '22:G[49]M[]' / '22:G[49]M[23r]'; line 19:
        // '23:G[50r]M[]' / '23:G[50r]M[24r]'
        ["2CB4C6EA2A05C826"] = KeptWallsCause,
        // open shell of 3 thicken 1.497 [MakeOffset Intersection inter=True thick=True]: the kept walls named modified
        // (decision 2763): line 1: '2:G[32r]M[]' / '2:G[32r]M[3r]'; line 2: '4:G[34r]M[]' / '4:G[34r]M[5]'; line 3:
        // '5:G[30]M[]' / '5:G[30]M[6r]'; line 4: '6:G[35]M[]' / '6:G[35]M[7]'; line 5: '7:G[29]M[]' / '7:G[29]M[8]'; line 6:
        // '8:G[28]M[]' / '8:G[28]M[9r]'; line 7: '9:G[36r]M[]' / '9:G[36r]M[10r]'; line 8: '10:G[37r]M[]' / '10:G[37r]M[11r]';
        // line 9: '11:G[38r]M[]' / '11:G[38r]M[12r]'; line 10: '12:G[39r]M[]' / '12:G[39r]M[13r]'; line 11: '14:G[41r]M[]' /
        // '14:G[41r]M[15]'; line 12: '15:G[42]M[]' / '15:G[42]M[16r]'; line 13: '16:G[43]M[]' / '16:G[43]M[17]'; line 14:
        // '17:G[44]M[]' / '17:G[44]M[18r]'; line 15: '18:G[45r]M[]' / '18:G[45r]M[19r]'; line 16: '19:G[46r]M[]' /
        // '19:G[46r]M[20r]'; line 17: '21:G[48]M[]' / '21:G[48]M[22]'; line 18: '22:G[49]M[]' / '22:G[49]M[23r]'; line 19:
        // '23:G[50r]M[]' / '23:G[50r]M[24r]'
        ["4A597D12DE75C175"] = KeptWallsCause,
        // open shell of 3 thicken arc 1.497 [MakeOffset Arc inter=False thick=True]: canonically the kept walls named modified
        // (decision 2763): line 1: '2:G[4D5B58789066DF6F24CF2295685C56C2r]M[]' /
        // '2:G[4D5B58789066DF6F24CF2295685C56C2r]M[4E1A8E350A15C7A445BF73DAA507D45Dr]'; line 2:
        // '4:G[A87AB2CC762EA98254F45D20D1445056]M[]' /
        // '4:G[A87AB2CC762EA98254F45D20D1445056]M[DC0F7E7C2B61485E706E86C169DE4651]'; line 3:
        // '5:G[29DFA33D0E6EA1EF879C7B16B6615728r]M[]' /
        // '5:G[29DFA33D0E6EA1EF879C7B16B6615728r]M[V00000000000000000000000000000000403E000000000000r]'; line 4:
        // '6:G[5BA03936E9B3C9981D5D632FEF8E6BB1]M[]' /
        // '6:G[5BA03936E9B3C9981D5D632FEF8E6BB1]M[V000000000000000000000000000000000000000000000000]'; line 5:
        // '7:G[27E24329BA6A45D7B7CB4AB0531F80E9]M[]' /
        // '7:G[27E24329BA6A45D7B7CB4AB0531F80E9]M[1F099675AD46F674D6924510B1E5E7F1]'; line 6:
        // '8:G[VBFF7F254DE2B5E5A4034000000000000403E000000000000]M[]' /
        // '8:G[VBFF7F254DE2B5E5A4034000000000000403E000000000000]M[V00000000000000004034000000000000403E000000000000r]'; line
        // 7: '9:G[209DEB08A4DB20922DC12262190C9452r]M[]' /
        // '9:G[209DEB08A4DB20922DC12262190C9452r]M[A11554D4A40F93F5DE320872D8FF18A7r]'; line 8:
        // '10:G[2B54E2BE6ED1EDBF8EB990D8B06F3EB4]M[]' /
        // '10:G[2B54E2BE6ED1EDBF8EB990D8B06F3EB4]M[V000000000000000040340000000000000000000000000000r]'; line 9:
        // '11:G[BEC9FD5D6FCCDFA3D6B3B55FCB332972r]M[]' /
        // '11:G[BEC9FD5D6FCCDFA3D6B3B55FCB332972r]M[302CE11D6805438A5233152E83B29143r]'; line 10:
        // '12:G[5013999FCEC0CD5C224EBF149B5A1B3Br]M[]' /
        // '12:G[5013999FCEC0CD5C224EBF149B5A1B3Br]M[A227908D4692B4D1A2F8A87446293CA0r]'; line 11:
        // '14:G[DB89251D4AD44FD488E6FE274E46B92D]M[]' /
        // '14:G[DB89251D4AD44FD488E6FE274E46B92D]M[7890200753A4581940DA25A5B052DC4A]'; line 12:
        // '15:G[A90F8C265887E822CCF1E0147A11CA87r]M[]' /
        // '15:G[A90F8C265887E822CCF1E0147A11CA87r]M[V402400000000000000000000000000000000000000000000r]'; line 13:
        // '16:G[4A8D0E23864CB0C9A3B8C211A4D6197D]M[]' /
        // '16:G[4A8D0E23864CB0C9A3B8C211A4D6197D]M[1726CFEB9B2C3114950CEB56B47BA2A5]'; line 14:
        // '17:G[V4024000000000000BFF7F254DE2B5E5A403E000000000000]M[]' /
        // '17:G[V4024000000000000BFF7F254DE2B5E5A403E000000000000]M[V40240000000000000000000000000000403E000000000000r]'; line
        // 15: '18:G[F29B4B8FBBBFD9306E380890ACA6D1AAr]M[]' /
        // '18:G[F29B4B8FBBBFD9306E380890ACA6D1AAr]M[69E99B306BF5E99110B2044BFB2C8457r]'; line 16:
        // '19:G[224029B3C6E4EDDE6EFDB361253EF6E1r]M[]' /
        // '19:G[224029B3C6E4EDDE6EFDB361253EF6E1r]M[0A18C227DDADB72B1F8EAE84E7EBE3EEr]'; line 17:
        // '21:G[2129E442E4E25FB939985B510117BFFE]M[]' /
        // '21:G[2129E442E4E25FB939985B510117BFFE]M[98A54AF19F73F0F637701464AF937736]'; line 18:
        // '22:G[V40240000000000004034000000000000BFF7F254DE2B5E5A]M[]' /
        // '22:G[V40240000000000004034000000000000BFF7F254DE2B5E5A]M[V402400000000000040340000000000000000000000000000r]'; line
        // 19: '23:G[ACF73BB87F9EE1558CA5C48EE8CCE5A6r]M[]' /
        // '23:G[ACF73BB87F9EE1558CA5C48EE8CCE5A6r]M[6E37992896F96C1ACE99ACC5427AFD6Cr]'
        ["43E9BEA5EE0DC056"] = KeptWallsCause,
        // open shell of 5 thicken -1.497 [MakeOffset Intersection inter=True thick=True]: the kept walls named modified
        // (decision 2763): line 1: '2:G[56r]M[]' / '2:G[56r]M[20r]'; line 2: '4:G[55r]M[]' / '4:G[55r]M[19]'; line 3:
        // '5:G[38]M[]' / '5:G[38]M[18r]'; line 4: '6:G[53]M[]' / '6:G[53]M[16]'; line 5: '7:G[37]M[]' / '7:G[37]M[22]'; line
        // 6: '8:G[36r]M[]' / '8:G[36r]M[23r]'; line 7: '9:G[58]M[]' / '9:G[58]M[24r]'; line 8: '10:G[59r]M[]' /
        // '10:G[59r]M[25r]'; line 9: '11:G[60r]M[]' / '11:G[60r]M[26r]'; line 10: '12:G[40]M[]' / '12:G[40]M[3]'; line 11:
        // '14:G[42r]M[]' / '14:G[42r]M[5r]'; line 12: '15:G[44r]M[]' / '15:G[44r]M[6]'; line 13: '16:G[43]M[]' /
        // '16:G[43]M[7r]'; line 14: '17:G[45r]M[]' / '17:G[45r]M[8r]'; line 15: '18:G[46r]M[]' / '18:G[46r]M[9]'; line 16:
        // '19:G[47]M[]' / '19:G[47]M[10]'; line 17: '20:G[48r]M[]' / '20:G[48r]M[11]'; line 18: '21:G[49r]M[]' /
        // '21:G[49r]M[12]'; line 19: '22:G[50r]M[]' / '22:G[50r]M[13r]'; line 20: '24:G[52r]M[]' / '24:G[52r]M[15]'; line 21:
        // '25:G[54r]M[]' / '25:G[54r]M[17r]'; line 22: '26:G[61]M[]' / '26:G[61]M[27]'; line 23: '28:G[63r]M[]' /
        // '28:G[63r]M[29r]'; line 24: '29:G[64]M[]' / '29:G[64]M[30]'; line 25: '30:G[65r]M[]' / '30:G[65r]M[31r]'
        ["6236C81987AFD7E3"] = KeptWallsCause,
        // open shell of 5 thicken 1.497 [MakeOffset Intersection inter=True thick=True]: the kept walls named modified
        // (decision 2763): line 1: '2:G[56r]M[]' / '2:G[56r]M[20r]'; line 2: '4:G[55r]M[]' / '4:G[55r]M[19]'; line 3:
        // '5:G[38]M[]' / '5:G[38]M[18r]'; line 4: '6:G[53]M[]' / '6:G[53]M[16]'; line 5: '7:G[37]M[]' / '7:G[37]M[22]'; line
        // 6: '8:G[36r]M[]' / '8:G[36r]M[23r]'; line 7: '9:G[58]M[]' / '9:G[58]M[24r]'; line 8: '10:G[59r]M[]' /
        // '10:G[59r]M[25r]'; line 9: '11:G[60r]M[]' / '11:G[60r]M[26r]'; line 10: '12:G[40]M[]' / '12:G[40]M[3]'; line 11:
        // '14:G[42r]M[]' / '14:G[42r]M[5r]'; line 12: '15:G[44r]M[]' / '15:G[44r]M[6]'; line 13: '16:G[43]M[]' /
        // '16:G[43]M[7r]'; line 14: '17:G[45r]M[]' / '17:G[45r]M[8r]'; line 15: '18:G[46r]M[]' / '18:G[46r]M[9]'; line 16:
        // '19:G[47]M[]' / '19:G[47]M[10]'; line 17: '20:G[48r]M[]' / '20:G[48r]M[11]'; line 18: '21:G[49r]M[]' /
        // '21:G[49r]M[12]'; line 19: '22:G[50r]M[]' / '22:G[50r]M[13r]'; line 20: '24:G[52r]M[]' / '24:G[52r]M[15]'; line 21:
        // '25:G[54r]M[]' / '25:G[54r]M[17r]'; line 22: '26:G[61]M[]' / '26:G[61]M[27]'; line 23: '28:G[63r]M[]' /
        // '28:G[63r]M[29r]'; line 24: '29:G[64]M[]' / '29:G[64]M[30]'; line 25: '30:G[65r]M[]' / '30:G[65r]M[31r]'
        ["53AEAD3DE7A07474"] = KeptWallsCause,
        // open shell of 5 thicken arc 1.497 [MakeOffset Arc inter=False thick=True]: canonically the kept walls named modified
        // (decision 2763): line 1: '2:G[4D5B58789066DF6F24CF2295685C56C2r]M[]' /
        // '2:G[4D5B58789066DF6F24CF2295685C56C2r]M[4E1A8E350A15C7A445BF73DAA507D45Dr]'; line 2:
        // '4:G[A87AB2CC762EA98254F45D20D1445056]M[]' /
        // '4:G[A87AB2CC762EA98254F45D20D1445056]M[DC0F7E7C2B61485E706E86C169DE4651]'; line 3:
        // '5:G[29DFA33D0E6EA1EF879C7B16B6615728r]M[]' /
        // '5:G[29DFA33D0E6EA1EF879C7B16B6615728r]M[V00000000000000000000000000000000403E000000000000r]'; line 4:
        // '6:G[5BA03936E9B3C9981D5D632FEF8E6BB1]M[]' /
        // '6:G[5BA03936E9B3C9981D5D632FEF8E6BB1]M[V000000000000000000000000000000000000000000000000]'; line 5:
        // '7:G[27E24329BA6A45D7B7CB4AB0531F80E9]M[]' /
        // '7:G[27E24329BA6A45D7B7CB4AB0531F80E9]M[1F099675AD46F674D6924510B1E5E7F1]'; line 6:
        // '8:G[F97441E032B59D797D5C94B4414C91BB]M[]' /
        // '8:G[F97441E032B59D797D5C94B4414C91BB]M[V00000000000000004034000000000000403E000000000000r]'; line 7:
        // '9:G[7A338D5DCB0FB1DA95DCFD892944FE25r]M[]' /
        // '9:G[7A338D5DCB0FB1DA95DCFD892944FE25r]M[A11554D4A40F93F5DE320872D8FF18A7r]'; line 8:
        // '10:G[3C4EEF0490CF6A12075042B9C1A919F2]M[]' /
        // '10:G[3C4EEF0490CF6A12075042B9C1A919F2]M[V000000000000000040340000000000000000000000000000r]'; line 9:
        // '11:G[BEC9FD5D6FCCDFA3D6B3B55FCB332972r]M[]' /
        // '11:G[BEC9FD5D6FCCDFA3D6B3B55FCB332972r]M[302CE11D6805438A5233152E83B29143r]'; line 10:
        // '12:G[DF1D90685B9928CFDF53785505BBB633]M[]' /
        // '12:G[DF1D90685B9928CFDF53785505BBB633]M[94B22432CE2981DD493F92B10B58391D]'; line 11:
        // '14:G[F27F36051C977B6F1961B88F1AADC42Dr]M[]' /
        // '14:G[F27F36051C977B6F1961B88F1AADC42Dr]M[1726CFEB9B2C3114950CEB56B47BA2A5r]'; line 12:
        // '15:G[849EE4FEE18A8FEE7F5BB47C84C52598]M[]' /
        // '15:G[849EE4FEE18A8FEE7F5BB47C84C52598]M[V40240000000000000000000000000000403E000000000000]'; line 13:
        // '16:G[B01DA0C9B30940BFBEA89AB6EC460C2B]M[]' /
        // '16:G[B01DA0C9B30940BFBEA89AB6EC460C2B]M[V402400000000000000000000000000000000000000000000r]'; line 14:
        // '17:G[0AA9DA88AAC8D0347D3C90885901F608r]M[]' /
        // '17:G[0AA9DA88AAC8D0347D3C90885901F608r]M[4107A7E9EF9F606D927590F17CF4AC18r]'; line 15:
        // '18:G[F7AD14665BC67C98610F3996A01B860Fr]M[]' /
        // '18:G[F7AD14665BC67C98610F3996A01B860Fr]M[V40240000000000004034000000000000403E000000000000]'; line 16:
        // '19:G[DD491989C0F85B8988512CE6B3516575]M[]' /
        // '19:G[DD491989C0F85B8988512CE6B3516575]M[349AF957CC04806D4C014F6BE7CA56C1]'; line 17:
        // '20:G[EDFC4E74695DCE92895D326EB03BE718]M[]' /
        // '20:G[EDFC4E74695DCE92895D326EB03BE718]M[V402400000000000040340000000000000000000000000000]'; line 18:
        // '21:G[A98C0D045C55C304064D4C8E4B58C7D2]M[]' /
        // '21:G[A98C0D045C55C304064D4C8E4B58C7D2]M[6E37992896F96C1ACE99ACC5427AFD6C]'; line 19:
        // '22:G[5013999FCEC0CD5C224EBF149B5A1B3Br]M[]' /
        // '22:G[5013999FCEC0CD5C224EBF149B5A1B3Br]M[A227908D4692B4D1A2F8A87446293CA0r]'; line 20:
        // '24:G[DB89251D4AD44FD488E6FE274E46B92D]M[]' /
        // '24:G[DB89251D4AD44FD488E6FE274E46B92D]M[7890200753A4581940DA25A5B052DC4A]'; line 21:
        // '25:G[F29B4B8FBBBFD9306E380890ACA6D1AAr]M[]' /
        // '25:G[F29B4B8FBBBFD9306E380890ACA6D1AAr]M[69E99B306BF5E99110B2044BFB2C8457r]'; line 22:
        // '26:G[03AE304CDC9554A4CC86317EC375920F]M[]' /
        // '26:G[03AE304CDC9554A4CC86317EC375920F]M[97384356F21F660261C6351C6E01F289]'; line 23:
        // '28:G[CF6B9787E555F535EF3D1DF15E2818A6r]M[]' /
        // '28:G[CF6B9787E555F535EF3D1DF15E2818A6r]M[98A54AF19F73F0F637701464AF937736r]'; line 24:
        // '29:G[A03919FC94F59502D8A644D8AB4DCBBB]M[]' /
        // '29:G[A03919FC94F59502D8A644D8AB4DCBBB]M[3A135F69344ED998A83DDD10C363F860]'; line 25:
        // '30:G[224029B3C6E4EDDE6EFDB361253EF6E1r]M[]' /
        // '30:G[224029B3C6E4EDDE6EFDB361253EF6E1r]M[0A18C227DDADB72B1F8EAE84E7EBE3EEr]'
        ["327E4CDC70964CE0"] = KeptWallsCause,
        // planar face reversed thicken -1.442 [MakeOffset Intersection inter=True thick=True]: the kept walls named modified
        // (decision 2763): line 1: '1:G[20]M[]' / '1:G[20]M[3]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3:
        // '4:G[18r]M[]' / '4:G[18r]M[6]'; line 4: '5:G[16]M[]' / '5:G[16]M[7r]'; line 5: '6:G[22r]M[]' / '6:G[22r]M[8r]'; line
        // 6: '7:G[23r]M[]' / '7:G[23r]M[9]'; line 7: '8:G[24]M[]' / '8:G[24]M[10]'; line 8: '9:G[25r]M[]' / '9:G[25r]M[11]';
        // line 9: '10:G[26]M[]' / '10:G[26]M[12]'
        ["E8247FE1A67DA304"] = KeptWallsCause,
        // planar face reversed thicken 1.442 [MakeOffset Intersection inter=True thick=True]: the kept walls named modified
        // (decision 2763): line 1: '1:G[20]M[]' / '1:G[20]M[3]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3:
        // '4:G[18r]M[]' / '4:G[18r]M[6]'; line 4: '5:G[16]M[]' / '5:G[16]M[7r]'; line 5: '6:G[22r]M[]' / '6:G[22r]M[8r]'; line
        // 6: '7:G[23r]M[]' / '7:G[23r]M[9]'; line 7: '8:G[24]M[]' / '8:G[24]M[10]'; line 8: '9:G[25r]M[]' / '9:G[25r]M[11]';
        // line 9: '10:G[26]M[]' / '10:G[26]M[12]'
        ["9F9C653DADAECB77"] = KeptWallsCause,
        // planar face reversed thicken arc -1.442 [MakeOffset Arc inter=False thick=True]: the kept walls named modified
        // (decision 2763): line 1: '1:G[20]M[]' / '1:G[20]M[3]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3:
        // '4:G[18r]M[]' / '4:G[18r]M[6]'; line 4: '5:G[16]M[]' / '5:G[16]M[7r]'; line 5: '6:G[22r]M[]' / '6:G[22r]M[8r]'; line
        // 6: '7:G[23r]M[]' / '7:G[23r]M[9]'; line 7: '8:G[24]M[]' / '8:G[24]M[10]'; line 8: '9:G[25r]M[]' / '9:G[25r]M[11]';
        // line 9: '10:G[26]M[]' / '10:G[26]M[12]'
        ["55090711F34C771A"] = KeptWallsCause,
        // planar face reversed thicken arc 1.442 [MakeOffset Arc inter=False thick=True]: the kept walls named modified
        // (decision 2763): line 1: '1:G[20]M[]' / '1:G[20]M[3]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3:
        // '4:G[18r]M[]' / '4:G[18r]M[6]'; line 4: '5:G[16]M[]' / '5:G[16]M[7r]'; line 5: '6:G[22r]M[]' / '6:G[22r]M[8r]'; line
        // 6: '7:G[23r]M[]' / '7:G[23r]M[9]'; line 7: '8:G[24]M[]' / '8:G[24]M[10]'; line 8: '9:G[25r]M[]' / '9:G[25r]M[11]';
        // line 9: '10:G[26]M[]' / '10:G[26]M[12]'
        ["F66BCA6606AAF1E9"] = KeptWallsCause,
        // planar face thicken -1.442 [MakeOffset Intersection inter=True thick=True]: the kept walls named modified (decision
        // 2763): line 1: '1:G[20r]M[]' / '1:G[20r]M[3r]'; line 2: '3:G[17]M[]' / '3:G[17]M[5]'; line 3: '4:G[16]M[]' /
        // '4:G[16]M[6r]'; line 4: '5:G[18r]M[]' / '5:G[18r]M[7]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6: '7:G[23]M[]' /
        // '7:G[23]M[9r]'; line 7: '8:G[24r]M[]' / '8:G[24r]M[10r]'; line 8: '9:G[25]M[]' / '9:G[25]M[11r]'; line 9:
        // '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["A3890F0597068930"] = KeptWallsCause,
        // planar face thicken 1.442 [MakeOffset Intersection inter=True thick=True]: the kept walls named modified (decision
        // 2763): line 1: '1:G[20r]M[]' / '1:G[20r]M[3r]'; line 2: '3:G[17]M[]' / '3:G[17]M[5]'; line 3: '4:G[16]M[]' /
        // '4:G[16]M[6r]'; line 4: '5:G[18r]M[]' / '5:G[18r]M[7]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6: '7:G[23]M[]' /
        // '7:G[23]M[9r]'; line 7: '8:G[24r]M[]' / '8:G[24r]M[10r]'; line 8: '9:G[25]M[]' / '9:G[25]M[11r]'; line 9:
        // '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["9A3823C36290DABF"] = KeptWallsCause,
        // planar face thicken arc -1.442 [MakeOffset Arc inter=False thick=True]: the kept walls named modified (decision
        // 2763): line 1: '1:G[20r]M[]' / '1:G[20r]M[3r]'; line 2: '3:G[17]M[]' / '3:G[17]M[5]'; line 3: '4:G[16]M[]' /
        // '4:G[16]M[6r]'; line 4: '5:G[18r]M[]' / '5:G[18r]M[7]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6: '7:G[23]M[]' /
        // '7:G[23]M[9r]'; line 7: '8:G[24r]M[]' / '8:G[24r]M[10r]'; line 8: '9:G[25]M[]' / '9:G[25]M[11r]'; line 9:
        // '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["B0E4F19DD0609293"] = KeptWallsCause,
        // planar face thicken arc 1.442 [MakeOffset Arc inter=False thick=True]: the kept walls named modified (decision
        // 2763): line 1: '1:G[20r]M[]' / '1:G[20r]M[3r]'; line 2: '3:G[17]M[]' / '3:G[17]M[5]'; line 3: '4:G[16]M[]' /
        // '4:G[16]M[6r]'; line 4: '5:G[18r]M[]' / '5:G[18r]M[7]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6: '7:G[23]M[]' /
        // '7:G[23]M[9r]'; line 7: '8:G[24r]M[]' / '8:G[24r]M[10r]'; line 8: '9:G[25]M[]' / '9:G[25]M[11r]'; line 9:
        // '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["F1E0120788C37598"] = KeptWallsCause,
        // spherical patch thicken -0.4258 [MakeOffset Intersection inter=True thick=True]: the kept walls named modified
        // (decision 2763): line 1: '1:G[20]M[]' / '1:G[20]M[3]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3:
        // '4:G[18r]M[]' / '4:G[18r]M[6]'; line 4: '5:G[16]M[]' / '5:G[16]M[7r]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6:
        // '7:G[23r]M[]' / '7:G[23r]M[9]'; line 7: '8:G[24]M[]' / '8:G[24]M[10]'; line 8: '9:G[25r]M[]' / '9:G[25r]M[11]'; line
        // 9: '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["5543ED0D3BB7230F"] = KeptWallsCause,
        // spherical patch thicken 0.4258 [MakeOffset Intersection inter=True thick=True]: the kept walls named modified
        // (decision 2763): line 1: '1:G[20]M[]' / '1:G[20]M[3]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3:
        // '4:G[18r]M[]' / '4:G[18r]M[6]'; line 4: '5:G[16]M[]' / '5:G[16]M[7r]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6:
        // '7:G[23r]M[]' / '7:G[23r]M[9]'; line 7: '8:G[24]M[]' / '8:G[24]M[10]'; line 8: '9:G[25r]M[]' / '9:G[25r]M[11]'; line
        // 9: '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["512E47938A4AE97C"] = KeptWallsCause,
        // spherical patch thicken arc -0.4258 [MakeOffset Arc inter=False thick=True]: the kept walls named modified (decision
        // 2763): line 1: '1:G[20]M[]' / '1:G[20]M[3]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3: '4:G[18r]M[]' /
        // '4:G[18r]M[6]'; line 4: '5:G[16]M[]' / '5:G[16]M[7r]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6: '7:G[23r]M[]' /
        // '7:G[23r]M[9]'; line 7: '8:G[24]M[]' / '8:G[24]M[10]'; line 8: '9:G[25r]M[]' / '9:G[25r]M[11]'; line 9:
        // '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["9BD50677354D6B08"] = KeptWallsCause,
        // spherical patch thicken arc 0.4258 [MakeOffset Arc inter=False thick=True]: the kept walls named modified (decision
        // 2763): line 1: '1:G[20]M[]' / '1:G[20]M[3]'; line 2: '3:G[17r]M[]' / '3:G[17r]M[5r]'; line 3: '4:G[18r]M[]' /
        // '4:G[18r]M[6]'; line 4: '5:G[16]M[]' / '5:G[16]M[7r]'; line 5: '6:G[22]M[]' / '6:G[22]M[8]'; line 6: '7:G[23r]M[]' /
        // '7:G[23r]M[9]'; line 7: '8:G[24]M[]' / '8:G[24]M[10]'; line 8: '9:G[25r]M[]' / '9:G[25r]M[11]'; line 9:
        // '10:G[26r]M[]' / '10:G[26r]M[12r]'
        ["C520020E0BA1114E"] = KeptWallsCause,
        // open shell of 3 offset face -1.497 [MakeOffset Arc inter=False thick=False]: canonically the edges and corners a
        // round offset moved named (decision 74003), kept walls with them: line 2: '4:G[]M[]D' /
        // '4:G[5852A8E3C4AF241D39F9675D29499B88]M[]'; line 4: '6:G[]M[]D' /
        // '6:G[V3FF7F254DE2B5E5A3FF7F254DE2B5E5A3FF7F254DE2B5E5A]M[]'; line 9: '11:G[]M[]D' /
        // '11:G[6FFBACA14A39007F7F69317890AEF4B0]M[]'; line 11: '14:G[]M[]D' / '14:G[8D1FF0269C7FECAC471A6FC844745962]M[]'
        ["7A2C3BB484781FE0"] = OffsetRecordTruth.Cause,
        // open shell of 3 thicken arc -1.497 [MakeOffset Arc inter=False thick=True]: canonically the edges and corners a
        // round offset moved named (decision 74003), kept walls with them: line 1:
        // '2:G[F51CFC7198FB107D7926EEC2608EFC44r]M[]' /
        // '2:G[F51CFC7198FB107D7926EEC2608EFC44r]M[4E1A8E350A15C7A445BF73DAA507D45Dr]'; line 2: '4:G[]M[]' /
        // '4:G[5852A8E3C4AF241D39F9675D29499B88r]M[DC0F7E7C2B61485E706E86C169DE4651]'; line 3:
        // '5:G[V3FF7F254DE2B5E5A3FF7F254DE2B5E5A403E000000000000]M[]' /
        // '5:G[V3FF7F254DE2B5E5A3FF7F254DE2B5E5A403E000000000000]M[V00000000000000000000000000000000403E000000000000r]'; line
        // 4: '6:G[]M[]' /
        // '6:G[V3FF7F254DE2B5E5A3FF7F254DE2B5E5A3FF7F254DE2B5E5Ar]M[V000000000000000000000000000000000000000000000000]'; line
        // 5: '7:G[755AC9A789E95C371CA7C6EB9ED9C178r]M[]' /
        // '7:G[755AC9A789E95C371CA7C6EB9ED9C178r]M[1F099675AD46F674D6924510B1E5E7F1]'; line 6:
        // '8:G[V3FF7F254DE2B5E5A4034000000000000403E000000000000r]M[]' /
        // '8:G[V3FF7F254DE2B5E5A4034000000000000403E000000000000r]M[V00000000000000004034000000000000403E000000000000r]';
        // line 7: '9:G[04D0713074A546745084B715C7F68B8B]M[]' /
        // '9:G[04D0713074A546745084B715C7F68B8B]M[A11554D4A40F93F5DE320872D8FF18A7r]'; line 8:
        // '10:G[V3FF7F254DE2B5E5A40340000000000003FF7F254DE2B5E5Ar]M[]' /
        // '10:G[V3FF7F254DE2B5E5A40340000000000003FF7F254DE2B5E5Ar]M[V000000000000000040340000000000000000000000000000r]';
        // line 9: '11:G[]M[]' / '11:G[6FFBACA14A39007F7F69317890AEF4B0r]M[302CE11D6805438A5233152E83B29143r]'; line 10:
        // '12:G[E74D8BC118221E9ECC580A5E55CF8534r]M[]' /
        // '12:G[E74D8BC118221E9ECC580A5E55CF8534r]M[A227908D4692B4D1A2F8A87446293CA0r]'; line 11: '14:G[]M[]' /
        // '14:G[8D1FF0269C7FECAC471A6FC844745962r]M[7890200753A4581940DA25A5B052DC4A]'; line 12:
        // '15:G[V40240000000000003FF7F254DE2B5E5A3FF7F254DE2B5E5A]M[]' /
        // '15:G[V40240000000000003FF7F254DE2B5E5A3FF7F254DE2B5E5A]M[V402400000000000000000000000000000000000000000000r]';
        // line 13: '16:G[2D22BB625E47137D871DDA8B120616EFr]M[]' /
        // '16:G[2D22BB625E47137D871DDA8B120616EFr]M[1726CFEB9B2C3114950CEB56B47BA2A5]'; line 14:
        // '17:G[V40240000000000003FF7F254DE2B5E5A403E000000000000r]M[]' /
        // '17:G[V40240000000000003FF7F254DE2B5E5A403E000000000000r]M[V40240000000000000000000000000000403E000000000000r]';
        // line 15: '18:G[2B98C08B7DC3E0DC5753D71D45AFDAE2]M[]' /
        // '18:G[2B98C08B7DC3E0DC5753D71D45AFDAE2]M[69E99B306BF5E99110B2044BFB2C8457r]'; line 16:
        // '19:G[9332D44A79933B11AD8918EA5E83BC71r]M[]' /
        // '19:G[9332D44A79933B11AD8918EA5E83BC71r]M[0A18C227DDADB72B1F8EAE84E7EBE3EEr]'; line 17:
        // '21:G[902B72929BE63E62BC6AE30816701EEBr]M[]' /
        // '21:G[902B72929BE63E62BC6AE30816701EEBr]M[98A54AF19F73F0F637701464AF937736]'; line 18:
        // '22:G[V402400000000000040340000000000003FF7F254DE2B5E5Ar]M[]' /
        // '22:G[V402400000000000040340000000000003FF7F254DE2B5E5Ar]M[V402400000000000040340000000000000000000000000000r]';
        // line 19: '23:G[1C326E3FD2B213C750EE9B15A5710D5F]M[]' /
        // '23:G[1C326E3FD2B213C750EE9B15A5710D5F]M[6E37992896F96C1ACE99ACC5427AFD6Cr]'
        ["28345D5DF7E29373"] = OffsetRecordTruth.Cause,
        // open shell of 3 offset shape arc -1.497 [OffsetShape Arc inter=False thick=False]: canonically the edges and
        // corners a round offset moved named (decision 74003), kept walls with them: line 2: '4:G[]M[]D' /
        // '4:G[5852A8E3C4AF241D39F9675D29499B88]M[]'; line 4: '6:G[]M[]D' /
        // '6:G[V3FF7F254DE2B5E5A3FF7F254DE2B5E5A3FF7F254DE2B5E5A]M[]'; line 9: '11:G[]M[]D' /
        // '11:G[6FFBACA14A39007F7F69317890AEF4B0]M[]'; line 11: '14:G[]M[]D' / '14:G[8D1FF0269C7FECAC471A6FC844745962]M[]'
        ["345C9999EF060C0A"] = OffsetRecordTruth.Cause,
        // open shell of 5 offset face -1.497 [MakeOffset Arc inter=False thick=False]: canonically the edges and corners a
        // round offset moved named (decision 74003), kept walls with them: line 2: '4:G[]M[]D' /
        // '4:G[5852A8E3C4AF241D39F9675D29499B88]M[]'; line 4: '6:G[]M[]D' /
        // '6:G[V3FF7F254DE2B5E5A3FF7F254DE2B5E5A3FF7F254DE2B5E5A]M[]'; line 7: '9:G[]M[]D' /
        // '9:G[D50240F4775CD164B29F99971A0BAC90r]M[]'; line 8: '10:G[]M[]D' /
        // '10:G[V3FF7F254DE2B5E5A403280DAB21D4A203FF7F254DE2B5E5A]M[]'; line 9: '11:G[]M[]D' /
        // '11:G[270934F6B7CEC7045C05D8BA06C0938C]M[]'; line 11: '14:G[]M[]D' / '14:G[4A9E0E65D76B1F7ACA9D7CD1AC47C4D9r]M[]';
        // line 13: '16:G[]M[]D' / '16:G[V402101B5643A94353FF7F254DE2B5E5A3FF7F254DE2B5E5Ar]M[]'; line 16: '19:G[]M[]D' /
        // '19:G[842667CE940E534A58BD1DC68CC39107]M[]'; line 17: '20:G[]M[]D' /
        // '20:G[V402101B5643A9435403280DAB21D4A203FF7F254DE2B5E5Ar]M[]'; line 18: '21:G[]M[]D' /
        // '21:G[EA1F49243CA46EDDD6F9D430CAC28D05r]M[]'; line 20: '24:G[]M[]D' / '24:G[5E480B9940FFCE4EA50ACAE253B0ECCA]M[]';
        // line 23: '28:G[]M[]D' / '28:G[F3E1465593B88906DB82084D2D10F513r]M[]'
        ["7950E7E9B079A4DF"] = OffsetRecordTruth.Cause,
        // open shell of 5 thicken arc -1.497 [MakeOffset Arc inter=False thick=True]: canonically the edges and corners a
        // round offset moved named (decision 74003), kept walls with them: line 1:
        // '2:G[21426DAB9AB9314FECA8AB3C53E2B0ADr]M[]' /
        // '2:G[21426DAB9AB9314FECA8AB3C53E2B0ADr]M[4E1A8E350A15C7A445BF73DAA507D45Dr]'; line 2: '4:G[]M[]' /
        // '4:G[5852A8E3C4AF241D39F9675D29499B88r]M[DC0F7E7C2B61485E706E86C169DE4651]'; line 3:
        // '5:G[V3FF7F254DE2B5E5A3FF7F254DE2B5E5A403E000000000000]M[]' /
        // '5:G[V3FF7F254DE2B5E5A3FF7F254DE2B5E5A403E000000000000]M[V00000000000000000000000000000000403E000000000000r]'; line
        // 4: '6:G[]M[]' /
        // '6:G[V3FF7F254DE2B5E5A3FF7F254DE2B5E5A3FF7F254DE2B5E5Ar]M[V000000000000000000000000000000000000000000000000]'; line
        // 5: '7:G[9D78B839F7F4747C15CB3F28821E0E88r]M[]' /
        // '7:G[9D78B839F7F4747C15CB3F28821E0E88r]M[1F099675AD46F674D6924510B1E5E7F1]'; line 6:
        // '8:G[V3FF7F254DE2B5E5A403280DAB21D4A20403E000000000000]M[]' /
        // '8:G[V3FF7F254DE2B5E5A403280DAB21D4A20403E000000000000]M[V00000000000000004034000000000000403E000000000000r]'; line
        // 7: '9:G[]M[]' / '9:G[D50240F4775CD164B29F99971A0BAC90]M[A11554D4A40F93F5DE320872D8FF18A7r]'; line 8: '10:G[]M[]' /
        // '10:G[V3FF7F254DE2B5E5A403280DAB21D4A203FF7F254DE2B5E5Ar]M[V000000000000000040340000000000000000000000000000r]';
        // line 9: '11:G[]M[]' / '11:G[270934F6B7CEC7045C05D8BA06C0938Cr]M[302CE11D6805438A5233152E83B29143r]'; line 10:
        // '12:G[F075D0B6F7941BB94E8247A7490FE1F8]M[]' /
        // '12:G[F075D0B6F7941BB94E8247A7490FE1F8]M[94B22432CE2981DD493F92B10B58391D]'; line 11: '14:G[]M[]' /
        // '14:G[4A9E0E65D76B1F7ACA9D7CD1AC47C4D9]M[1726CFEB9B2C3114950CEB56B47BA2A5r]'; line 12:
        // '15:G[V402101B5643A94353FF7F254DE2B5E5A403E000000000000r]M[]' /
        // '15:G[V402101B5643A94353FF7F254DE2B5E5A403E000000000000r]M[V40240000000000000000000000000000403E000000000000]';
        // line 13: '16:G[]M[]' /
        // '16:G[V402101B5643A94353FF7F254DE2B5E5A3FF7F254DE2B5E5A]M[V402400000000000000000000000000000000000000000000r]';
        // line 14: '17:G[51DCB38839FF50817CF330BDB51CA645r]M[]' /
        // '17:G[51DCB38839FF50817CF330BDB51CA645r]M[4107A7E9EF9F606D927590F17CF4AC18r]'; line 15:
        // '18:G[V402101B5643A9435403280DAB21D4A20403E000000000000r]M[]' /
        // '18:G[V402101B5643A9435403280DAB21D4A20403E000000000000r]M[V40240000000000004034000000000000403E000000000000]';
        // line 16: '19:G[]M[]' / '19:G[842667CE940E534A58BD1DC68CC39107r]M[349AF957CC04806D4C014F6BE7CA56C1]'; line 17:
        // '20:G[]M[]' /
        // '20:G[V402101B5643A9435403280DAB21D4A203FF7F254DE2B5E5A]M[V402400000000000040340000000000000000000000000000]'; line
        // 18: '21:G[]M[]' / '21:G[EA1F49243CA46EDDD6F9D430CAC28D05]M[6E37992896F96C1ACE99ACC5427AFD6C]'; line 19:
        // '22:G[A4D023B1E3D29380D144FAC2846FBB7Br]M[]' /
        // '22:G[A4D023B1E3D29380D144FAC2846FBB7Br]M[A227908D4692B4D1A2F8A87446293CA0r]'; line 20: '24:G[]M[]' /
        // '24:G[5E480B9940FFCE4EA50ACAE253B0ECCAr]M[7890200753A4581940DA25A5B052DC4A]'; line 21:
        // '25:G[99963EC00F6926620D77AB06E996278C]M[]' /
        // '25:G[99963EC00F6926620D77AB06E996278C]M[69E99B306BF5E99110B2044BFB2C8457r]'; line 22:
        // '26:G[3ED89ED0AAD107DDA4B9496B06B6C04F]M[]' /
        // '26:G[3ED89ED0AAD107DDA4B9496B06B6C04F]M[97384356F21F660261C6351C6E01F289]'; line 23: '28:G[]M[]' /
        // '28:G[F3E1465593B88906DB82084D2D10F513]M[98A54AF19F73F0F637701464AF937736r]'; line 24:
        // '29:G[C247F3CBF3FFCEC984750DE1D9FB8F5D]M[]' /
        // '29:G[C247F3CBF3FFCEC984750DE1D9FB8F5D]M[3A135F69344ED998A83DDD10C363F860]'; line 25:
        // '30:G[BDA60444DC95E7BCB3824E5DA12253FDr]M[]' /
        // '30:G[BDA60444DC95E7BCB3824E5DA12253FDr]M[0A18C227DDADB72B1F8EAE84E7EBE3EEr]'
        ["8798386E42F396B9"] = OffsetRecordTruth.Cause,
        // open shell of 5 offset shape arc -1.497 [OffsetShape Arc inter=False thick=False]: canonically the edges and
        // corners a round offset moved named (decision 74003), kept walls with them: line 2: '4:G[]M[]D' /
        // '4:G[5852A8E3C4AF241D39F9675D29499B88]M[]'; line 4: '6:G[]M[]D' /
        // '6:G[V3FF7F254DE2B5E5A3FF7F254DE2B5E5A3FF7F254DE2B5E5A]M[]'; line 7: '9:G[]M[]D' /
        // '9:G[D50240F4775CD164B29F99971A0BAC90r]M[]'; line 8: '10:G[]M[]D' /
        // '10:G[V3FF7F254DE2B5E5A403280DAB21D4A203FF7F254DE2B5E5A]M[]'; line 9: '11:G[]M[]D' /
        // '11:G[270934F6B7CEC7045C05D8BA06C0938C]M[]'; line 11: '14:G[]M[]D' / '14:G[4A9E0E65D76B1F7ACA9D7CD1AC47C4D9r]M[]';
        // line 13: '16:G[]M[]D' / '16:G[V402101B5643A94353FF7F254DE2B5E5A3FF7F254DE2B5E5Ar]M[]'; line 16: '19:G[]M[]D' /
        // '19:G[842667CE940E534A58BD1DC68CC39107]M[]'; line 17: '20:G[]M[]D' /
        // '20:G[V402101B5643A9435403280DAB21D4A203FF7F254DE2B5E5Ar]M[]'; line 18: '21:G[]M[]D' /
        // '21:G[EA1F49243CA46EDDD6F9D430CAC28D05r]M[]'; line 20: '24:G[]M[]D' / '24:G[5E480B9940FFCE4EA50ACAE253B0ECCA]M[]';
        // line 23: '28:G[]M[]D' / '28:G[F3E1465593B88906DB82084D2D10F513r]M[]'
        ["70D5CE997232F43E"] = OffsetRecordTruth.Cause,
    };

    // Decision 2763 (feature/history-records, 24 November 2026; recorded as known on Windows, decision 2994): the offset
    // writes into the caller's faces it keeps as walls, which OCCT, keeping them in place, never names; the port's Modified
    // names each, where native's is empty. The histories are otherwise line for line the same. Returns every line that
    // differs, native's and the port's, for the test to check exactly against those listed (decision 2994); null if the
    // histories differ otherwise
    internal static string? KeptWalls(string theNative, string thePort)
    {
        string[] aN = theNative.Split('\n'), aP = thePort.Split('\n');
        if (aN.Length != aP.Length)
        {
            return null;
        }
        var aLines = new List<string>();
        for (int i = 0; i < aN.Length; i++)
        {
            if (aN[i] == aP[i])
            {
                continue;
            }
            if (!aN[i].EndsWith("M[]", StringComparison.Ordinal) || !aP[i].StartsWith(aN[i][..^1], StringComparison.Ordinal)
                || !aP[i].EndsWith(']'))
            {
                return null;
            }
            aLines.Add($"line {i + 1}: '{aN[i]}' / '{aP[i]}'");
        }
        return aLines.Count == 0 ? null : "the kept walls named modified (decision 2763): " + string.Join("; ", aLines);
    }

    // Null if the two results agree geometrically: the same number of each type of sub-shape, the same volume, area and
    // centroid (relative 1e-7), the same validity; else what differs.
    internal static string? Geometric(in Shape theN, in Shape theP, CanonicalComparison theCanon)
    {
        if (!theCanon.CountsEqual)
        {
            return "counts " + string.Join(' ', theCanon.Counts.Select(c => $"{c.Key}:{c.Value.Native}/{c.Value.Port}"));
        }
        Properties aNV = new(), aPV = new(), aNS = new(), aPS = new();
        MassPropertiesBuilder.VolumeProperties(theN, aNV);
        MassPropertiesBuilder.VolumeProperties(theP, aPV);
        MassPropertiesBuilder.SurfaceProperties(theN, aNS);
        MassPropertiesBuilder.SurfaceProperties(theP, aPS);
        double aScale = Math.Max(1.0, Math.Abs(aNS.Mass()));
        bool Near(double a, double b, double s) => Math.Abs(a - b) <= 1.0e-7 * Math.Max(s, Math.Max(Math.Abs(a), Math.Abs(b)));
        bool aNValid0 = new Analyzer(theN).IsValid(), aPValid0 = new Analyzer(theP).IsValid();
        if (!aNValid0 && !aPValid0 && Near(aNS.Mass(), aPS.Mass(), 1.0))
        {
            // both invalid: the volume of an invalid result depends on how its shells happen to be oriented (native's own
            // volume varies from run to run there); the counts and the area agree
            return null;
        }
        if (!Near(aNV.Mass(), aPV.Mass(), 1.0) || !Near(aNS.Mass(), aPS.Mass(), 1.0)
            || aNS.CentreOfMass().DistanceTo(aPS.CentreOfMass()) > 1.0e-7 * Math.Sqrt(aScale))
        {
            return $"volume {aNV.Mass():R}/{aPV.Mass():R} area {aNS.Mass():R}/{aPS.Mass():R}";
        }
        bool aNValid = new Analyzer(theN).IsValid(), aPValid = new Analyzer(theP).IsValid();
        return aNValid == aPValid ? null : $"valid {aNValid}/{aPValid}";
    }

    // The history with each result index replaced by the canonical key of that sub-shape of the result read back,
    // each list sorted.
    private static string Keyed(string theHistory, in Shape theResult)
    {
        var aMap = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(theResult, aMap);
        CanonicalKeys aKeys = CanonicalKeys.Build(theResult);
        return System.Text.RegularExpressions.Regex.Replace(theHistory, @"([GM])\[([^\]]*)\]", m =>
            m.Groups[1].Value + "[" + string.Join(' ', m.Groups[2].Value.Split(' ', StringSplitOptions.RemoveEmptyEntries)
                                                         .Select(s => (I: int.Parse(s.TrimEnd('r'), CultureInfo.InvariantCulture), R: s.EndsWith('r')))
                                                         .Select(t => (t.I > 0 ? aKeys.Key(aMap[t.I - 1]) : "out") + (t.R ? "r" : ""))
                                                         .Order(StringComparer.Ordinal)) + "]");
    }

    internal static N.TopoDS_Shape Native(ShapeFixOracleRun theRun, in Shape theShape)
    {
        string aText = theRun.PortText(theShape);
        string aFile = Path.Combine(Path.GetTempPath(), $"offset-{Guid.NewGuid():N}.brep");
        File.WriteAllText(aFile, aText);
        try
        {
            return ShapeFixOracleRun.NativeRead(aFile)!;
        }
        finally
        {
            File.Delete(aFile);
        }
    }

    private static string NativeErrorOf(Exception e) => ShapeFixOracleRun.ErrorOf(e) ?? global::Kerf.Engine.Foundation.OcctTypeNames.Of(Refusal.Unwrapped(e).GetType());

    internal Outcome RunNative(ShapeFixOracleRun theRun, Run theCase, N.TopoDS_Shape theInput)
    {
        using var aFaces = new N.TopTools_IndexedMapOfShape();
        N.TopExp.MapShapes(theInput, N.TopAbs_ShapeEnum.TopAbs_FACE, aFaces);
        // the input's sub-shapes before the run: native writes into its input (new vertices on its edges)
        using var anInMap = new N.TopTools_IndexedMapOfShape();
        N.TopExp.MapShapes(theInput, anInMap);
        var aJoin = (N.GeomAbs_JoinType)(int)theCase.Join;
        try
        {
            N.TopoDS_Shape aRes;
            string aStatus;
            Func<N.TopoDS_Shape, N.TopTools_ListOfShape> aGen, aMod;
            Func<N.TopoDS_Shape, bool> aDel;
            IDisposable anAlgo;
            switch (theCase.Kind)
            {
                case Kind.MakeOffset:
                {
                    var aMO = new N.BRepOffset_MakeOffset();
                    anAlgo = aMO;
                    if (theCase.ThreeArgs)
                    {
                        aMO.Initialize(theInput, theCase.Offset, theCase.Tol);
                    }
                    else
                    {
                        aMO.Initialize(theInput, theCase.Offset, theCase.Tol, N.BRepOffset_Mode.BRepOffset_Skin, theCase.Inter, false, aJoin,
                                       theCase.Thickening, theCase.RemoveIntEdges);
                    }
                    aMO.MakeOffsetShape();
                    aStatus = $"done={aMO.IsDone()} error={(int)aMO.Error()}";
                    aRes = aMO.Shape();
                    aGen = aMO.Generated;
                    aMod = aMO.Modified;
                    aDel = aMO.IsDeleted;
                    break;
                }
                case Kind.OffsetShape:
                {
                    var aMO = new N.BRepOffsetAPI_MakeOffsetShape();
                    anAlgo = aMO;
                    aMO.PerformByJoin(theInput, theCase.Offset, theCase.Tol, N.BRepOffset_Mode.BRepOffset_Skin, theCase.Inter, false, aJoin,
                                      theCase.RemoveIntEdges);
                    aStatus = $"done={aMO.IsDone()} error={(int)aMO.MakeOffset().Error()}";
                    aRes = aMO.IsDone() ? aMO.Shape() : new N.TopoDS_Shape();
                    aGen = aMO.Generated;
                    aMod = aMO.Modified;
                    aDel = aMO.IsDeleted;
                    break;
                }
                default:
                {
                    var aMT = new N.BRepOffsetAPI_MakeThickSolid();
                    anAlgo = aMT;
                    using var aClosing = new N.TopTools_ListOfShape();
                    foreach (int i in theCase.Closing ?? [])
                    {
                        if (i <= aFaces.Extent())
                        {
                            aClosing.Append(aFaces.FindKey(i));
                        }
                    }
                    aMT.MakeThickSolidByJoin(theInput, aClosing, theCase.Offset, theCase.Tol, N.BRepOffset_Mode.BRepOffset_Skin, theCase.Inter,
                                             false, aJoin, theCase.RemoveIntEdges);
                    aMT.Build();
                    aStatus = $"done={aMT.IsDone()} error={(int)aMT.MakeOffset().Error()}";
                    aRes = aMT.IsDone() ? aMT.Shape() : new N.TopoDS_Shape();
                    aGen = aMT.Generated;
                    aMod = aMT.Modified;
                    aDel = aMT.IsDeleted;
                    break;
                }
            }
            using (anAlgo)
            {
                if (aRes.IsNull())
                {
                    return new Outcome(null, aStatus, aStatus.StartsWith("done=True", StringComparison.Ordinal) ? "" : null, "", null);
                }
                string aText = theRun.NativeText(aRes);
                using var aResMap = new N.TopTools_IndexedMapOfShape();
                N.TopExp.MapShapes(aRes, aResMap);
                var aSb = new StringBuilder();
                for (int i = 1; i <= anInMap.Extent(); i++)
                {
                    using N.TopoDS_Shape aS = anInMap.FindKey(i);
                    if (aS.ShapeType() is not (N.TopAbs_ShapeEnum.TopAbs_VERTEX or N.TopAbs_ShapeEnum.TopAbs_EDGE or N.TopAbs_ShapeEnum.TopAbs_FACE))
                    {
                        continue;
                    }
                    aSb.Append(i).Append(':');
                    foreach ((string aTag, Func<N.TopoDS_Shape, N.TopTools_ListOfShape> aF) in new[] { ("G", aGen), ("M", aMod) })
                    {
                        using N.TopTools_ListOfShape aL = aF(aS);
                        aSb.Append(aTag).Append('[').Append(string.Join(' ', aL.Select(x => IndexOf(aResMap, x)))).Append(']');
                    }
                    aSb.Append(aDel(aS) ? "D" : "").Append('\n');
                }
                return new Outcome(null, aStatus, aText, aSb.ToString(), null);
            }
        }
        catch (N.OcctException e)
        {
            return new Outcome(NativeErrorOf(e), "", null, "", null);
        }
    }

    private static string IndexOf(N.TopTools_IndexedMapOfShape theMap, N.TopoDS_Shape theS)
    {
        int anI = theMap.FindIndex(theS);
        return anI.ToString(CultureInfo.InvariantCulture) + (anI > 0 && theS.Orientation() == N.TopAbs_Orientation.TopAbs_REVERSED ? "r" : "");
    }

    private static string IndexOf(IndexedSet<Shape> theMap, in Shape theS)
    {
        int anI = theMap.IndexOf(theS) + 1;
        return anI.ToString(CultureInfo.InvariantCulture) + (anI > 0 && theS.Orientation == Orientation.Reversed ? "r" : "");
    }

    internal static Outcome RunPort(ShapeFixOracleRun theRun, Run theCase, Shape theInput)
    {
        var aFaces = new IndexedSet<Shape>(ShapeHasher.Instance);
        Exploration.MapShapes(theInput, ShapeKind.Face, aFaces);
        try
        {
            Shape aRes;
            string aStatus;
            Func<Shape, IReadOnlyList<Shape>> aGen, aMod;
            Func<Shape, bool> aDel;
            switch (theCase.Kind)
            {
                case Kind.MakeOffset:
                {
                    var aMO = new MakeOffset();
                    if (theCase.ThreeArgs)
                    {
                        aMO.Initialize(theInput, theCase.Offset, theCase.Tol);
                    }
                    else
                    {
                        aMO.Initialize(theInput, theCase.Offset, theCase.Tol, global::Kerf.Engine.Offsets.OffsetMode.Skin, theCase.Inter, false, theCase.Join,
                                       theCase.Thickening, theCase.RemoveIntEdges);
                    }
                    aMO.MakeOffsetShape();
                    aStatus = $"done={aMO.IsDone} error={(int)aMO.Error()}";
                    aRes = aMO.Shape();
                    aGen = s => aMO.Generated(s);
                    aMod = s => aMO.Modified(s);
                    aDel = s => aMO.IsDeleted(s);
                    break;
                }
                case Kind.OffsetShape:
                {
                    var aMO = new MakeOffsetShape();
                    aMO.PerformByJoin(theInput, theCase.Offset, theCase.Tol, global::Kerf.Engine.Offsets.OffsetMode.Skin, theCase.Inter, false, theCase.Join,
                                      theCase.RemoveIntEdges);
                    aStatus = $"done={aMO.IsDone} error={(int)aMO.MakeOffset().Error()}";
                    aRes = aMO.IsDone ? aMO.Shape() : new Shape();
                    aGen = s => aMO.Generated(s);
                    aMod = s => aMO.Modified(s);
                    aDel = s => aMO.IsDeleted(s);
                    break;
                }
                default:
                {
                    var aMT = new MakeThickSolid();
                    var aClosing = new NCollection_List<Shape>();
                    foreach (int i in theCase.Closing ?? [])
                    {
                        if (i <= aFaces.Count)
                        {
                            aClosing.Append(aFaces[i - 1]);
                        }
                    }
                    aMT.MakeThickSolidByJoin(theInput, aClosing, theCase.Offset, theCase.Tol, global::Kerf.Engine.Offsets.OffsetMode.Skin, theCase.Inter, false,
                                             theCase.Join, theCase.RemoveIntEdges);
                    aMT.Build();
                    aStatus = $"done={aMT.IsDone} error={(int)aMT.MakeOffset().Error()}";
                    aRes = aMT.IsDone ? aMT.Shape() : new Shape();
                    aGen = s => aMT.Generated(s);
                    aMod = s => aMT.Modified(s);
                    aDel = s => aMT.IsDeleted(s);
                    break;
                }
            }
            if (aRes.IsDefault)
            {
                return new Outcome(null, aStatus, aStatus.StartsWith("done=True", StringComparison.Ordinal) ? "" : null, "", aRes);
            }
            string aText = theRun.PortText(aRes);
            var aResMap = new IndexedSet<Shape>(ShapeHasher.Instance);
            Exploration.MapShapes(aRes, aResMap);
            var anInMap = new IndexedSet<Shape>(ShapeHasher.Instance);
            Exploration.MapShapes(theInput, anInMap);
            var aSb = new StringBuilder();
            for (int i = 1; i <= anInMap.Count; i++)
            {
                Shape aS = anInMap[i - 1];
                if (aS.Type is not (ShapeKind.Vertex or ShapeKind.Edge or ShapeKind.Face))
                {
                    continue;
                }
                aSb.Append(i).Append(':');
                aSb.Append("G[").Append(string.Join(' ', aGen(aS).Select(x => IndexOf(aResMap, x)))).Append(']');
                aSb.Append("M[").Append(string.Join(' ', aMod(aS).Select(x => IndexOf(aResMap, x)))).Append(']');
                aSb.Append(aDel(aS) ? "D" : "").Append('\n');
            }
            return new Outcome(null, aStatus, aText, aSb.ToString(), aRes);
        }
        catch (Exception e) when ((Refusal.IsFailure(e) || e is NullReferenceException))
        {
            return new Outcome(global::Kerf.Engine.Foundation.OcctTypeNames.Of(Refusal.Unwrapped(e).GetType()), "", null, "", null);
        }
    }

    internal void Report(Tally theTally, string theWhat, IReadOnlyDictionary<string, string>? theKeptWalls = null)
    {
        output.WriteLine($"{theWhat}: {theTally.Runs} runs: {theTally.Done} with a result ({theTally.NullResults} null after a reported "
                         + $"success), {theTally.NotDone} not done, {theTally.SameError} the same exception on both sides");
        output.WriteLine($"  results: {theTally.Identical} byte-identical, {theTally.FreeMasked} Free-masked, {theTally.Canonical} canonical only; "
                         + $"native varies in {theTally.NativeVaries}; {theTally.Differences.Count} differences");
        output.WriteLine($"  native varies: the port's result is one of native's variants in {theTally.NativeVariant}, "
                         + $"geometrically native's in {theTally.NativeVariesGeometric} (attributed)");
        output.WriteLine($"  histories: {theTally.HistoriesSame} identical, {theTally.HistoriesCanonical} canonically equal, of "
                         + $"{theTally.Histories}; {theTally.HistoryDifferences.Count} differ");
        output.WriteLine($"  exceptions: {string.Join(", ", theTally.Errors.Select(p => $"{p.Key} {p.Value}"))}");
        output.WriteLine($"  port: inputs changed {theTally.InputsChanged}, results not frozen {theTally.NotFrozen}; "
                         + $"native wrote into its input in {theTally.NativeInputsChanged}");
        foreach (string aDifference in theTally.Differences.Take(80))
        {
            output.WriteLine("  " + aDifference);
        }
        foreach (string aDifference in theTally.HistoryDifferences.Take(40))
        {
            output.WriteLine("  " + aDifference);
        }
        Assert.Empty(theTally.Differences);
        Assert.Empty(theTally.HistoryDifferences);
        KnownDifferences.Check(output, theTally.KeptWalls, theKeptWalls ?? new Dictionary<string, string>());
    }
}
