// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Objects;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using System.Globalization;
using Xunit.Abstractions;

namespace Kerf.Kernel.Oracle.Tests;

/// <summary>
/// The seven Geom2dGcc solvers build123d.NET binds (Circ2d2TanRad, Circ2d2TanOn, Circ2d3Tan, Circ2dTanCen,
/// Circ2dTanOnRad, Lin2d2Tan, Lin2dTanObl), every bound constructor, against native OCCT on random arguments: lines,
/// circles, ellipses, B-splines, offset curves (of ellipses, circles and smooth B-splines) and trimmed curves (of
/// circles, ellipses and B-splines), each with a random qualifier, and points. Analytic arguments go through GccAna,
/// the others through the Geo and Iter solvers.
/// </summary>
/// <remarks>
/// <para>
/// Each case's results are written on both sides as named tokens (every double as its 64 bits): the exception a
/// constructor throws, IsDone, NbSolutions, then for each solution the circle or line, each tangency (or the exception
/// the accessor throws), IsTheSame and CenterOn3. WhichQualifier isn't bound. Native's 2D offset curves aren't bound
/// either: both sides read them as the pcurve of an edge from the same BRep file the port writes.
/// </para>
/// <para>
/// Results OCCT leaves uninitialised are masked (decision 5980), and whole cases whose native results depend on
/// uninitialised memory are attributed by kind; every other token must be identical.
/// </para>
/// </remarks>
public sealed partial class Geom2dGccOracleTests(ITestOutputHelper output) : IDisposable
{
    private static readonly int CasesPerConstructor = Tape.Cases(500, 167);

    private readonly string myDirectory = Directory.CreateTempSubdirectory("occtnet-gcc-").FullName;
    private int myFileNumber;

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

    private enum Kind { Line, Circle, Ellipse, BSpline, Offset, Trimmed }

    /// <summary>A 2D curve argument, built identically on both sides, and its qualifier.</summary>
    private sealed class Arg
    {
        public Kind Kind;
        public double Px, Py, Dx, Dy, R1, R2, Offset, U1, U2;
        public bool Sense = true;
        public BSplineSpec? BSpline;
        public Arg? Basis;
        public global::Kerf.Engine.Construction.Constraints.Qualifier Q;
        public string Name = "";

        /// <summary>True when the adaptor's type is a line or a circle, so that Geom2dGcc dispatches to GccAna.</summary>
        public bool IsAnalytic => Kind is Kind.Line or Kind.Circle || (Kind == Kind.Trimmed && Basis!.IsAnalytic);

        public bool IsCircle => Kind == Kind.Circle || (Kind == Kind.Trimmed && Basis!.IsCircle);

        public bool IsLine => Kind == Kind.Line || (Kind == Kind.Trimmed && Basis!.IsLine);
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Inputs

    private static (double X, double Y) RawDir(Oracle theO)
    {
        Xy aV = GeomOracleInputs.RawDir2d(theO);
        return (aV.X(), aV.Y());
    }

    private static Arg RandomArg(Oracle theO, bool theAllowFreeForm = true)
    {
        int aK = theAllowFreeForm ? theO.Int(0, 9) : theO.Int(0, 3);
        Kind aKind = aK switch
        {
            0 or 1 => Kind.Line,
            2 or 3 => Kind.Circle,
            4 => Kind.Ellipse,
            5 or 6 => Kind.BSpline,
            7 => Kind.Offset,
            _ => Kind.Trimmed,
        };
        Arg anA = BaseArg(theO, aKind);
        int aQ = theO.Int(0, 6);
        anA.Q = aQ switch
        {
            0 or 1 or 2 => global::Kerf.Engine.Construction.Constraints.Qualifier.Unqualified,
            3 => global::Kerf.Engine.Construction.Constraints.Qualifier.Enclosing,
            4 => global::Kerf.Engine.Construction.Constraints.Qualifier.Enclosed,
            _ => global::Kerf.Engine.Construction.Constraints.Qualifier.Outside,
        };
        return anA;
    }

    private static Arg BaseArg(Oracle theO, Kind theKind)
    {
        var anA = new Arg { Kind = theKind };
        anA.Px = theO.Real(-8, 8);
        anA.Py = theO.Real(-8, 8);
        (anA.Dx, anA.Dy) = RawDir(theO);
        anA.Sense = theO.Int(0, 3) != 0;
        switch (theKind)
        {
            case Kind.Line:
                anA.Name = "line";
                break;
            case Kind.Circle:
                anA.R1 = theO.Bool() ? theO.Real(0.5, 6) : theO.Int(1, 6);
                anA.Name = "circle";
                break;
            case Kind.Ellipse:
                anA.R1 = theO.Real(1, 7);
                anA.R2 = theO.Real(0.3, anA.R1);
                anA.Name = "ellipse";
                break;
            case Kind.BSpline:
                anA.BSpline = Geom2dOracle.RandomBSpline(theO);
                anA.Name = $"bspline{anA.BSpline.Degree}";
                break;
            case Kind.Offset:
            {
                int aB = theO.Int(0, 2);
                anA.Basis = aB switch
                {
                    0 => BaseArg(theO, Kind.Circle),
                    1 => BaseArg(theO, Kind.Ellipse),
                    _ => SmoothBSpline(theO),
                };
                anA.Offset = theO.Bool() ? theO.Real(0.2, 2) : -theO.Real(0.2, 0.9 * MinRadius(anA.Basis));
                anA.Name = "offset of " + anA.Basis.Name;
                break;
            }
            default:
            {
                int aB = theO.Int(0, 3);
                anA.Basis = BaseArg(theO, aB switch { 0 => Kind.Circle, 1 => Kind.Ellipse, 2 => Kind.Line, _ => Kind.BSpline });
                Curve2D aC = BuildPort(anA.Basis);
                double aFirst = global::Kerf.Engine.Foundation.Precision.IsInfinite(aC.FirstParameter) ? -15 : aC.FirstParameter;
                double aLast = global::Kerf.Engine.Foundation.Precision.IsInfinite(aC.LastParameter) ? 15 : aC.LastParameter;
                double a = theO.Real(aFirst, aLast), b = theO.Real(aFirst, aLast);
                if (Math.Abs(a - b) < 0.1 * (aLast - aFirst))
                {
                    b = a + 0.5 * (aLast - aFirst);
                }
                (anA.U1, anA.U2) = a < b || aC.IsPeriodic ? (a, b) : (b, a);
                if (!aC.IsPeriodic)
                {
                    anA.U2 = Math.Min(anA.U2, aLast);
                }
                anA.Name = "trimmed " + anA.Basis.Name;
                break;
            }
        }
        return anA;
    }

    private static double MinRadius(Arg theA) => theA.Kind switch
    {
        Kind.Circle => theA.R1,
        Kind.Ellipse => theA.R2 * theA.R2 / theA.R1,
        _ => 0.3,
    };

    /// <summary>A B-spline of degree 2 to 5 with simple knots (at least C1), a valid offset basis.</summary>
    private static Arg SmoothBSpline(Oracle theO)
    {
        while (true)
        {
            BSplineSpec aS = Geom2dOracle.RandomBSpline(theO, null, true);
            bool aSmooth = aS.Degree >= 2;
            for (int i = 1; i < aS.Mults.Length - 1; i++)
            {
                aSmooth &= aS.Mults[i] < aS.Degree;
            }
            if (aSmooth)
            {
                return new Arg { Kind = Kind.BSpline, BSpline = aS, Name = $"bspline{aS.Degree}" };
            }
        }
    }

    private static Curve2D BuildPort(Arg theA)
    {
        switch (theA.Kind)
        {
            case Kind.Line:
                return new LineCurve2D(new Point2D(theA.Px, theA.Py), new Direction2D(theA.Dx, theA.Dy));
            case Kind.Circle:
                return new CircleCurve2D(new Axis2D(new Point2D(theA.Px, theA.Py), new Direction2D(theA.Dx, theA.Dy)), theA.R1, theA.Sense);
            case Kind.Ellipse:
                return new EllipseCurve2D(new Axis2D(new Point2D(theA.Px, theA.Py), new Direction2D(theA.Dx, theA.Dy)), theA.R1, theA.R2,
                                          theA.Sense);
            case Kind.BSpline:
                return Geom2dOracle.ToPort(theA.BSpline!);
            case Kind.Offset:
                return new OffsetCurve2D(BuildPort(theA.Basis!), theA.Offset);
            default:
                return new TrimmedCurve2D(BuildPort(theA.Basis!), theA.U1, theA.U2);
        }
    }

    private static N.Geom2d_Curve BuildNative(Arg theA)
    {
        switch (theA.Kind)
        {
            case Kind.Line:
            {
                using var aP = new N.gp_Pnt2d(theA.Px, theA.Py);
                using var aD = new N.gp_Dir2d(theA.Dx, theA.Dy);
                return new N.Geom2d_Line(aP, aD);
            }
            case Kind.Circle:
            case Kind.Ellipse:
            {
                using var aP = new N.gp_Pnt2d(theA.Px, theA.Py);
                using var aD = new N.gp_Dir2d(theA.Dx, theA.Dy);
                using var anAx = new N.gp_Ax2d(aP, aD);
                return theA.Kind == Kind.Circle
                           ? new N.Geom2d_Circle(anAx, theA.R1, theA.Sense)
                           : new N.Geom2d_Ellipse(anAx, theA.R1, theA.R2, theA.Sense);
            }
            case Kind.BSpline:
                return Geom2dOracle.ToNative(theA.BSpline!);
            case Kind.Trimmed:
                return new N.Geom2d_TrimmedCurve(BuildNative(theA.Basis!), theA.U1, theA.U2);
            default:
                throw new InvalidOperationException("offset curves go through a file");
        }
    }

    /// <summary>
    /// The curve of an argument on both sides. Offset curves (not bound natively) are the pcurve of an edge on a plane
    /// face, written by the port and read by both sides; directions are checked to be the same bits on both sides.
    /// </summary>
    private (N.Geom2d_Curve Native, Curve2D Port)? Build(Arg theA)
    {
        if (theA.Kind == Kind.Offset)
        {
            Curve2D anOffset = BuildPort(theA);
            var aPlane = new PlaneSurface(new CoordinateSystem());
            Face aFace = new MakeFace(aPlane, -50, 50, -50, 50, 1e-7).Face();
            Edge anEdge = new MakeEdge(anOffset, Tool.Surface(aFace)!).Edge();
            string aFile = Path.Combine(myDirectory, $"c{myFileNumber++}.brep");
            Assert.True(BrepTools.Write(Builder.MakeCompound(aFace, anEdge), aFile));
            Assert.True(BrepTools.Read(out Shape aPShape, aFile));
            Face aPF = ShapeCasts.Face(new Explorer(aPShape, ShapeType.Face).Current());
            // The free edge is the last one met (after the face's four).
            Shape aPLast = new();
            for (var anEx = new Explorer(aPShape, ShapeType.Edge); anEx.More(); anEx.Next())
            {
                aPLast = anEx.Current();
            }
            Edge aPE = ShapeCasts.Edge(aPLast);
            Curve2D aP = Tool.CurveOnSurface(aPE, aPF, out _, out _)!;
            var aNShape = new N.TopoDS_Shape();
            using (var aBuilder = new N.BRep_Builder())
            {
                Assert.True(N.BRepTools.Read(aNShape, aFile, aBuilder));
            }
            using var aFX = new N.TopExp_Explorer(aNShape, N.TopAbs_ShapeEnum.TopAbs_FACE);
            using var aEX = new N.TopExp_Explorer(aNShape, N.TopAbs_ShapeEnum.TopAbs_EDGE);
            N.TopoDS_Shape aNLast = aEX.Current();
            for (; aEX.More(); aEX.Next())
            {
                aNLast = aEX.Current();
            }
            double f = 0, l = 0;
            N.Geom2d_Curve aN = N.BRep_Tool.CurveOnSurface(N.TopoDS.Edge(aNLast), N.TopoDS.Face(aFX.Current()), ref f, ref l)!;
            Assert.True(aP is OffsetCurve2D, theA.Name + " read as " + global::Kerf.Engine.Foundation.OcctTypeNames.Of(aP.GetType()));
            return (aN, aP);
        }
        N.Geom2d_Curve aNative = BuildNative(theA);
        Curve2D aPort = BuildPort(theA);
        // The same directions on both sides (native's normalisation can differ in the last bit): else redraw.
        if (theA.Kind is Kind.Line or Kind.Circle or Kind.Ellipse
            || (theA.Kind == Kind.Trimmed && theA.Basis!.Kind != Kind.BSpline))
        {
            using var aNA = new N.Geom2dAdaptor_Curve(aNative);
            var aPA = new CurveAdaptor2D(aPort);
            double u = theA.Kind == Kind.Trimmed ? theA.U1 : 0.7;
            using N.gp_Pnt2d aNP = aNA.Value(u);
            Point2D aPP = aPA.Value(u);
            if (aNP.X() != aPP.X || aNP.Y() != aPP.Y)
            {
                return null;
            }
        }
        return (aNative, aPort);
    }

    private static double StartParam(Oracle theO, Curve2D theC)
    {
        double aFirst = theC.FirstParameter, aLast = theC.LastParameter;
        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(aFirst) || global::Kerf.Engine.Foundation.Precision.IsInfinite(aLast))
        {
            return theO.Real(-10, 10);
        }
        return theO.Real(aFirst, aLast);
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Results as tokens

    internal sealed class Rec
    {
        public readonly List<(string Name, string Value)> T = [];

        public void D(string theName, double theV)
            => T.Add((theName, double.IsNaN(theV) ? "NaN" : BitConverter.DoubleToInt64Bits(theV).ToString("X16", CultureInfo.InvariantCulture)));

        public void I(string theName, int theV) => T.Add((theName, theV.ToString(CultureInfo.InvariantCulture)));

        public void B(string theName, bool theV) => T.Add((theName, theV ? "1" : "0"));

        public void Throw(string theName, string theType) => T.Add((theName, "throws " + theType));

        public void Try(string theName, Action theA)
        {
            try
            {
                theA();
            }
            catch (N.OcctException anE)
            {
                Throw(theName, anE.IsFault ? "fault" : anE.OcctType);
            }
            catch (Exception anE) when (Refusal.IsFailure(anE) || anE is NullReferenceException or IndexOutOfRangeException)
            {
                Throw(theName, anE switch
                {
                    NullReferenceException => "fault",
                    IndexOutOfRangeException => "Standard_OutOfRange",
                    _ => global::Kerf.Engine.Foundation.OcctTypeNames.Of(Refusal.Unwrapped(anE).GetType()),
                });
            }
        }

        public void P(string theName, N.gp_Pnt2d theP)
        {
            D(theName + ".x", theP.X());
            D(theName + ".y", theP.Y());
        }

        public void P(string theName, in Point2D theP)
        {
            D(theName + ".x", theP.X);
            D(theName + ".y", theP.Y);
        }

        public void Circ(string theName, N.gp_Circ2d theC)
        {
            using N.gp_Pnt2d aL = theC.Location();
            using N.gp_Ax2d aX = theC.XAxis();
            using N.gp_Dir2d aXD = aX.Direction();
            using N.gp_Ax2d aY = theC.YAxis();
            using N.gp_Dir2d aYD = aY.Direction();
            P(theName + ".loc", aL);
            D(theName + ".xd.x", aXD.X());
            D(theName + ".xd.y", aXD.Y());
            D(theName + ".yd.x", aYD.X());
            D(theName + ".yd.y", aYD.Y());
            D(theName + ".r", theC.Radius());
        }

        public void Circ(string theName, in Circle2D theC)
        {
            P(theName + ".loc", theC.Location);
            D(theName + ".xd.x", theC.XAxis.Direction.X);
            D(theName + ".xd.y", theC.XAxis.Direction.Y);
            D(theName + ".yd.x", theC.YAxis.Direction.X);
            D(theName + ".yd.y", theC.YAxis.Direction.Y);
            D(theName + ".r", theC.Radius);
        }

        public void Lin(string theName, N.gp_Lin2d theL)
        {
            using N.gp_Pnt2d aL = theL.Location();
            using N.gp_Dir2d aD = theL.Direction();
            P(theName + ".loc", aL);
            D(theName + ".d.x", aD.X());
            D(theName + ".d.y", aD.Y());
        }

        public void Lin(string theName, in Line2D theL)
        {
            P(theName + ".loc", theL.Location);
            D(theName + ".d.x", theL.Direction.X);
            D(theName + ".d.y", theL.Direction.Y);
        }
    }

    internal delegate void NTan(int theI, ref double theParSol, ref double theParArg, N.gp_Pnt2d thePnt);

    internal delegate void PTan(int theI, out double theParSol, out double theParArg, out Point2D thePnt);

    internal delegate void NCen(int theI, ref double theParArg, N.gp_Pnt2d thePnt);

    internal delegate void PCen(int theI, out double theParArg, out Point2D thePnt);

    /// <summary>The accessors of one native solver, as the bindings give them.</summary>
    internal sealed record NSolver(Func<bool> IsDone, Func<int> NbSolutions, Action<Rec, int> Solution, NTan[] Tangency,
                                  Func<int, bool>[] IsTheSame, NCen? CenterOn3);

    internal sealed record PSolver(Func<bool> IsDone, Func<int> NbSolutions, Action<Rec, int> Solution, PTan[] Tangency,
                                  Func<int, bool>[] IsTheSame, PCen? CenterOn3);

    private static void Record(Rec theR, NSolver theS)
    {
        theR.B("done", theS.IsDone());
        int aNb = theS.NbSolutions();
        theR.I("nb", aNb);
        for (int i = 1; i <= aNb; i++)
        {
            int anI = i;
            theR.Try($"s.{i}", () => theS.Solution(theR, anI));
            for (int k = 0; k < theS.Tangency.Length; k++)
            {
                int aK = k;
                theR.Try($"t{k + 1}.{i}", () =>
                {
                    double a = 0, b = 0;
                    using var aP = new N.gp_Pnt2d();
                    theS.Tangency[aK](anI, ref a, ref b, aP);
                    theR.D($"t{aK + 1}.{anI}.parsol", a);
                    theR.D($"t{aK + 1}.{anI}.pararg", b);
                    theR.P($"t{aK + 1}.{anI}.pnt", aP);
                });
            }
            for (int k = 0; k < theS.IsTheSame.Length; k++)
            {
                int aK = k;
                theR.Try($"same{k + 1}.{i}", () => theR.B($"same{aK + 1}.{anI}", theS.IsTheSame[aK](anI)));
            }
            if (theS.CenterOn3 is not null)
            {
                theR.Try($"c3.{i}", () =>
                {
                    double a = 0;
                    using var aP = new N.gp_Pnt2d();
                    theS.CenterOn3(anI, ref a, aP);
                    theR.D($"c3.{anI}.pararg", a);
                    theR.P($"c3.{anI}.pnt", aP);
                });
            }
        }
    }

    private static void Record(Rec theR, PSolver theS)
    {
        theR.B("done", theS.IsDone());
        int aNb = theS.NbSolutions();
        theR.I("nb", aNb);
        for (int i = 1; i <= aNb; i++)
        {
            int anI = i;
            theR.Try($"s.{i}", () => theS.Solution(theR, anI));
            for (int k = 0; k < theS.Tangency.Length; k++)
            {
                int aK = k;
                theR.Try($"t{k + 1}.{i}", () =>
                {
                    theS.Tangency[aK](anI, out double a, out double b, out Point2D aP);
                    theR.D($"t{aK + 1}.{anI}.parsol", a);
                    theR.D($"t{aK + 1}.{anI}.pararg", b);
                    theR.P($"t{aK + 1}.{anI}.pnt", aP);
                });
            }
            for (int k = 0; k < theS.IsTheSame.Length; k++)
            {
                int aK = k;
                theR.Try($"same{k + 1}.{i}", () => theR.B($"same{aK + 1}.{anI}", theS.IsTheSame[aK](anI)));
            }
            if (theS.CenterOn3 is not null)
            {
                theR.Try($"c3.{i}", () =>
                {
                    theS.CenterOn3(anI, out double a, out Point2D aP);
                    theR.D($"c3.{anI}.pararg", a);
                    theR.P($"c3.{anI}.pnt", aP);
                });
            }
        }
    }

    // Native solvers' circles and lines
    private static Action<Rec, int> NCircles(Func<int, N.gp_Circ2d> theSol) => (r, i) =>
    {
        using N.gp_Circ2d aC = theSol(i);
        r.Circ($"s.{i}", aC);
    };

    private static Action<Rec, int> PCircles(Func<int, Circle2D> theSol) => (r, i) => r.Circ($"s.{i}", theSol(i));

    // ---------------------------------------------------------------------------------------------------------------
    // Cases

    /// <summary>
    /// One random case of a constructor: draws its arguments, builds both solvers in <paramref name="theRunNative"/> and
    /// <paramref name="theRunPort"/>, and returns both records (a constructor's exception is the record's one token).
    /// </summary>
    private sealed class Case
    {
        public required string Ctor;
        public required string Description;
        public required Func<Rec> Native;
        public required Func<Rec> Port;

        /// <summary>Token names (prefixes before the solution index) whose values OCCT leaves uninitialised.</summary>
        public Func<string, bool> Masked = _ => false;

        /// <summary>Why native's results may differ in this case (null: they mustn't).</summary>
        public string? Attribution;

        /// <summary>Whether the attribution explains these differences (by default, any).</summary>
        public Func<List<string>, bool> Explained = _ => true;

        /// <summary>
        /// The laws of a solver Kerf corrected (unit 10K4), with the decision: a difference from native is intended when
        /// the port obeys them and keeps native's solutions that do (Geom2dGccOracleTests.Laws.cs).
        /// </summary>
        public Laws? Laws;

        /// <summary>The laws of a line solver Kerf corrected, as <see cref="Laws"/>.</summary>
        public LineLaws? LineLaws;

        public string? Corrected;
    }

    internal static Rec RunNative(Func<NSolver> theCtor)
    {
        var aR = new Rec();
        NSolver? aS = null;
        aR.Try("ctor", () => aS = theCtor());
        if (aS is not null)
        {
            Record(aR, aS);
        }
        return aR;
    }

    internal static Rec RunPort(Func<PSolver> theCtor)
    {
        var aR = new Rec();
        PSolver? aS = null;
        aR.Try("ctor", () => aS = theCtor());
        if (aS is not null)
        {
            Record(aR, aS);
        }
        return aR;
    }

    private static N.Geom2dGcc_QualifiedCurve NQ(N.Geom2d_Curve theC, global::Kerf.Engine.Construction.Constraints.Qualifier theQ)
    {
        using var anAd = new N.Geom2dAdaptor_Curve(theC);
        return new N.Geom2dGcc_QualifiedCurve(anAd, (N.GccEnt_Position)(int)theQ);
    }

    private static global::Kerf.Engine.Construction.Constraints.QualifiedCurve PQ(Curve2D theC, global::Kerf.Engine.Construction.Constraints.Qualifier theQ) => new(new CurveAdaptor2D(theC), theQ);

    private static string Describe(params Arg[] theArgs)
        => string.Join(", ", theArgs.Select(a => a.Name + " " + global::Kerf.Engine.Construction.Constraints.GccEnt.PositionToString(a.Q).Replace("GccEnt_", "", StringComparison.Ordinal)));

    private (Arg A, N.Geom2d_Curve N, Curve2D P) Draw(Oracle theO, bool theAllowFreeForm = true)
    {
        while (true)
        {
            Arg anA = RandomArg(theO, theAllowFreeForm);
            var aB = Build(anA);
            if (aB is not null)
            {
                return (anA, aB.Value.Native, aB.Value.Port);
            }
        }
    }

    private static (double X, double Y) RandomPoint(Oracle theO) => (theO.Real(-8, 8), theO.Real(-8, 8));

    internal static NSolver NCirc2d2TanRad(N.Geom2dGcc_Circ2d2TanRad s)
        => new(s.IsDone, s.NbSolutions, NCircles(s.ThisSolution), [s.Tangency1, s.Tangency2], [s.IsTheSame1, s.IsTheSame2], null);

    internal static PSolver PCirc2d2TanRad(global::Kerf.Engine.Construction.Constraints.Circ2d2TanRad s)
        => new(() => s.IsDone, () => s.SolutionCount, PCircles(s.ThisSolution), [s.Tangency1, s.Tangency2], [s.IsTheSame1, s.IsTheSame2], null);

    internal static NSolver NCirc2d2TanOn(N.Geom2dGcc_Circ2d2TanOn s)
        => new(s.IsDone, s.NbSolutions, NCircles(s.ThisSolution), [s.Tangency1, s.Tangency2], [s.IsTheSame1, s.IsTheSame2],
               s.CenterOn3);

    internal static PSolver PCirc2d2TanOn(global::Kerf.Engine.Construction.Constraints.Circ2d2TanOn s)
        => new(() => s.IsDone, () => s.SolutionCount, PCircles(s.ThisSolution), [s.Tangency1, s.Tangency2], [s.IsTheSame1, s.IsTheSame2],
               s.CenterOn3);

    internal static NSolver NCirc2d3Tan(N.Geom2dGcc_Circ2d3Tan s)
        => new(s.IsDone, s.NbSolutions, NCircles(s.ThisSolution), [s.Tangency1, s.Tangency2, s.Tangency3],
               [s.IsTheSame1, s.IsTheSame2, s.IsTheSame3], null);

    internal static PSolver PCirc2d3Tan(global::Kerf.Engine.Construction.Constraints.Circ2d3Tan s)
        => new(() => s.IsDone, () => s.SolutionCount, PCircles(s.ThisSolution), [s.Tangency1, s.Tangency2, s.Tangency3],
               [s.IsTheSame1, s.IsTheSame2, s.IsTheSame3], null);

    internal static NSolver NCirc2dTanCen(N.Geom2dGcc_Circ2dTanCen s)
        => new(s.IsDone, s.NbSolutions, NCircles(s.ThisSolution), [s.Tangency1], [s.IsTheSame1], null);

    internal static PSolver PCirc2dTanCen(global::Kerf.Engine.Construction.Constraints.Circ2dTanCen s)
        => new(() => s.IsDone, () => s.SolutionCount, PCircles(s.ThisSolution), [s.Tangency1], [s.IsTheSame1], null);

    internal static NSolver NCirc2dTanOnRad(N.Geom2dGcc_Circ2dTanOnRad s)
        => new(s.IsDone, s.NbSolutions, NCircles(s.ThisSolution), [s.Tangency1], [s.IsTheSame1], s.CenterOn3);

    internal static PSolver PCirc2dTanOnRad(global::Kerf.Engine.Construction.Constraints.Circ2dTanOnRad s)
        => new(() => s.IsDone, () => s.SolutionCount, PCircles(s.ThisSolution), [s.Tangency1], [s.IsTheSame1], s.CenterOn3);

    internal static NSolver NLin2d2Tan(N.Geom2dGcc_Lin2d2Tan s)
        => new(s.IsDone, s.NbSolutions, (r, i) =>
        {
            using N.gp_Lin2d aL = s.ThisSolution(i);
            r.Lin($"s.{i}", aL);
        }, [s.Tangency1, s.Tangency2], [], null);

    internal static PSolver PLin2d2Tan(global::Kerf.Engine.Construction.Constraints.Lin2d2Tan s)
        => new(() => s.IsDone, () => s.SolutionCount, (r, i) => r.Lin($"s.{i}", s.ThisSolution(i)), [s.Tangency1, s.Tangency2], [], null);

    internal static NSolver NLin2dTanObl(N.Geom2dGcc_Lin2dTanObl s)
        => new(s.IsDone, s.NbSolutions, (r, i) =>
        {
            using N.gp_Lin2d aL = s.ThisSolution(i);
            r.Lin($"s.{i}", aL);
        }, [s.Tangency1, s.Intersection2], [], null);

    internal static PSolver PLin2dTanObl(global::Kerf.Engine.Construction.Constraints.Lin2dTanObl s)
        => new(() => s.IsDone, () => s.SolutionCount, (r, i) => r.Lin($"s.{i}", s.ThisSolution(i)), [s.Tangency1, s.Intersection2], [], null);

    private static bool Starts(string theName, params string[] thePrefixes) => thePrefixes.Any(p => theName.StartsWith(p, StringComparison.Ordinal));

    /// <summary>Every bound constructor, as a generator of random cases.</summary>
    private IEnumerable<(string Ctor, Func<Oracle, Case> Make)> Constructors()
    {
        // Circ2d2TanRad
        yield return ("Circ2d2TanRad(curve, curve)", o =>
        {
            var (a1, n1, p1) = Draw(o);
            var (a2, n2, p2) = Draw(o);
            double r = o.Real(0.2, 6), tol = o.Bool() ? 1e-7 : 1e-4;
            var c = new Case
            {
                Ctor = "Circ2d2TanRad(curve, curve)",
                Description = Describe(a1, a2) + $", r {r}",
                Native = () => RunNative(() => NCirc2d2TanRad(new N.Geom2dGcc_Circ2d2TanRad(NQ(n1, a1.Q), NQ(n2, a2.Q), r, tol))),
                Port = () => RunPort(() => PCirc2d2TanRad(new global::Kerf.Engine.Construction.Constraints.Circ2d2TanRad(PQ(p1, a1.Q), PQ(p2, a2.Q), r, tol))),
                Laws = new([L(a1, p1), L(a2, p2)], null, r, tol),
                Corrected = "GccAna_Circ2d2TanRad and Geom2dGcc_Circ2d2TanRad (decisions 1542 and 1545)",
            };
            if (a1.IsCircle && a2.IsCircle)
            {
                // GccAna_Circ2d2TanRad(circle, circle) left TheSame2(1) unset natively (decision 781).
                c.Masked = n => Starts(n, "same2.", "t2.");
            }
            return c;
        });
        yield return ("Circ2d2TanRad(curve, point)", o =>
        {
            var (a1, n1, p1) = Draw(o);
            var (x, y) = RandomPoint(o);
            double r = o.Real(0.2, 6), tol = o.Bool() ? 1e-7 : 1e-4;
            return new Case
            {
                Ctor = "Circ2d2TanRad(curve, point)",
                Description = Describe(a1) + $", point ({x}, {y}), r {r}",
                Native = () => RunNative(() => NCirc2d2TanRad(new N.Geom2dGcc_Circ2d2TanRad(NQ(n1, a1.Q), new N.Geom2d_CartesianPoint(x, y), r, tol))),
                Port = () => RunPort(() => PCirc2d2TanRad(new global::Kerf.Engine.Construction.Constraints.Circ2d2TanRad(PQ(p1, a1.Q), new CartesianPoint2(x, y), r, tol))),
                Laws = new([L(a1, p1), L(x, y)], null, r, tol),
                Corrected = "GccAna_Circ2d2TanRad and Geom2dGcc_Circ2d2TanRad (decisions 1542 and 1545)",
            };
        });
        yield return ("Circ2d2TanRad(point, point)", o =>
        {
            var (x1, y1) = RandomPoint(o);
            var (x2, y2) = RandomPoint(o);
            double r = o.Real(0.2, 9), tol = o.Bool() ? 1e-7 : 1e-4;
            return new Case
            {
                Ctor = "Circ2d2TanRad(point, point)",
                Description = $"({x1}, {y1}), ({x2}, {y2}), r {r}",
                Native = () => RunNative(() => NCirc2d2TanRad(new N.Geom2dGcc_Circ2d2TanRad(new N.Geom2d_CartesianPoint(x1, y1), new N.Geom2d_CartesianPoint(x2, y2), r, tol))),
                Port = () => RunPort(() => PCirc2d2TanRad(new global::Kerf.Engine.Construction.Constraints.Circ2d2TanRad(new CartesianPoint2(x1, y1), new CartesianPoint2(x2, y2), r, tol))),
            };
        });

        // Circ2d2TanOn
        yield return ("Circ2d2TanOn(curve, curve, on)", o =>
        {
            var (a1, n1, p1) = Draw(o);
            var (a2, n2, p2) = Draw(o);
            var (a3, n3, p3) = Draw(o);
            double tol = o.Bool() ? 1e-7 : 1e-4;
            double u1 = StartParam(o, p1), u2 = StartParam(o, p2), u3 = StartParam(o, p3);
            var c = new Case
            {
                Ctor = "Circ2d2TanOn(curve, curve, on)",
                Description = Describe(a1, a2) + ", on " + a3.Name,
                Native = () => RunNative(() =>
                {
                    using var anOn = new N.Geom2dAdaptor_Curve(n3);
                    return NCirc2d2TanOn(new N.Geom2dGcc_Circ2d2TanOn(NQ(n1, a1.Q), NQ(n2, a2.Q), anOn, tol, u1, u2, u3));
                }),
                Port = () => RunPort(() => PCirc2d2TanOn(new global::Kerf.Engine.Construction.Constraints.Circ2d2TanOn(PQ(p1, a1.Q), PQ(p2, a2.Q), new CurveAdaptor2D(p3), tol, u1, u2, u3))),
                Laws = new([L(a1, p1), L(a2, p2)], p3, null, tol),
                Corrected = "GccAna_Circ2d2TanOn and Geom2dGcc_Circ2d2TanOn (decisions 1541 and 1545)",
            };
            if (!(a1.IsAnalytic && a2.IsAnalytic && a3.IsAnalytic))
            {
                // The Iter branches never write parcen3 (CenterOn3's parameter).
                c.Masked = n => n.StartsWith("c3.", StringComparison.Ordinal) && n.EndsWith(".pararg", StringComparison.Ordinal);
            }
            return c;
        });
        yield return ("Circ2d2TanOn(curve, point, on)", o =>
        {
            var (a1, n1, p1) = Draw(o);
            var (x, y) = RandomPoint(o);
            var (a3, n3, p3) = Draw(o);
            double tol = o.Bool() ? 1e-7 : 1e-4;
            double u1 = StartParam(o, p1), u3 = StartParam(o, p3);
            var c = new Case
            {
                Ctor = "Circ2d2TanOn(curve, point, on)",
                Description = Describe(a1) + $", point ({x}, {y}), on " + a3.Name,
                Native = () => RunNative(() =>
                {
                    using var anOn = new N.Geom2dAdaptor_Curve(n3);
                    return NCirc2d2TanOn(new N.Geom2dGcc_Circ2d2TanOn(NQ(n1, a1.Q), new N.Geom2d_CartesianPoint(x, y), anOn, tol, u1, u3));
                }),
                Port = () => RunPort(() => PCirc2d2TanOn(new global::Kerf.Engine.Construction.Constraints.Circ2d2TanOn(PQ(p1, a1.Q), new CartesianPoint2(x, y), new CurveAdaptor2D(p3), tol, u1, u3))),
                Laws = new([L(a1, p1), L(x, y)], p3, null, tol),
                Corrected = "GccAna_Circ2d2TanOn and Geom2dGcc_Circ2d2TanOn (decisions 1541 and 1545)",
            };
            if (a1.IsCircle && a3.IsLine)
            {
                // GccAna_Circ2d2TanOn(circle, point, line) leaves pararg1/pararg2 unset on some paths (decision 781).
                c.Masked = n => Starts(n, "t1.", "t2.") && n.EndsWith(".pararg", StringComparison.Ordinal);
            }
            else if (!(a1.IsAnalytic && a3.IsAnalytic))
            {
                // Circ2d2TanOnIter's point constructors gave math_FunctionSetRoot 3-vectors for a 4-variable function:
                // native threw Standard_DimensionError; the port solves them (Kerf decision 1545), judged by the laws.
                c.Masked = n => n.StartsWith("c3.", StringComparison.Ordinal) && n.EndsWith(".pararg", StringComparison.Ordinal);
            }
            return c;
        });
        yield return ("Circ2d2TanOn(point, point, on)", o =>
        {
            var (x1, y1) = RandomPoint(o);
            var (x2, y2) = RandomPoint(o);
            var (a3, n3, p3) = Draw(o);
            double tol = o.Bool() ? 1e-7 : 1e-4;
            return new Case
            {
                Ctor = "Circ2d2TanOn(point, point, on)",
                Description = $"({x1}, {y1}), ({x2}, {y2}), on " + a3.Name,
                Native = () => RunNative(() =>
                {
                    using var anOn = new N.Geom2dAdaptor_Curve(n3);
                    return NCirc2d2TanOn(new N.Geom2dGcc_Circ2d2TanOn(new N.Geom2d_CartesianPoint(x1, y1), new N.Geom2d_CartesianPoint(x2, y2), anOn, tol));
                }),
                Port = () => RunPort(() => PCirc2d2TanOn(new global::Kerf.Engine.Construction.Constraints.Circ2d2TanOn(new CartesianPoint2(x1, y1), new CartesianPoint2(x2, y2), new CurveAdaptor2D(p3), tol))),
                Laws = new([L(x1, y1), L(x2, y2)], p3, null, tol),
                Corrected = "GccAna_Circ2d2TanOn and Geom2dGcc_Circ2d2TanOn (decisions 1541 and 1545)",
            };
        });

        // Circ2d3Tan
        yield return ("Circ2d3Tan(curve, curve, curve)", o =>
        {
            var (a1, n1, p1) = Draw(o);
            var (a2, n2, p2) = Draw(o);
            var (a3, n3, p3) = Draw(o);
            double tol = o.Bool() ? 1e-7 : 1e-4;
            double u1 = StartParam(o, p1), u2 = StartParam(o, p2), u3 = StartParam(o, p3);
            var c = new Case
            {
                Ctor = "Circ2d3Tan(curve, curve, curve)",
                Description = Describe(a1, a2, a3),
                Native = () => RunNative(() => NCirc2d3Tan(new N.Geom2dGcc_Circ2d3Tan(NQ(n1, a1.Q), NQ(n2, a2.Q), NQ(n3, a3.Q), tol, u1, u2, u3))),
                Port = () => RunPort(() => PCirc2d3Tan(new global::Kerf.Engine.Construction.Constraints.Circ2d3Tan(PQ(p1, a1.Q), PQ(p2, a2.Q), PQ(p3, a3.Q), tol, u1, u2, u3))),
                Laws = new([L(a1, p1), L(a2, p2), L(a3, p3)], null, null, tol),
                Corrected = "GccAna_Circ2d3Tan (decision 1540)",
            };
            if (!(a1.IsAnalytic && a2.IsAnalytic && a3.IsAnalytic))
            {
                c.Attribution = "FunctionTanCuCuCu's empty Values: math_FunctionSetRoot starts from its uninitialised F and DF";
            }
            return c;
        });
        yield return ("Circ2d3Tan(curve, curve, point)", o =>
        {
            var (a1, n1, p1) = Draw(o);
            var (a2, n2, p2) = Draw(o);
            var (x, y) = RandomPoint(o);
            double tol = o.Bool() ? 1e-7 : 1e-4;
            double u1 = StartParam(o, p1), u2 = StartParam(o, p2);
            var c = new Case
            {
                Ctor = "Circ2d3Tan(curve, curve, point)",
                Description = Describe(a1, a2) + $", point ({x}, {y})",
                Native = () => RunNative(() => NCirc2d3Tan(new N.Geom2dGcc_Circ2d3Tan(NQ(n1, a1.Q), NQ(n2, a2.Q), new N.Geom2d_CartesianPoint(x, y), tol, u1, u2))),
                Port = () => RunPort(() => PCirc2d3Tan(new global::Kerf.Engine.Construction.Constraints.Circ2d3Tan(PQ(p1, a1.Q), PQ(p2, a2.Q), new CartesianPoint2(x, y), tol, u1, u2))),
                Laws = new([L(a1, p1), L(a2, p2), L(x, y)], null, null, tol),
                Corrected = "GccAna_Circ2d3Tan (decision 1540)",
            };
            if (!(a1.IsAnalytic && a2.IsAnalytic))
            {
                c.Attribution = "FunctionTanCuCuCu's empty Values: math_FunctionSetRoot starts from its uninitialised F and DF";
            }
            return c;
        });
        yield return ("Circ2d3Tan(curve, point, point)", o =>
        {
            var (a1, n1, p1) = Draw(o);
            var (x1, y1) = RandomPoint(o);
            var (x2, y2) = RandomPoint(o);
            double tol = o.Bool() ? 1e-7 : 1e-4;
            double u1 = StartParam(o, p1);
            var c = new Case
            {
                Ctor = "Circ2d3Tan(curve, point, point)",
                Description = Describe(a1) + $", ({x1}, {y1}), ({x2}, {y2})",
                Native = () => RunNative(() => NCirc2d3Tan(new N.Geom2dGcc_Circ2d3Tan(NQ(n1, a1.Q), new N.Geom2d_CartesianPoint(x1, y1), new N.Geom2d_CartesianPoint(x2, y2), tol, u1))),
                Port = () => RunPort(() => PCirc2d3Tan(new global::Kerf.Engine.Construction.Constraints.Circ2d3Tan(PQ(p1, a1.Q), new CartesianPoint2(x1, y1), new CartesianPoint2(x2, y2), tol, u1))),
                Laws = new([L(a1, p1), L(x1, y1), L(x2, y2)], null, null, tol),
                Corrected = "GccAna_Circ2d3Tan (decision 1540)",
            };
            if (!a1.IsAnalytic)
            {
                c.Attribution = "FunctionTanCuCuCu's empty Values: math_FunctionSetRoot starts from its uninitialised F and DF";
            }
            return c;
        });
        yield return ("Circ2d3Tan(point, point, point)", o =>
        {
            var (x1, y1) = RandomPoint(o);
            var (x2, y2) = RandomPoint(o);
            var (x3, y3) = RandomPoint(o);
            double tol = o.Bool() ? 1e-7 : 1e-4;
            return new Case
            {
                Ctor = "Circ2d3Tan(point, point, point)",
                Description = $"({x1}, {y1}), ({x2}, {y2}), ({x3}, {y3})",
                Native = () => RunNative(() => NCirc2d3Tan(new N.Geom2dGcc_Circ2d3Tan(new N.Geom2d_CartesianPoint(x1, y1), new N.Geom2d_CartesianPoint(x2, y2), new N.Geom2d_CartesianPoint(x3, y3), tol))),
                Port = () => RunPort(() => PCirc2d3Tan(new global::Kerf.Engine.Construction.Constraints.Circ2d3Tan(new CartesianPoint2(x1, y1), new CartesianPoint2(x2, y2), new CartesianPoint2(x3, y3), tol))),
            };
        });

        // Circ2dTanCen
        yield return ("Circ2dTanCen(curve, centre)", o =>
        {
            var (a1, n1, p1) = Draw(o);
            var (x, y) = RandomPoint(o);
            double tol = o.Bool() ? 1e-7 : 1e-4;
            var c = new Case
            {
                Ctor = "Circ2dTanCen(curve, centre)",
                Description = Describe(a1) + $", centre ({x}, {y})",
                Native = () => RunNative(() => NCirc2dTanCen(new N.Geom2dGcc_Circ2dTanCen(NQ(n1, a1.Q), new N.Geom2d_CartesianPoint(x, y), tol))),
                Port = () => RunPort(() => PCirc2dTanCen(new global::Kerf.Engine.Construction.Constraints.Circ2dTanCen(PQ(p1, a1.Q), new CartesianPoint2(x, y), tol))),
            };
            if (!a1.IsAnalytic)
            {
                c.Attribution = "Circ2dTanCenGeo's uninitialised Index array (one or two solutions)";
                // The port (Index 0 and 0) keeps the nearest extremum only; native, when its Index differ, also the
                // farthest: native then has solutions the port hasn't, never other values for the same ones.
                c.Explained = d => d.All(x => x.StartsWith("nb:", StringComparison.Ordinal) || x.StartsWith("done:", StringComparison.Ordinal)
                                               || x.EndsWith("port -", StringComparison.Ordinal));
            }
            return c;
        });

        // Circ2dTanOnRad
        yield return ("Circ2dTanOnRad(curve, on)", o =>
        {
            var (a1, n1, p1) = Draw(o);
            var (a2, n2, p2) = Draw(o);
            double r = o.Real(0.2, 6), tol = o.Bool() ? 1e-7 : 1e-4;
            return new Case
            {
                Ctor = "Circ2dTanOnRad(curve, on)",
                Description = Describe(a1) + ", on " + a2.Name + $", r {r}",
                Native = () => RunNative(() =>
                {
                    using var anOn = new N.Geom2dAdaptor_Curve(n2);
                    return NCirc2dTanOnRad(new N.Geom2dGcc_Circ2dTanOnRad(NQ(n1, a1.Q), anOn, r, tol));
                }),
                Port = () => RunPort(() => PCirc2dTanOnRad(new global::Kerf.Engine.Construction.Constraints.Circ2dTanOnRad(PQ(p1, a1.Q), new CurveAdaptor2D(p2), r, tol))),
                Laws = new([L(a1, p1)], p2, r, tol),
                Corrected = "GccAna_Circ2dTanOnRad and Geom2dGcc_Circ2dTanOnRadGeo (decisions 1543 and 1547)",
            };
        });
        yield return ("Circ2dTanOnRad(point, on)", o =>
        {
            var (x, y) = RandomPoint(o);
            var (a2, n2, p2) = Draw(o);
            double r = o.Real(0.2, 6), tol = o.Bool() ? 1e-7 : 1e-4;
            var c = new Case
            {
                Ctor = "Circ2dTanOnRad(point, on)",
                Description = $"point ({x}, {y}), on " + a2.Name + $", r {r}",
                Native = () => RunNative(() =>
                {
                    using var anOn = new N.Geom2dAdaptor_Curve(n2);
                    return NCirc2dTanOnRad(new N.Geom2dGcc_Circ2dTanOnRad(new N.Geom2d_CartesianPoint(x, y), anOn, r, tol));
                }),
                Port = () => RunPort(() => PCirc2dTanOnRad(new global::Kerf.Engine.Construction.Constraints.Circ2dTanOnRad(new CartesianPoint2(x, y), new CurveAdaptor2D(p2), r, tol))),
                Laws = new([L(x, y)], p2, r, tol),
                Corrected = "GccAna_Circ2dTanOnRad and Geom2dGcc_Circ2dTanOnRadGeo (decisions 1543 and 1547)",
            };
            if (a2.IsCircle)
            {
                // GccAna_Circ2dTanOnRad(point, circle) writes its second solution into the first (decision 781).
                c.Masked = n => n.Contains(".2", StringComparison.Ordinal);
            }
            return c;
        });

        // Lin2d2Tan
        yield return ("Lin2d2Tan(curve, curve)", o =>
        {
            var (a1, n1, p1) = Draw(o);
            var (a2, n2, p2) = Draw(o);
            double tol = o.Bool() ? 1e-7 : 1e-4;
            return new Case
            {
                Ctor = "Lin2d2Tan(curve, curve)",
                Description = Describe(a1, a2),
                Native = () => RunNative(() => NLin2d2Tan(new N.Geom2dGcc_Lin2d2Tan(NQ(n1, a1.Q), NQ(n2, a2.Q), tol))),
                Port = () => RunPort(() => PLin2d2Tan(new global::Kerf.Engine.Construction.Constraints.Lin2d2Tan(PQ(p1, a1.Q), PQ(p2, a2.Q), tol))),
                LineLaws = new([L(a1, p1), L(a2, p2)], null, 0, tol),
                Corrected = "GccAna_Lin2d2Tan (decision 1544)",
            };
        });
        yield return ("Lin2d2Tan(curve, point)", o =>
        {
            var (a1, n1, p1) = Draw(o);
            var (x, y) = RandomPoint(o);
            double tol = o.Bool() ? 1e-7 : 1e-4;
            return new Case
            {
                Ctor = "Lin2d2Tan(curve, point)",
                Description = Describe(a1) + $", point ({x}, {y})",
                Native = () => RunNative(() =>
                {
                    using var aP = new N.gp_Pnt2d(x, y);
                    return NLin2d2Tan(new N.Geom2dGcc_Lin2d2Tan(NQ(n1, a1.Q), aP, tol));
                }),
                Port = () => RunPort(() => PLin2d2Tan(new global::Kerf.Engine.Construction.Constraints.Lin2d2Tan(PQ(p1, a1.Q), new Point2D(x, y), tol))),
                LineLaws = new([L(a1, p1), L(x, y)], null, 0, tol),
                Corrected = "GccAna_Lin2d2Tan (decision 1544)",
            };
        });
        yield return ("Lin2d2Tan(curve, curve, params)", o =>
        {
            var (a1, n1, p1) = Draw(o);
            var (a2, n2, p2) = Draw(o);
            double tol = o.Bool() ? 1e-7 : 1e-4;
            double u1 = StartParam(o, p1), u2 = StartParam(o, p2);
            return new Case
            {
                Ctor = "Lin2d2Tan(curve, curve, params)",
                Description = Describe(a1, a2) + $", from {u1}, {u2}",
                Native = () => RunNative(() => NLin2d2Tan(new N.Geom2dGcc_Lin2d2Tan(NQ(n1, a1.Q), NQ(n2, a2.Q), tol, u1, u2))),
                Port = () => RunPort(() => PLin2d2Tan(new global::Kerf.Engine.Construction.Constraints.Lin2d2Tan(PQ(p1, a1.Q), PQ(p2, a2.Q), tol, u1, u2))),
                LineLaws = new([L(a1, p1), L(a2, p2)], null, 0, tol),
                Corrected = "GccAna_Lin2d2Tan (decision 1544)",
            };
        });
        yield return ("Lin2d2Tan(curve, point, param)", o =>
        {
            var (a1, n1, p1) = Draw(o);
            var (x, y) = RandomPoint(o);
            double tol = o.Bool() ? 1e-7 : 1e-4;
            double u1 = StartParam(o, p1);
            return new Case
            {
                Ctor = "Lin2d2Tan(curve, point, param)",
                Description = Describe(a1) + $", point ({x}, {y}), from {u1}",
                Native = () => RunNative(() =>
                {
                    using var aP = new N.gp_Pnt2d(x, y);
                    return NLin2d2Tan(new N.Geom2dGcc_Lin2d2Tan(NQ(n1, a1.Q), aP, tol, u1));
                }),
                Port = () => RunPort(() => PLin2d2Tan(new global::Kerf.Engine.Construction.Constraints.Lin2d2Tan(PQ(p1, a1.Q), new Point2D(x, y), tol, u1))),
                LineLaws = new([L(a1, p1), L(x, y)], null, 0, tol),
                Corrected = "GccAna_Lin2d2Tan (decision 1544)",
            };
        });

        // Lin2dTanObl
        foreach (bool aWithParam in new[] { false, true })
        {
            string aName = aWithParam ? "Lin2dTanObl(curve, line, param, angle)" : "Lin2dTanObl(curve, line, angle)";
            yield return (aName, o =>
            {
                var (a1, n1, p1) = Draw(o);
                var (x, y) = RandomPoint(o);
                var (dx, dy) = RawDir(o);
                double angle = o.Int(0, 4) == 0 ? o.Int(0, 3) * Math.PI / 2 : o.Angle();
                double tolang = o.Bool() ? 1e-7 : 1e-4;
                double u1 = StartParam(o, p1);
                return new Case
                {
                    Ctor = aName,
                    Description = Describe(a1) + $", line ({x}, {y}) ({dx}, {dy}), angle {angle}",
                    Native = () => RunNative(() =>
                    {
                        using var aP = new N.gp_Pnt2d(x, y);
                        using var aD = new N.gp_Dir2d(dx, dy);
                        using var aL = new N.gp_Lin2d(aP, aD);
                        return NLin2dTanObl(aWithParam ? new N.Geom2dGcc_Lin2dTanObl(NQ(n1, a1.Q), aL, tolang, u1, angle)
                                                       : new N.Geom2dGcc_Lin2dTanObl(NQ(n1, a1.Q), aL, tolang, angle));
                    }),
                    Port = () => RunPort(() =>
                    {
                        var aL = new Line2D(new Point2D(x, y), new Direction2D(dx, dy));
                        return PLin2dTanObl(aWithParam ? new global::Kerf.Engine.Construction.Constraints.Lin2dTanObl(PQ(p1, a1.Q), aL, tolang, u1, angle)
                                                       : new global::Kerf.Engine.Construction.Constraints.Lin2dTanObl(PQ(p1, a1.Q), aL, tolang, angle));
                    }),
                    LineLaws = new([L(a1, p1)], new Line2D(new Point2D(x, y), new Direction2D(dx, dy)), angle, tolang),
                    Corrected = "GccAna_Lin2dTanObl and Geom2dGcc_Lin2dTanObl (decision 1544)",
                };
            });
        }
    }

    // ---------------------------------------------------------------------------------------------------------------
    // The comparison

    /// <summary>The names whose values differ (masked names excluded), or that one side has and the other hasn't.</summary>
    internal static List<string> Differences(Rec theNative, Rec thePort, Func<string, bool> theMasked, out int theCompared, out int theMaskedCount)
    {
        var aN = theNative.T.ToDictionary(t => t.Name, t => t.Value);
        var aP = thePort.T.ToDictionary(t => t.Name, t => t.Value);
        var aDiff = new List<string>();
        theCompared = 0;
        theMaskedCount = 0;
        foreach (string aName in aN.Keys.Union(aP.Keys))
        {
            if (theMasked(aName))
            {
                theMaskedCount++;
                continue;
            }
            theCompared++;
            aN.TryGetValue(aName, out string? aNV);
            aP.TryGetValue(aName, out string? aPV);
            if (aNV != aPV)
            {
                aDiff.Add($"{aName}: native {aNV ?? "-"}, port {aPV ?? "-"}");
            }
        }
        return aDiff;
    }

    /// <summary>
    /// The cases (by constructor, the case's index) where the recording ran native twice: its port differed from
    /// native under an attribution, and the test asked native again whether it repeats itself.
    /// </summary>
    private static readonly Dictionary<string, HashSet<int>> theNativeRanTwice = new()
    {
        ["Circ2d2TanOn(curve, point, on)"] =
        [
            1, 3, 4, 6, 7, 11, 12, 13, 14, 16, 17, 18, 25, 27, 29, 31, 32, 34, 35, 36, 37, 38, 40, 43, 46, 48,
            52, 54, 55, 56, 57, 61, 63, 65, 66, 69, 70, 72, 73, 74, 75, 80, 82, 83, 84, 89, 92, 94, 96, 98, 99,
            100, 103, 104, 106, 107, 110, 112, 113, 114, 116, 117, 121, 122, 124, 131, 132, 134, 136, 137, 138,
            140, 141, 144, 145, 147, 150, 151, 154, 156, 160, 163, 164, 165, 166
        ],
        ["Circ2dTanCen(curve, centre)"] =
        [
            4, 9, 11, 14, 17, 28, 45, 48, 50, 53, 68, 73, 74, 82, 102, 121, 124, 138, 141, 146, 147, 149, 150,
            157, 160
        ],
    };

    [Fact]
    public void Solvers_match_native_token_for_token()
    {
        var anO = new Oracle(output, 20261030);
        int aTotalCases = 0, aTotalIdentical = 0, aTotalTokens = 0, aTotalMasked = 0, aTotalWithSolutions = 0;
        var anAttributed = new Dictionary<string, (int Cases, int NativeRepeats)>();
        var anIntended = new Dictionary<string, int>();
        var aFailures = new List<string>();
        foreach (var (aCtor, aMake) in Constructors())
        {
            int aCases = 0, anIdentical = 0, aWithSolutions = 0, aThrows = 0;
            for (int i = 0; i < CasesPerConstructor; i++)
            {
                Case aCase = aMake(anO);
                Rec aN = aCase.Native();
                Rec aP = aCase.Port();
                aCases++;
                if (aN.T.Any(t => t.Name == "nb" && t.Value != "0"))
                {
                    aWithSolutions++;
                }
                if (aN.T.Count == 1 && aN.T[0].Name == "ctor")
                {
                    aThrows++;
                }
                List<string> aDiff = Differences(aN, aP, aCase.Masked, out int aCompared, out int aMaskedCount);
                aTotalTokens += aCompared;
                aTotalMasked += aMaskedCount;
                // Native ran again on the same inputs where the recording's port differed from it under an
                // attribution (to record whether native repeats itself): the tape has those runs, so they are made
                // whatever the port gives now
                Rec? aN2 = theNativeRanTwice.TryGetValue(aCtor, out HashSet<int>? aTwice) && aTwice.Contains(i) ? aCase.Native() : null;
                if (aDiff.Count == 0)
                {
                    anIdentical++;
                    continue;
                }
                if (aCase.Attribution is not null && aCase.Explained(aDiff))
                {
                    bool aRepeats = aN2 is not null && Differences(aN, aN2, aCase.Masked, out _, out _).Count == 0;
                    anAttributed.TryGetValue(aCase.Attribution, out var aCount);
                    anAttributed[aCase.Attribution] = (aCount.Cases + 1, aCount.NativeRepeats + (aRepeats ? 1 : 0));
                    continue;
                }
                string aWhy = "";
                if ((aCase.Laws is not null && IsIntendedDifference(aN, aP, aCase.Laws, out aWhy))
                    || (aCase.LineLaws is not null && IsIntendedDifference(aN, aP, aCase.LineLaws, out aWhy)))
                {
                    anIntended.TryGetValue(aCase.Corrected!, out int aCount);
                    anIntended[aCase.Corrected!] = aCount + 1;
                    continue;
                }
                aFailures.Add($"{aCtor} #{i} [{aCase.Description}]: {aWhy} {string.Join("; ", aDiff.Take(6))}");
            }
            output.WriteLine(string.Create(CultureInfo.InvariantCulture,
                $"{aCtor}: {anIdentical}/{aCases} cases identical, {aWithSolutions} with solutions, {aThrows} throwing on both sides or natively"));
            aTotalCases += aCases;
            aTotalIdentical += anIdentical;
            aTotalWithSolutions += aWithSolutions;
        }
        output.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"Total: {aTotalIdentical}/{aTotalCases} cases identical ({aTotalWithSolutions} with solutions), {aTotalTokens} tokens compared, {aTotalMasked} masked"));
        foreach (var (aWhy, aCount) in anAttributed)
        {
            output.WriteLine($"Attributed: {aCount.Cases} cases ({aCount.NativeRepeats} where native repeats itself): {aWhy}");
        }
        foreach (var (aWhy, aCount) in anIntended)
        {
            output.WriteLine($"Intended differences (plan 3.2's third level): {aCount} cases, {aWhy}");
        }
        foreach (string aF in aFailures.Take(40))
        {
            output.WriteLine(aF);
        }
        // The unattributed differences a decision of Kerf's made, each written down exactly (decision 2994)
        KnownDifferences.Check(output, aFailures, s_known);
    }

    private static readonly Dictionary<string, string> s_known = new(StringComparer.Ordinal)
    {
        // Circ2d2TanRad(curve, curve) #105 [bspline5 OUTSIDE, offset of bspline2 UNQUALIFIED, r 2.562076659296675]: native's
        // solution (2.526682092125954, -0.5802987154995323) r 2.562076659296675 is lost s.2.loc.x: native C000AD3802500079,
        // port C000AD3802500082; s.2.loc.y: native C007BF44F961CA68, port C007BF44F961CA6E; t1.2.parsol, t1.2.pararg,
        // t1.2.pnt.x, t1.2.pnt.y likewise, within 6 to 114 units in the last place
        ["608D49158DE569F8"] = "decision 2964 (upstream 3270746444): the offset curves' intersection no longer skips the section points after a failed solve, so the solver reaches its second circle by another start and finds it a few units in the last place from native's",
    };
}
