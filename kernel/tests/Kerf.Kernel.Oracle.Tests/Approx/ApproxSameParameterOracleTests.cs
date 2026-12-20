// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Approximation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Conversion;
using Kerf.Geometry;
using Xunit.Abstractions;
using static Kerf.Engine.Foundation.Standard;
using static Kerf.Engine.Geometry.Conversion.ParameterisationType;

namespace Kerf.Kernel.Oracle.Tests;

/// <summary>
/// Approx_SameParameter against native OCCT through BRepLib::SameParameter(edge, tolerance, newTol, false). Each edge
/// has a 3D curve and one pcurve on a plane, a cylinder or a B-spline surface, built natively by BRep_Builder from the
/// same raw numbers as the port's inputs (same range, SameRange set, SameParameter cleared). The pcurves are not
/// same-parameter with the 3D curve: rational B-spline circles under an angular circle, lines and isolines run at a
/// non-uniform speed, B-spline images with perturbed poles (or, for a tenth of the cases, they are). The port mirrors
/// BRepLib's path for such edges (no C0 pcurve, so no C0BSplineToC1BSplineCurve): GeomAdaptor_Curve on the edge
/// range, Geom2dAdaptor_Curve of the pcurve on that range, GeomAdaptor_Surface, BRepLib's ComputeTol (22 samples),
/// then Approx_SameParameter and BRepLib's choice of the pcurve and the tolerance stored.
/// </summary>
public class ApproxSameParameterOracleTests(ITestOutputHelper output)
{
    private sealed class EdgeCase
    {
        public required Surface PortS;
        public required N.Geom_Surface NativeS;
        public required Curve3D PortC3d;
        public required N.Geom_Curve NativeC3d;
        public required Curve2D PortPC;
        public required N.Geom2d_Curve NativePC;
        public double First, Last;
        public required string Kind;
    }

    // BRepLib.cxx's ComputeTol, as OCCT writes it.
    private static double ComputeTol(CurveAdaptorBase c3d, Curve2DAdaptorBase c2d, SurfaceAdaptorBase surf, int nbp)
    {
        NCollection_Array1<double> dist = new(1, nbp + 10);
        dist.Init(-1.0);

        double uf = surf.FirstUParameter(), ul = surf.LastUParameter(), vf = surf.FirstVParameter(),
               vl = surf.LastVParameter();
        double du = 0.01 * (ul - uf), dv = 0.01 * (vl - vf);
        bool isUPeriodic = surf.IsUPeriodic, isVPeriodic = surf.IsVPeriodic;
        double DSdu = 1.0 / surf.UResolution(1.0), DSdv = 1.0 / surf.VResolution(1.0);
        double d2 = 0.0;
        double first = c3d.FirstParameter();
        double last = c3d.LastParameter();
        double dapp = -1.0;
        for (int i = 0; i <= nbp; ++i)
        {
            double t = IntToReal(i) / IntToReal(nbp);
            double u = first * (1.0 - t) + last * t;
            Point3D Pc3d = c3d.Value(u);
            Point2D Puv = c2d.Value(u);
            if (!isUPeriodic)
            {
                if (Puv.X < uf - du)
                {
                    dapp = Max(dapp, DSdu * (uf - Puv.X));
                    continue;
                }
                else if (Puv.X > ul + du)
                {
                    dapp = Max(dapp, DSdu * (Puv.X - ul));
                    continue;
                }
            }
            if (!isVPeriodic)
            {
                if (Puv.Y < vf - dv)
                {
                    dapp = Max(dapp, DSdv * (vf - Puv.Y));
                    continue;
                }
                else if (Puv.Y > vl + dv)
                {
                    dapp = Max(dapp, DSdv * (Puv.Y - vl));
                    continue;
                }
            }
            Point3D Pcons = surf.Value(Puv.X, Puv.Y);
            if (global::Kerf.Engine.Foundation.Precision.IsInfinite(Pcons.X) || global::Kerf.Engine.Foundation.Precision.IsInfinite(Pcons.Y) || global::Kerf.Engine.Foundation.Precision.IsInfinite(Pcons.Z))
            {
                d2 = global::Kerf.Engine.Foundation.Precision.Infinite();
                break;
            }
            double temp = Pc3d.DistanceSquaredTo(Pcons);
            dist[i + 1] = temp;
            d2 = Max(d2, temp);
        }

        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(d2))
        {
            return d2;
        }

        d2 = Math.Sqrt(d2);
        if (dapp > d2)
        {
            return dapp;
        }

        bool ana = false;
        double D2 = 0;
        int N1 = 0, N2 = 0, N3 = 0;
        for (int i = 1; i <= nbp + 10; ++i)
        {
            if (dist[i] > 0)
            {
                if (dist[i] < 1.0)
                {
                    ++N1;
                }
                else
                {
                    ++N2;
                }
            }
        }

        if (N1 > N2 && N2 != 0)
        {
            N3 = 100 * N2 / (N1 + N2);
        }
        if (N3 < 10 && N3 != 0)
        {
            ana = true;
            for (int i = 1; i <= nbp + 10; ++i)
            {
                if (dist[i] > 0 && dist[i] < 1.0)
                {
                    D2 = Max(D2, dist[i]);
                }
            }
        }

        d2 = (!ana) ? 1.5 * d2 : 1.5 * Math.Sqrt(D2);
        d2 = Max(d2, 1.0e-7);
        return d2;
    }

    // A 2D B-spline (degree 2 or 3, one span) from theP1 to theP2 on [theT1, theT2] whose speed varies: the inner
    // poles are on the segment at uneven fractions (all at the regular ones when theWarp is false), then moved by
    // theNoise across it.
    private static (BSplineCurve2D, N.Geom2d_BSplineCurve) WarpedSegment(Oracle theO, Point2D theP1, Point2D theP2,
        double theT1, double theT2, bool theWarp, double theNoise)
    {
        int aDeg = theO.Int(2, 3);
        NCollection_Array1<Point2D> aPoles = new(1, aDeg + 1);
        double aDX = theP2.X - theP1.X, aDY = theP2.Y - theP1.Y;
        double aLen = Math.Sqrt(aDX * aDX + aDY * aDY);
        double aNX = -aDY / aLen, aNY = aDX / aLen;
        double aPrev = 0.0;
        for (int i = 1; i <= aDeg + 1; i++)
        {
            double aFrac;
            if (i == 1)
            {
                aFrac = 0.0;
            }
            else if (i == aDeg + 1)
            {
                aFrac = 1.0;
            }
            else
            {
                double aRegular = (i - 1) / (double)aDeg;
                aFrac = theWarp ? theO.Real(aPrev + 0.05, Math.Min(1.0, aRegular + 0.35) - 0.05 * (aDeg + 1 - i)) : aRegular;
                aPrev = aFrac;
            }
            double aOff = (i == 1 || i == aDeg + 1) ? 0.0 : theNoise * theO.Real(-1, 1);
            aPoles[i] = new Point2D(theP1.X + aFrac * aDX + aOff * aNX, theP1.Y + aFrac * aDY + aOff * aNY);
        }
        NCollection_Array1<double> aKnots = NCollection_Array1<double>.From([theT1, theT2]);
        NCollection_Array1<int> aMults = NCollection_Array1<int>.From([aDeg + 1, aDeg + 1]);
        return (new BSplineCurve2D(aPoles, aKnots, aMults, aDeg),
                Oracle.ToNativeCurve(aPoles, null, aKnots, aMults, aDeg, false));
    }

    // The native copy of a port B-spline (its own arrays).
    private static N.Geom2d_BSplineCurve ToNative(BSplineCurve2D theC)
    {
        NCollection_Array1<Point2D> aPoles = new(1, theC.ControlPointCount);
        theC.CopyPolesTo(aPoles);
        NCollection_Array1<double> aKnots = new(1, theC.KnotCount);
        theC.CopyKnotsTo(aKnots);
        NCollection_Array1<int> aMults = new(1, theC.KnotCount);
        theC.CopyMultiplicitiesTo(aMults);
        NCollection_Array1<double>? aWeights = null;
        if (theC.IsRational)
        {
            aWeights = new NCollection_Array1<double>(1, theC.ControlPointCount);
            theC.CopyWeightsTo(aWeights);
        }
        return Oracle.ToNativeCurve(aPoles, aWeights, aKnots, aMults, theC.Degree, theC.IsPeriodic);
    }

    private static N.Geom_BSplineCurve ToNative(BSplineCurve3D theC)
    {
        NCollection_Array1<Point3D> aPoles = new(1, theC.ControlPointCount);
        theC.CopyPolesTo(aPoles);
        NCollection_Array1<double> aKnots = new(1, theC.KnotCount);
        theC.CopyKnotsTo(aKnots);
        NCollection_Array1<int> aMults = new(1, theC.KnotCount);
        theC.CopyMultiplicitiesTo(aMults);
        NCollection_Array1<double>? aWeights = null;
        if (theC.IsRational)
        {
            aWeights = new NCollection_Array1<double>(1, theC.ControlPointCount);
            theC.CopyWeightsTo(aWeights);
        }
        return Oracle.ToNativeCurve(aPoles, aWeights, aKnots, aMults, theC.Degree, theC.IsPeriodic);
    }

    private static double Noise(Oracle theO, bool theSame) =>
        theSame ? 0.0 : (theO.Int(0, 2) == 0 ? 0.0 : Math.Pow(10.0, theO.Real(-7, -3)));

    private static EdgeCase PlaneCase(Oracle theO, bool theSame)
    {
        double ox = theO.Real(-5, 5), oy = theO.Real(-5, 5), oz = theO.Real(-5, 5);
        PlaneSurface aPS = new(new CoordinateSystem(new Point3D(ox, oy, oz), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)));
        using var aNO = new N.gp_Pnt(ox, oy, oz);
        using var aNZ = new N.gp_Dir(0, 0, 1);
        using var aNX = new N.gp_Dir(1, 0, 0);
        using var aNAx = new N.gp_Ax3(aNO, aNZ, aNX);
        N.Geom_Plane aNS = new(aNAx);

        switch (theO.Int(0, 2))
        {
            case 0:
            {
                // A circle by angle; the pcurve is the rational B-spline of the same circle (another speed)
                double cu = theO.Real(-3, 3), cv = theO.Real(-3, 3), r = theO.Real(0.5, 4);
                double a = theO.Real(0, 3), b = a + theO.Real(0.3, 3);
                CircleCurve3D aPC3 = new(new Frame3D(new Point3D(cu + ox, cv + oy, oz), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), r);
                using var aNC = new N.gp_Pnt(cu + ox, cv + oy, oz);
                using var aNAx2 = new N.gp_Ax2(aNC, aNZ, aNX);
                N.Geom_Circle aNC3 = new(aNAx2, r);
                CircleCurve2D aCircle2d = new(new Axis2D(new Point2D(cu, cv), new Direction2D(1, 0)), r);
                BSplineCurve2D aPC = Geom2dConvert2D.CurveToBSplineCurve(new TrimmedCurve2D(aCircle2d, a, b),
                                                                            theO.Bool() ? RationalC1 : QuasiAngular);
                if (!theSame)
                {
                    NCollection_Array1<double> aKnots = new(aPC.InternalKnots());
                    global::Kerf.Engine.Geometry.Splines.BSplCLib.Reparametrize(a, b, aKnots);
                    aPC.SetKnots(aKnots);
                }
                else
                {
                    // The angular parametrisation itself
                    return new EdgeCase { PortS = aPS, NativeS = aNS, PortC3d = aPC3, NativeC3d = aNC3,
                        PortPC = aCircle2d, NativePC = new N.Geom2d_Circle(Oracle.ToNative(aCircle2d.Frame), r),
                        First = a, Last = b, Kind = "plane circle (same)" };
                }
                return new EdgeCase { PortS = aPS, NativeS = aNS, PortC3d = aPC3, NativeC3d = aNC3, PortPC = aPC,
                    NativePC = ToNative(aPC), First = a, Last = b, Kind = "plane circle" };
            }
            case 1:
            {
                // A line by length; the pcurve runs along it at a varying speed
                Point2D aP1 = new(theO.Real(-5, 5), theO.Real(-5, 5));
                double ang = theO.Angle(), len = theO.Real(1, 8);
                double dx = Math.Cos(ang), dy = Math.Sin(ang);
                LineCurve3D aPC3 = new(new Point3D(aP1.X + ox, aP1.Y + oy, oz), new Direction3D(dx, dy, 0));
                using var aNP = new N.gp_Pnt(aP1.X + ox, aP1.Y + oy, oz);
                using var aND = new N.gp_Dir(dx, dy, 0);
                N.Geom_Line aNC3 = new(aNP, aND);
                double a = theO.Real(-2, 2), b = a + len;
                Direction2D aD2 = new(dx, dy);
                Point2D aS = new(aP1.X + a * aD2.X, aP1.Y + a * aD2.Y);
                Point2D aE = new(aP1.X + b * aD2.X, aP1.Y + b * aD2.Y);
                (BSplineCurve2D aPC, N.Geom2d_BSplineCurve aNPC) =
                    WarpedSegment(theO, aS, aE, a, b, !theSame, Noise(theO, theSame));
                return new EdgeCase { PortS = aPS, NativeS = aNS, PortC3d = aPC3, NativeC3d = aNC3, PortPC = aPC,
                    NativePC = aNPC, First = a, Last = b, Kind = "plane line" };
            }
            default:
            {
                // The image of a smooth 2D B-spline; the pcurve has its poles perturbed
                int aDeg = theO.Int(2, 4);
                int aNbKnots = theO.Int(2, 4);
                NCollection_Array1<double> aKnots = new(1, aNbKnots);
                NCollection_Array1<int> aMults = new(1, aNbKnots);
                double k = theO.Real(-2, 2);
                for (int i = 1; i <= aNbKnots; i++)
                {
                    aKnots[i] = k;
                    k += theO.Real(0.5, 2);
                    aMults[i] = (i == 1 || i == aNbKnots) ? aDeg + 1 : 1;
                }
                int aNbPoles = aDeg + aNbKnots - 1;
                NCollection_Array1<Point2D> aPoles = new(1, aNbPoles);
                NCollection_Array1<Point2D> aPCPoles = new(1, aNbPoles);
                NCollection_Array1<Point3D> a3dPoles = new(1, aNbPoles);
                double aNoise = theSame ? 0.0 : Math.Pow(10.0, theO.Real(-6, -2));
                double x = theO.Real(-5, 0), y = theO.Real(-5, 5);
                for (int i = 1; i <= aNbPoles; i++)
                {
                    x += theO.Real(0.5, 2);
                    y += theO.Real(-1.5, 1.5);
                    aPoles[i] = new Point2D(x, y);
                    a3dPoles[i] = new Point3D(x + ox, y + oy, oz);
                    aPCPoles[i] = new Point2D(x + aNoise * theO.Real(-1, 1), y + aNoise * theO.Real(-1, 1));
                }
                BSplineCurve3D aPC3 = new(a3dPoles, aKnots, aMults, aDeg);
                BSplineCurve2D aPC = new(aPCPoles, aKnots, aMults, aDeg);
                return new EdgeCase { PortS = aPS, NativeS = aNS, PortC3d = aPC3, NativeC3d = ToNative(aPC3), PortPC = aPC,
                    NativePC = ToNative(aPC), First = aKnots[1], Last = aKnots[aNbKnots], Kind = "plane bspline" };
            }
        }
    }

    private static EdgeCase CylinderCase(Oracle theO, bool theSame)
    {
        double r = theO.Real(0.5, 5);
        CylindricalSurface aPS = new(new CoordinateSystem(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), r);
        using var aNO = new N.gp_Pnt(0, 0, 0);
        using var aNZ = new N.gp_Dir(0, 0, 1);
        using var aNX = new N.gp_Dir(1, 0, 0);
        using var aNAx = new N.gp_Ax3(aNO, aNZ, aNX);
        N.Geom_CylindricalSurface aNS = new(aNAx, r);

        if (theO.Bool())
        {
            // A horizontal circle by angle; the pcurve is V = h with U running at a varying speed
            double h = theO.Real(-5, 5);
            double a = theO.Real(0, 3), b = a + theO.Real(0.3, 3);
            CircleCurve3D aPC3 = new(new Frame3D(new Point3D(0, 0, h), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), r);
            using var aNC = new N.gp_Pnt(0, 0, h);
            using var aNAx2 = new N.gp_Ax2(aNC, aNZ, aNX);
            N.Geom_Circle aNC3 = new(aNAx2, r);
            (BSplineCurve2D aPC, N.Geom2d_BSplineCurve aNPC) =
                WarpedSegment(theO, new Point2D(a, h), new Point2D(b, h), a, b, !theSame, Noise(theO, theSame));
            return new EdgeCase { PortS = aPS, NativeS = aNS, PortC3d = aPC3, NativeC3d = aNC3, PortPC = aPC,
                NativePC = aNPC, First = a, Last = b, Kind = "cylinder circle" };
        }
        else
        {
            // A generator by height; the pcurve is U = u0 with V running at a varying speed
            double u0 = theO.Real(0, 6);
            double cx = r * Math.Cos(u0), cy = r * Math.Sin(u0);
            LineCurve3D aPC3 = new(new Point3D(cx, cy, 0), new Direction3D(0, 0, 1));
            using var aNP = new N.gp_Pnt(cx, cy, 0);
            N.Geom_Line aNC3 = new(aNP, aNZ);
            double a = theO.Real(-5, 5), b = a + theO.Real(0.5, 6);
            (BSplineCurve2D aPC, N.Geom2d_BSplineCurve aNPC) =
                WarpedSegment(theO, new Point2D(u0, a), new Point2D(u0, b), a, b, !theSame, Noise(theO, theSame));
            return new EdgeCase { PortS = aPS, NativeS = aNS, PortC3d = aPC3, NativeC3d = aNC3, PortPC = aPC,
                NativePC = aNPC, First = a, Last = b, Kind = "cylinder line" };
        }
    }

    private static EdgeCase BSplineSurfaceCase(Oracle theO, bool theSame)
    {
        (N.Geom_BSplineSurface aNS, BSplineSurface aPS) =
            AdaptorOracleInputs.RandomBSplineSurface(theO, 1, false, 2);
        aPS.ParameterBounds(out double aU1, out double aU2, out double aV1, out double aV2);
        bool anIsU = theO.Bool();
        double aFix = anIsU ? theO.Real(aU1, aU2) : theO.Real(aV1, aV2);
        double aLo = anIsU ? aV1 : aU1, aHi = anIsU ? aV2 : aU2;
        double a = theO.Real(aLo, aLo + 0.3 * (aHi - aLo)), b = theO.Real(aLo + 0.7 * (aHi - aLo), aHi);
        BSplineCurve3D anIso = (BSplineCurve3D)(anIsU ? aPS.UIsoCurve(aFix) : aPS.VIsoCurve(aFix));
        Point2D aS = anIsU ? new Point2D(aFix, a) : new Point2D(a, aFix);
        Point2D aE = anIsU ? new Point2D(aFix, b) : new Point2D(b, aFix);
        (BSplineCurve2D aPC, N.Geom2d_BSplineCurve aNPC) =
            WarpedSegment(theO, aS, aE, a, b, !theSame, Noise(theO, theSame) * 0.1);
        return new EdgeCase { PortS = aPS, NativeS = aNS, PortC3d = anIso, NativeC3d = ToNative(anIso), PortPC = aPC,
            NativePC = aNPC, First = a, Last = b, Kind = anIsU ? "bspline UIso" : "bspline VIso" };
    }

    private static void SameCurve2d(Oracle theO, N.Geom2d_Curve theN, Curve2D theP, double theF, double theL,
                                    string theWhat)
    {
        if (theP is BSplineCurve2D aPB)
        {
            using N.Geom2d_BSplineCurve? aNB = N.Geom2d_BSplineCurve.DownCast(theN);
            Assert.True(aNB is not null, $"{theWhat}: native pcurve is not a B-spline");
            Geom2dOracle.SameStructure(theO, aNB!, aPB, theWhat);
        }
        for (int i = 0; i <= 10; i++)
        {
            double t = theF + (theL - theF) * i / 10.0;
            using N.gp_Pnt2d aNP = theN.Value(t);
            theO.Same(aNP, theP.Value(t), $"{theWhat} Value({t})");
        }
    }

    /// <summary>The cases described in the class summary: pcurve and new tolerance compared.</summary>
    [Fact]
    public void SameParameter_through_BRepLib_SameParameter()
    {
        var anOracle = new Oracle(output, 20261105);
        // Lane SPM's honest SameParameter (fix/same-parameter-honest): the tolerance BRepLib::SameParameter sets covers the
        // curve on the surface's distance from the 3D curve measured on every knot span, where OCCT's figure came from even
        // samples; each listed figure is the port's above native's (1.05 to 17.5 times), the pcurves the same
        anOracle.Known("lane SPM's honest SameParameter (fix/same-parameter-honest): the edge's new tolerance covers its curve on the surface's distance measured on every knot span, where native's came from even samples",
            "case 104 (bspline UIso, tol 1E-05) edge tolerance: native 2.2980664601751198E-06, port 3.933013031142964E-06 (relative difference 1.63E-006)",
            "case 104 (bspline UIso, tol 1E-05) new tolerance: native 2.2980664601751198E-06, port 3.933013031142964E-06 (relative difference 1.63E-006)",
            "case 11 (bspline VIso, tol 1E-05) edge tolerance: native 6.438206012384603E-06, port 7.368382151261971E-06 (relative difference 9.30E-007)",
            "case 11 (bspline VIso, tol 1E-05) new tolerance: native 6.438206012384603E-06, port 7.368382151261971E-06 (relative difference 9.30E-007)",
            "case 113 (bspline VIso, tol 1E-05) edge tolerance: native 2.571903013517439E-06, port 4.3668134187885226E-05 (relative difference 4.11E-005)",
            "case 113 (bspline VIso, tol 1E-05) new tolerance: native 2.571903013517439E-06, port 4.3668134187885226E-05 (relative difference 4.11E-005)",
            "case 122 (bspline VIso, tol 1E-05) edge tolerance: native 4.041306967312279E-06, port 5.171885455734933E-06 (relative difference 1.13E-006)",
            "case 122 (bspline VIso, tol 1E-05) new tolerance: native 4.041306967312279E-06, port 5.171885455734933E-06 (relative difference 1.13E-006)",
            "case 128 (bspline VIso, tol 1E-05) edge tolerance: native 4.301567527921041E-06, port 1.0921610618245934E-05 (relative difference 6.62E-006)",
            "case 128 (bspline VIso, tol 1E-05) new tolerance: native 4.301567527921041E-06, port 1.0921610618245934E-05 (relative difference 6.62E-006)",
            "case 152 (bspline UIso, tol 0.001) edge tolerance: native 8.062389701036295E-05, port 8.806072572277863E-05 (relative difference 7.44E-006)",
            "case 152 (bspline UIso, tol 0.001) new tolerance: native 8.062389701036295E-05, port 8.806072572277863E-05 (relative difference 7.44E-006)",
            "case 158 (bspline VIso, tol 1E-05) edge tolerance: native 9.242837972638246E-07, port 1.3495139542568777E-06 (relative difference 4.25E-007)",
            "case 158 (bspline VIso, tol 1E-05) new tolerance: native 9.242837972638246E-07, port 1.3495139542568777E-06 (relative difference 4.25E-007)",
            "case 17 (bspline UIso, tol 1E-05) edge tolerance: native 2.7977749313957875E-06, port 1.3406915291226044E-05 (relative difference 1.06E-005)",
            "case 17 (bspline UIso, tol 1E-05) new tolerance: native 2.7977749313957875E-06, port 1.3406915291226044E-05 (relative difference 1.06E-005)",
            "case 176 (bspline UIso, tol 1E-07) edge tolerance: native 1E-07, port 1.3006229246914721E-07 (relative difference 3.01E-008)",
            "case 176 (bspline UIso, tol 1E-07) new tolerance: native 1E-07, port 1.3006229246914721E-07 (relative difference 3.01E-008)",
            "case 188 (bspline UIso, tol 1E-05) edge tolerance: native 3.5096610308844624E-06, port 7.398771915990153E-06 (relative difference 3.89E-006)",
            "case 188 (bspline UIso, tol 1E-05) new tolerance: native 3.5096610308844624E-06, port 7.398771915990153E-06 (relative difference 3.89E-006)",
            "case 203 (bspline VIso, tol 1E-05) edge tolerance: native 2.0138548825045965E-06, port 3.5084067923154086E-06 (relative difference 1.49E-006)",
            "case 203 (bspline VIso, tol 1E-05) new tolerance: native 2.0138548825045965E-06, port 3.5084067923154086E-06 (relative difference 1.49E-006)",
            "case 21 (plane bspline, tol 1E-05) edge tolerance: native 7.193860795001696E-05, port 8.298688923771444E-05 (relative difference 1.10E-005)",
            "case 21 (plane bspline, tol 1E-05) new tolerance: native 7.193860795001696E-05, port 8.298688923771444E-05 (relative difference 1.10E-005)",
            "case 221 (bspline VIso, tol 1E-05) edge tolerance: native 6.986106206287247E-07, port 2.7039901230749757E-06 (relative difference 2.01E-006)",
            "case 221 (bspline VIso, tol 1E-05) new tolerance: native 6.986106206287247E-07, port 2.7039901230749757E-06 (relative difference 2.01E-006)",
            "case 227 (bspline VIso, tol 1E-05) edge tolerance: native 1.8394262513600883E-06, port 2.489480470626827E-06 (relative difference 6.50E-007)",
            "case 227 (bspline VIso, tol 1E-05) new tolerance: native 1.8394262513600883E-06, port 2.489480470626827E-06 (relative difference 6.50E-007)",
            "case 23 (bspline VIso, tol 0.001) edge tolerance: native 0.00036563401366941677, port 0.000387186512894833 (relative difference 2.16E-005)",
            "case 23 (bspline VIso, tol 0.001) new tolerance: native 0.00036563401366941677, port 0.000387186512894833 (relative difference 2.16E-005)",
            "case 254 (bspline UIso, tol 0.001) edge tolerance: native 0.0008191253526403545, port 0.0008672066219992344 (relative difference 4.81E-005)",
            "case 254 (bspline UIso, tol 0.001) new tolerance: native 0.0008191253526403545, port 0.0008672066219992344 (relative difference 4.81E-005)",
            "case 281 (bspline UIso, tol 0.001) edge tolerance: native 0.00020613327754915125, port 0.0004843690385721006 (relative difference 2.78E-004)",
            "case 281 (bspline UIso, tol 0.001) new tolerance: native 0.00020613327754915125, port 0.0004843690385721006 (relative difference 2.78E-004)",
            "case 308 (bspline UIso, tol 1E-07) edge tolerance: native 2.648264968753227E-05, port 3.454070218559393E-05 (relative difference 8.06E-006)",
            "case 308 (bspline UIso, tol 1E-07) new tolerance: native 2.648264968753227E-05, port 3.454070218559393E-05 (relative difference 8.06E-006)",
            "case 311 (bspline VIso, tol 0.001) edge tolerance: native 0.00041027705424477964, port 0.00046201774669653957 (relative difference 5.17E-005)",
            "case 311 (bspline VIso, tol 0.001) new tolerance: native 0.00041027705424477964, port 0.00046201774669653957 (relative difference 5.17E-005)",
            "case 320 (bspline UIso, tol 1E-05) edge tolerance: native 3.145899431511783E-06, port 5.504456699946278E-05 (relative difference 5.19E-005)",
            "case 320 (bspline UIso, tol 1E-05) new tolerance: native 3.145899431511783E-06, port 5.504456699946278E-05 (relative difference 5.19E-005)",
            "case 332 (bspline VIso, tol 0.001) edge tolerance: native 0.0007662665213663893, port 0.0013906951676155984 (relative difference 6.24E-004)",
            "case 332 (bspline VIso, tol 0.001) new tolerance: native 0.0007662665213663893, port 0.0013906951676155984 (relative difference 6.24E-004)",
            "case 344 (bspline UIso, tol 1E-05) edge tolerance: native 7.48716386089091E-06, port 8.491047002523944E-06 (relative difference 1.00E-006)",
            "case 344 (bspline UIso, tol 1E-05) new tolerance: native 7.48716386089091E-06, port 8.491047002523944E-06 (relative difference 1.00E-006)",
            "case 35 (bspline VIso, tol 0.001) edge tolerance: native 0.0008338575201902536, port 0.000993339416408979 (relative difference 1.59E-004)",
            "case 35 (bspline VIso, tol 0.001) new tolerance: native 0.0008338575201902536, port 0.000993339416408979 (relative difference 1.59E-004)",
            "case 350 (bspline VIso, tol 1E-05) edge tolerance: native 5.9256550700849825E-06, port 3.538503604362712E-05 (relative difference 2.95E-005)",
            "case 350 (bspline VIso, tol 1E-05) new tolerance: native 5.9256550700849825E-06, port 3.538503604362712E-05 (relative difference 2.95E-005)",
            "case 353 (bspline VIso, tol 1E-05) edge tolerance: native 4.649180208261591E-06, port 8.389239255967235E-06 (relative difference 3.74E-006)",
            "case 353 (bspline VIso, tol 1E-05) new tolerance: native 4.649180208261591E-06, port 8.389239255967235E-06 (relative difference 3.74E-006)",
            "case 356 (bspline VIso, tol 1E-05) edge tolerance: native 1.6100105445650552E-06, port 2.343396432942919E-06 (relative difference 7.33E-007)",
            "case 356 (bspline VIso, tol 1E-05) new tolerance: native 1.6100105445650552E-06, port 2.343396432942919E-06 (relative difference 7.33E-007)",
            "case 368 (bspline UIso, tol 0.001) edge tolerance: native 0.0004760796216124255, port 0.0009128716832806662 (relative difference 4.37E-004)",
            "case 368 (bspline UIso, tol 0.001) new tolerance: native 0.0004760796216124255, port 0.0009128716832806662 (relative difference 4.37E-004)",
            "case 380 (bspline UIso, tol 1E-05) edge tolerance: native 2.774807746506808E-06, port 1.535017053067172E-05 (relative difference 1.26E-005)",
            "case 380 (bspline UIso, tol 1E-05) new tolerance: native 2.774807746506808E-06, port 1.535017053067172E-05 (relative difference 1.26E-005)",
            "case 410 (bspline VIso, tol 1E-05) edge tolerance: native 3.490451033067644E-06, port 4.501269896715435E-06 (relative difference 1.01E-006)",
            "case 410 (bspline VIso, tol 1E-05) new tolerance: native 3.490451033067644E-06, port 4.501269896715435E-06 (relative difference 1.01E-006)",
            "case 412 (cylinder circle, tol 0.001) edge tolerance: native 0.0007397031846948808, port 0.0007936638462732739 (relative difference 5.40E-005)",
            "case 412 (cylinder circle, tol 0.001) new tolerance: native 0.0007397031846948808, port 0.0007936638462732739 (relative difference 5.40E-005)",
            "case 434 (bspline VIso, tol 1E-07) edge tolerance: native 1E-07, port 1.085624702891435E-07 (relative difference 8.56E-009)",
            "case 434 (bspline VIso, tol 1E-07) new tolerance: native 1E-07, port 1.085624702891435E-07 (relative difference 8.56E-009)",
            "case 437 (bspline VIso, tol 1E-05) edge tolerance: native 2.716803660614705E-06, port 2.752285295048384E-05 (relative difference 2.48E-005)",
            "case 437 (bspline VIso, tol 1E-05) new tolerance: native 2.716803660614705E-06, port 2.752285295048384E-05 (relative difference 2.48E-005)",
            "case 443 (bspline UIso, tol 1E-05) edge tolerance: native 1.2208074707810643E-06, port 1.699962528627928E-06 (relative difference 4.79E-007)",
            "case 443 (bspline UIso, tol 1E-05) new tolerance: native 1.2208074707810643E-06, port 1.699962528627928E-06 (relative difference 4.79E-007)",
            "case 455 (bspline VIso, tol 1E-05) edge tolerance: native 4.709119795948464E-06, port 8.11408521347566E-06 (relative difference 3.40E-006)",
            "case 455 (bspline VIso, tol 1E-05) new tolerance: native 4.709119795948464E-06, port 8.11408521347566E-06 (relative difference 3.40E-006)",
            "case 456 (plane bspline, tol 1E-07) edge tolerance: native 3.753924669070062E-06, port 5.958136267297219E-06 (relative difference 2.20E-006)",
            "case 456 (plane bspline, tol 1E-07) new tolerance: native 3.753924669070062E-06, port 5.958136267297219E-06 (relative difference 2.20E-006)",
            "case 461 (bspline VIso, tol 0.001) edge tolerance: native 0.0007715854227490042, port 0.0008105241227275234 (relative difference 3.89E-005)",
            "case 461 (bspline VIso, tol 0.001) new tolerance: native 0.0007715854227490042, port 0.0008105241227275234 (relative difference 3.89E-005)",
            "case 470 (bspline UIso, tol 0.001) edge tolerance: native 0.0002716557300248012, port 0.00030107963466673344 (relative difference 2.94E-005)",
            "case 470 (bspline UIso, tol 0.001) new tolerance: native 0.0002716557300248012, port 0.00030107963466673344 (relative difference 2.94E-005)",
            "case 485 (bspline UIso, tol 0.001) edge tolerance: native 0.0006820083252377572, port 0.0008080678530618711 (relative difference 1.26E-004)",
            "case 485 (bspline UIso, tol 0.001) new tolerance: native 0.0006820083252377572, port 0.0008080678530618711 (relative difference 1.26E-004)",
            "case 494 (bspline VIso, tol 0.001) edge tolerance: native 2.164843443688154E-05, port 5.535441280001341E-05 (relative difference 3.37E-005)",
            "case 494 (bspline VIso, tol 0.001) new tolerance: native 2.164843443688154E-05, port 5.535441280001341E-05 (relative difference 3.37E-005)",
            "case 5 (bspline UIso, tol 1E-05) edge tolerance: native 7.90987527041863E-06, port 1.4501670799681019E-05 (relative difference 6.59E-006)",
            "case 5 (bspline UIso, tol 1E-05) new tolerance: native 7.90987527041863E-06, port 1.4501670799681019E-05 (relative difference 6.59E-006)",
            "case 503 (bspline UIso, tol 1E-05) edge tolerance: native 7.1984074775563044E-06, port 9.01962431792496E-06 (relative difference 1.82E-006)",
            "case 503 (bspline UIso, tol 1E-05) new tolerance: native 7.1984074775563044E-06, port 9.01962431792496E-06 (relative difference 1.82E-006)",
            "case 506 (bspline UIso, tol 0.001) edge tolerance: native 0.0007671460561898483, port 0.0008516414028025652 (relative difference 8.45E-005)",
            "case 506 (bspline UIso, tol 0.001) new tolerance: native 0.0007671460561898483, port 0.0008516414028025652 (relative difference 8.45E-005)",
            "case 539 (bspline VIso, tol 1E-05) edge tolerance: native 3.4170633020726055E-06, port 3.6386329034480963E-06 (relative difference 2.22E-007)",
            "case 539 (bspline VIso, tol 1E-05) new tolerance: native 3.4170633020726055E-06, port 3.6386329034480963E-06 (relative difference 2.22E-007)",
            "case 593 (bspline VIso, tol 0.001) edge tolerance: native 5.301800450649649E-05, port 0.0004920000475872212 (relative difference 4.39E-004)",
            "case 593 (bspline VIso, tol 0.001) new tolerance: native 5.301800450649649E-05, port 0.0004920000475872212 (relative difference 4.39E-004)",
            "case 599 (bspline UIso, tol 1E-05) edge tolerance: native 1.6579412832313048E-06, port 4.752729417717973E-06 (relative difference 3.09E-006)",
            "case 599 (bspline UIso, tol 1E-05) new tolerance: native 1.6579412832313048E-06, port 4.752729417717973E-06 (relative difference 3.09E-006)",
            "case 83 (bspline UIso, tol 0.001) edge tolerance: native 0.00036557053357179386, port 0.0003971202212358211 (relative difference 3.15E-005)",
            "case 83 (bspline UIso, tol 0.001) new tolerance: native 0.00036557053357179386, port 0.0003971202212358211 (relative difference 3.15E-005)",
            "case 86 (bspline VIso, tol 0.001) edge tolerance: native 0.0002474848730652851, port 0.0005275827110284666 (relative difference 2.80E-004)",
            "case 86 (bspline VIso, tol 0.001) new tolerance: native 0.0002474848730652851, port 0.0005275827110284666 (relative difference 2.80E-004)");
        int aCompared = 0, aReparam = 0, aAlready = 0, aFailed = 0;
        for (int c = 0; c < 600; c++)
        {
            bool aSame = anOracle.Int(0, 9) == 0;
            EdgeCase aCase = (c % 3) switch
            {
                0 => PlaneCase(anOracle, aSame),
                1 => CylinderCase(anOracle, aSame),
                _ => BSplineSurfaceCase(anOracle, aSame),
            };
            double aTol = anOracle.Int(0, 2) switch { 0 => 1e-7, 1 => 1e-5, _ => 1e-3 };
            string aWhat = $"case {c} ({aCase.Kind}, tol {aTol})";

            // Native: the edge, then BRepLib::SameParameter
            using var aNS = aCase.NativeS;
            using var aNC3d = aCase.NativeC3d;
            using var aNPC = aCase.NativePC;
            using var aB = new N.BRep_Builder();
            using var aNE = new N.TopoDS_Edge();
            using var aLoc = new N.TopLoc_Location();
            aB.MakeEdge(aNE, aNC3d, aTol);
            aB.UpdateEdge(aNE, aNPC, aNS, aLoc, aTol);
            aB.Range(aNE, aCase.First, aCase.Last);
            aB.SameRange(aNE, true);
            aB.SameParameter(aNE, false);
            double aNewTol = -1.0;
            using N.TopoDS_Edge aNRes = N.BRepLib.SameParameter(aNE, aTol, ref aNewTol, false);
            double aNF = 0, aNL = 0;
            using N.Geom2d_Curve aNResPC = N.BRep_Tool.CurveOnSurface(aNRes, aNS, aLoc, ref aNF, ref aNL)!;

            // Port: BRepLib's path for this edge
            CurveAdaptor HC = new(aCase.PortC3d, aCase.First, aCase.Last);
            CurveAdaptor2D HC2d = new(aCase.PortPC, aCase.First, aCase.Last);
            SurfaceAdaptor HS = new(aCase.PortS);
            double error = ComputeTol(HC, HC2d, HS, 22);
            Assert.True(error <= 1.0e10, $"{aWhat}: BigError");
            SameParameter SameP = new(HC, HC2d, HS, aTol);
            Curve2D aPortPC = aCase.PortPC;
            double maxdist = 0.0;
            bool aTolKnown = true;
            if (SameP.IsSameParameter)
            {
                maxdist = Max(maxdist, SameP.TolReached());
                aAlready++;
            }
            else if (SameP.IsDone)
            {
                // As BRepLib chooses (kernel lane SPM): the fit or the given curve by OCCT's sampled figures, the one kept
                // stated by its distance measured on every knot span where the samples fall short
                double tolreached = SameP.TolReached();
                if (SameP.SampledTolReached() <= error)
                {
                    aPortPC = SameP.Curve2d()!;
                    maxdist = Max(maxdist, tolreached);
                }
                else
                {
                    double measured = SameParameterDeviation.Of(HC, HC2d, HS, aCase.First, aCase.Last);
                    maxdist = Max(maxdist, measured <= error ? error : 1.05 * measured);
                }
                aReparam++;
            }
            else
            {
                // BRepLib then keeps the pcurve (through GeomLib::SameRange on an equal range) and decides the
                // tolerance with BRepCheck's precisions: not mirrored.
                aTolKnown = false;
                aFailed++;
            }

            SameCurve2d(anOracle, aNResPC, aPortPC, aCase.First, aCase.Last, $"{aWhat} pcurve");
            anOracle.Same(aNF, aCase.First, $"{aWhat} first");
            anOracle.Same(aNL, aCase.Last, $"{aWhat} last");
            if (aTolKnown)
            {
                anOracle.Same(aNewTol, Max(maxdist, global::Kerf.Engine.Foundation.Precision.Confusion()), $"{aWhat} new tolerance");
                anOracle.Same(N.BRep_Tool.Tolerance(aNRes), Max(maxdist, global::Kerf.Engine.Foundation.Precision.Confusion()), $"{aWhat} edge tolerance");
            }
            aCompared++;
        }
        output.WriteLine($"{aCompared} edges: {aAlready} already same parameter, {aReparam} reparametrised, {aFailed} failed");
        Assert.True(aReparam > 300, "enough reparametrised edges");
        anOracle.Report("Approx_SameParameter through BRepLib::SameParameter");
    }
}
