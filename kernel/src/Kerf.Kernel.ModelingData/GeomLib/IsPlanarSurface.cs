// Port of: src/ModelingData/TKGeomBase/GeomLib/GeomLib_IsPlanarSurface.hxx
// Port of: src/ModelingData/TKGeomBase/GeomLib/GeomLib_IsPlanarSurface.cxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;
using static Kerf.Geometry.CurveKind;
using static Kerf.Geometry.SurfaceKind;

namespace Kerf.Engine.Geometry.Library;

/// <summary>
/// Finds whether a surface is planar within a tolerance, and its plane. The test is made by the constructor.
/// </summary>
internal sealed class IsPlanarSurface
{
    private readonly Plane3D _plan = new();
    private readonly bool _isPlan;

    /// <summary>Tests whether S is planar within Tol.</summary>
    public IsPlanarSurface(Surface s, double tol = 1.0e-7)
    {
        SurfaceAdaptor AS = new(s);
        SurfaceKind type;

        type = AS.GetType();

        switch (type)
        {
            case Plane:
            {
                _isPlan = true;
                _plan = AS.Plane();
                break;
            }
            case SurfaceKind.Cylinder:
            case SurfaceKind.Cone:
            case SurfaceKind.Sphere:
            case SurfaceKind.Torus:
            {
                _isPlan = false;
                break;
            }

            case SurfaceOfRevolution:
            {
                bool essai = true;
                Point3D p;
                Vector3D DU, DV, dn;
                Direction3D dir = AS.AxeOfRevolution().Direction;
                double umin, umax, vmin, vmax;
                s.ParameterBounds(out umin, out umax, out vmin, out vmax);
                s.D1((umin + umax) / 2, (vmin + vmax) / 2, out p, out DU, out DV);
                if (DU.Magnitude <= Constants.Resolution() || DV.Magnitude <= Constants.Resolution())
                {
                    double newU = (umin + umax) / 2 + (umax - umin) * 0.1;
                    double newV = (vmin + vmax) / 2 + (vmax - vmin) * 0.1;
                    s.D1(newU, newV, out p, out DU, out DV);
                }
                dn = DU.Cross(DV);
                if (dn.Magnitude > 1.0e-7)
                {
                    double angle = dir.AngleRadiansTo(new Direction3D(dn));
                    if (angle > M_PI / 2)
                    {
                        angle = M_PI - angle;
                        dir = dir.Reversed();
                    }
                    essai = (angle < 0.1);
                }

                if (essai)
                {
                    CoordinateSystem axe = new(p, dir);
                    axe = axe.WithXDirection(new Direction3D(DU));
                    _plan = _plan.WithCoordinateSystem(axe);
                    _plan = _plan.WithOrigin(p);
                    Curve3D c;
                    c = s.UIsoCurve(umin);
                    _isPlan = Controle(c, _plan, tol);
                }
                else
                {
                    _isPlan = false;
                }

                break;
            }
            case SurfaceOfExtrusion:
            {
                bool essai = false;
                double umin, umax, vmin, vmax;
                double norm;
                Vector3D Du, Dv, dn;
                Point3D p;

                s.ParameterBounds(out umin, out umax, out vmin, out vmax);
                s.D1((umin + umax) / 2, (vmin + vmax) / 2, out p, out Du, out Dv);
                if (Du.Magnitude <= Constants.Resolution() || Dv.Magnitude <= Constants.Resolution())
                {
                    double newU = (umin + umax) / 2 + (umax - umin) * 0.1;
                    double newV = (vmin + vmax) / 2 + (vmax - vmin) * 0.1;
                    s.D1(newU, newV, out p, out Du, out Dv);
                }
                dn = Du.Cross(Dv);
                norm = dn.Magnitude;
                if (norm > 1.0e-15)
                {
                    dn /= norm;
                    double angmax = tol / (vmax - vmin);
                    Direction3D d = new(dn);
                    essai = (d.IsNormal(AS.Direction(), angmax));
                }
                if (essai)
                {
                    CoordinateSystem axe = new(p, new Direction3D(dn), new Direction3D(Du));
                    _plan = _plan.WithCoordinateSystem(axe);
                    _plan = _plan.WithOrigin(p);
                    Curve3D c;
                    c = s.VIsoCurve((vmin + vmax) / 2);
                    _isPlan = Controle(c, _plan, tol);
                }
                else
                {
                    _isPlan = false;
                }
                break;
            }

            default:
            {
                // Kerf (decision 83402): by the knot spans; a spline smooth at its knots is one interval of CN
                int spansU = AS.NbUIntervals(KnotSpans.EveryKnot), spansV = AS.NbVIntervals(KnotSpans.EveryKnot);
                int smoothU = AS.NbUIntervals(Continuity.CN), smoothV = AS.NbVIntervals(Continuity.CN);
                if ((spansU > smoothU || spansV > smoothV) && type == SurfaceKind.BSplineSurface
                    && Settled(Samples(s, smoothU, smoothV), tol, s, AS.BSpline(), ref _plan) is { } settled)
                {
                    _isPlan = settled;
                    break;
                }

                _isPlan = Controle(Samples(s, spansU, spansV), tol, s, ref _plan, out _);
                break;
            }
        }
    }

    /// <summary>Whether the surface is planar.</summary>
    public bool IsPlanar => _isPlan;

    /// <summary>The plane of the surface; throws StdFail_NotDone if it is not planar.</summary>
    public Plane3D Plan()
    {
        if (!_isPlan)
        {
            throw new NotDoneException(" GeomLib_IsPlanarSurface");
        }
        return _plan;
    }

    // OCCT's grid: eight points and three for each interval, each way
    private static NCollection_Array1<Point3D> Samples(Surface s, int intervalsU, int intervalsV)
    {
        int nbU = 8 + 3 * intervalsU, nbV = 8 + 3 * intervalsV;
        s.ParameterBounds(out double umin, out double umax, out double vmin, out double vmax);
        double du = (umax - umin) / (nbU - 1), dv = (vmax - vmin) / (nbV - 1);
        NCollection_Array1<Point3D> pnts = new(1, nbU * nbV);
        for (int ii = 0, kk = 1; ii < nbU; ii++)
        {
            double u = umin + du * ii;
            for (int jj = 0; jj < nbV; jj++, kk++)
            {
                s.D0(u, vmin + dv * jj, out pnts[kk]);
            }
        }
        return pnts;
    }

    // Kerf (decision 83404): what a few samples of a smooth spline surface (OCCT's grid for it) and its poles prove, so that
    // the grid of every span, a million points at 330 spans each way, is only for what they leave open (null). The gap the
    // grid's test reads is a mean (the root of the mean square distance to the points' best plane), so it is never over
    // the largest distance to any plane. Hence: poles (of positive weights: the surface is in their hull) all within the
    // tolerance of one plane keep every grid's gap within it; and points of the surface, however often each is counted,
    // whose gap is over the tolerance have, for any plane, one further from it than that
    private static bool? Settled(NCollection_Array1<Point3D> few, double tol, Surface s, BSplineSurface spline, ref Plane3D plan)
    {
        Plane3D found = plan;
        if (!Controle(few, tol, s, ref found, out double gap))
        {
            return gap >= tol ? false : null;
        }

        NCollection_Array2<Point3D> poles = spline.InternalPoles();
        NCollection_Array2<double>? weights = spline.InternalWeights();
        double furthest = -1;
        int atU = poles.LowerRow(), atV = poles.LowerCol();
        bool positive = true;
        for (int i = poles.LowerRow(); i <= poles.UpperRow(); i++)
        {
            for (int j = poles.LowerCol(); j <= poles.UpperCol(); j++)
            {
                positive &= weights is null || weights[i, j] > 0;
                double d = found.DistanceTo(poles[i, j]);
                if (!(d <= furthest))
                {
                    (furthest, atU, atV) = (d, i, j);
                }
            }
        }
        if (positive && furthest < tol)
        {
            plan = found;
            return true;
        }

        // Not planar if the surface itself is clearly off (ten times the tolerance) where the furthest pole pulls it
        s.ParameterBounds(out double umin, out double umax, out double vmin, out double vmax);
        double u = PulledAt(spline.InternalUKnotSequence(), spline.UDegree, atU - poles.LowerRow());
        double v = PulledAt(spline.InternalVKnotSequence(), spline.VDegree, atV - poles.LowerCol());
        s.D0(Math.Clamp(u, umin, umax), Math.Clamp(v, vmin, vmax), out Point3D off);
        int nb = few.Length();
        NCollection_Array1<Point3D> weighed = new(1, 2 * nb);
        for (int i = 1; i <= nb; i++)
        {
            weighed[i] = few[i];
            weighed[nb + i] = off;
        }
        global::Kerf.Engine.Geometry.Library.GeomLib.Inertia(weighed, out _, out _, out _, out _, out _, out gap);
        return gap >= 10 * tol ? false : null;
    }

    // The mean of the knots a pole counts, near where it pulls the most. A periodic spline's poles are counted otherwise, and
    // this may be another place: then only the grid of every span is asked, nothing wrong is said
    private static double PulledAt(NCollection_Array1<double> knots, int degree, int pole)
    {
        double sum = 0;
        for (int k = 1; k <= degree; k++)
        {
            sum += knots[Math.Min(knots.Lower() + pole + k, knots.Upper())];
        }
        return sum / degree;
    }

    private static bool Controle(NCollection_Array1<Point3D> poles, double tol, Surface s, ref Plane3D plan, out double gz)
    {
        bool isPlan = false;
        double gx, gy;
        Point3D bary;
        Direction3D dx, dy;
        double tolSingular = global::Kerf.Engine.Foundation.Precision.Confusion();

        global::Kerf.Engine.Geometry.Library.GeomLib.Inertia(poles, out bary, out dx, out dy, out gx, out gy, out gz);
        if (gz < tol && gy > tolSingular)
        {
            Point3D p;
            Vector3D DU, dv;
            double umin, umax, vmin, vmax;
            s.ParameterBounds(out umin, out umax, out vmin, out vmax);
            s.D1((umin + umax) / 2, (vmin + vmax) / 2, out p, out DU, out dv);

            if (DU.MagnitudeSquared > Constants.Resolution() && dv.MagnitudeSquared > Constants.Resolution())
            {
                // Choose DX as close as possible to DU
                Direction3D du = new(DU);
                double angle1 = du.AngleRadiansTo(dx);
                double angle2 = du.AngleRadiansTo(dy);
                if (angle1 > M_PI / 2)
                {
                    angle1 = M_PI - angle1;
                }
                if (angle2 > M_PI / 2)
                {
                    angle2 = M_PI - angle2;
                }
                if (angle2 < angle1)
                {
                    du = dy;
                    dy = dx;
                    dx = du;
                }
                if (dx.AngleRadiansTo(new Direction3D(DU)) > M_PI / 2)
                {
                    dx = dx.Reversed();
                }
                if (dy.AngleRadiansTo(new Direction3D(dv)) > M_PI / 2)
                {
                    dy = dy.Reversed();
                }

                CoordinateSystem axe = new(bary, dx.Cross(dy), dx);
                plan = plan.WithCoordinateSystem(axe);
                plan = plan.WithOrigin(bary);
                isPlan = true;
            }
        }
        return isPlan;
    }

    private static bool Controle(Curve3D c, in Plane3D plan, double tol)
    {
        bool b = true;
        int ii, nb;
        CurveKind type;
        CurveAdaptor ac = new(c);
        type = ac.GetType();

        switch (type)
        {
            case Line:
            {
                nb = 2;
                break;
            }
            case Circle:
            {
                nb = 3;
                break;
            }

            case Ellipse:
            case Hyperbola:
            case Parabola:
            {
                nb = 5;
                break;
            }
            case BezierCurve:
            {
                nb = ac.PoleCount;
                break;
            }
            case BSplineCurve:
            {
                nb = ac.PoleCount;
                break;
            }
            default:
            {
                nb = 8 + 3 * ac.NbIntervals(KnotSpans.EveryKnot);
                break;
            }
        }

        double u, du, f, l, d;
        f = ac.FirstParameter();
        l = ac.LastParameter();
        du = (l - f) / (nb - 1);
        for (ii = 1; ii <= nb && b; ii++)
        {
            u = (ii - 1) * du + f;
            d = plan.DistanceTo(c.Value(u));
            b = d < tol;
        }

        return b;
    }
}
