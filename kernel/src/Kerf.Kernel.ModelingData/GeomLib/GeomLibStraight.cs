// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Conversion;
using Kerf.Geometry;
using static Kerf.Geometry.Continuity;

namespace Kerf.Engine.Geometry.Library;

internal static partial class GeomLib
{
    /// <summary>
    /// Kerf (decision 2893, the owner's decision 9 of 5 December 2026): extends the bounded surface by about
    /// <paramref name="length"/> in U (<paramref name="inU"/>) or V, after its end (<paramref name="after"/>) or before its
    /// start, <b>straight</b>: past the bound, every iso across it is carried on by its tangent line there, not along a
    /// curve that keeps the surface's curvature as <see cref="ExtendSurfByLength"/> does. A mitred offset of a curved face is
    /// so the straight mitre: each face carries on along its tangent past its edge, as flat faces are mitred.
    /// </summary>
    /// <remarks>
    /// <para>Planes, and cylinders and extrusions along their lines, are re-trimmed (their own continuation is straight).
    /// Otherwise the surface is taken as a B-spline over the same parameters: a B-spline or Bézier (trimmed or not) exactly,
    /// anything else approximated within the confusion tolerance as <see cref="ExtendSurfByLength"/> approximates it, so the
    /// curves on it stay on it. In the direction extended, each row of poles is continued by its homogeneous tangent line,
    /// one new span whose poles are <c>H + (k / p) δ H'</c> at the bound: a line in homogeneous space is a line in space, so
    /// each iso goes on straight along its own tangent, with its point and first derivative continuous, and the knot at the
    /// old bound is lowered to multiplicity p − 1 (C1, exactly, as the join is C1).</para>
    /// <para>δ makes the surface's mean speed across the bound, sampled along it, reach <paramref name="length"/> (speeds
    /// under a tenth of the largest, near a point, not counted). Where a rational surface's weights fall along the extension
    /// below a quarter of their value at the bound, it is first approximated by a polynomial one. The caller's surface is
    /// never changed.</para>
    /// </remarks>
    /// <exception cref="StraightNotExactException">No straight extension could be made exactly (decision 2898).</exception>
    internal static void ExtendSurfStraight(ref Surface surface, double length, bool inU, bool after, double tolerance = 0)
    {
        // Nothing to carry on (a bound on the axis it would go towards): a span of no length would make knots that coincide
        if (!(length > 10 * global::Kerf.Engine.Foundation.Precision.Confusion()))
        {
            return;
        }
        // A whole turn, as a surface of revolution untrimmed (a trimmed whole turn isn't periodic, and its face's seam is
        // lost): its meridian carried on
        if (!inU && surface is RevolutionSurface whole && TryExtendRevolvedStraight(whole, whole.BasisCurve.FirstParameter,
                whole.BasisCurve.LastParameter, after ? 0.0 : length, after ? length : 0.0, out Surface? again))
        {
            surface = again!;
            return;
        }
        TrimmedSurface? ts = surface as TrimmedSurface;
        if (ExtendKPart(ref ts, length, inU, after))
        {
            surface = ts!;
            return;
        }

        // A whole turn of a surface of revolution carried on along its meridian: the meridian carried on, turned
        if (!inU && surface is TrimmedSurface turn)
        {
            turn.ParameterBounds(out double tu1, out double tu2, out double tv1, out double tv2);
            Surface turned = turn.BasisSurface;
            if (turned.IsUPeriodic && tu2 - tu1 >= turned.UPeriod * (1 - 1e-9)
                && TryExtendRevolvedStraight(turned, tv1, tv2, after ? 0.0 : length, after ? length : 0.0, out Surface? revolved))
            {
                surface = revolved!;
                return;
            }
        }

        // An offset surface whose basis carried on straight stays developable (an extrusion's, a surface of revolution's): the
        // offset of its basis carried on, exactly
        if (TryExtendOffsetStraight(surface, length, inU, after, tolerance, out Surface? viaBasis))
        {
            surface = viaBasis!;
            return;
        }

        global::Kerf.Geometry.BSplineSurface bs = AsBSpline(surface, tolerance);
        Closed(surface, bs);
        for (int attempt = 0; attempt < 2; attempt++)
        {
            var work = (global::Kerf.Geometry.BSplineSurface)bs.Copy();
            if (inU && work.UDegree < 2)
            {
                work.IncreaseDegree(2, work.VDegree);
            }
            if (!inU && work.VDegree < 2)
            {
                work.IncreaseDegree(work.UDegree, 2);
            }
            if ((inU && work.IsUPeriodic) || (!inU && work.IsVPeriodic))
            {
                work.ParameterBounds(out double u0, out double u1, out double v0, out double v1);
                work.Segment(u0, u1, v0, v1);
            }
            if (StraightSpan(work, length, inU, after, out global::Kerf.Geometry.BSplineSurface? extended))
            {
                surface = extended!;
                return;
            }
            // The weights fall too far along the extension: the same surface as a polynomial one
            bs = Approximated(bs, tolerance);
            Closed(surface, bs);
        }
        throw new StraightNotExactException("GeomLib.ExtendSurfStraight: no straight extension");
    }

    /// <summary>
    /// Kerf (decision 2898): <paramref name="surface"/>, an offset surface, carried on straight as the offset of its basis
    /// carried on straight, exactly, where that is so (see the private overload); false, and the surface unchanged, elsewhere.
    /// A bound never read is carried on so where it can be: cheap, and its basis keeps its degree.
    /// </summary>
    internal static bool TryExtendOffsetStraight(ref Surface surface, double length, bool inU, bool after)
    {
        if (TryExtendOffsetStraight(surface, length, inU, after, 0, out Surface? result))
        {
            surface = result!;
            return true;
        }
        return false;
    }

    /// <summary>
    /// Kerf (decision 2898): an offset surface carried on straight as the offset of its basis carried on straight, where that
    /// is the same surface: where the basis's continuation is developable (its normal the same all along each of its lines, as
    /// an extrusion's and a surface of revolution's are), the offset of each line is the line moved along that normal, so the
    /// offset carried on is the offset's own straight continuation, and exact where the basis's is. Its isos across the bound
    /// must also be the basis's (lines of curvature there, as an extrusion's curve and a meridian are), so both are carried on
    /// along one tangent. False, and nothing made, where the basis isn't so or would come within the offset of an axis it
    /// turns about (its offset would fold there).
    /// </summary>
    private static bool TryExtendOffsetStraight(Surface surface, double length, bool inU, bool after, double tolerance, out Surface? result)
    {
        result = null;
        if ((surface is TrimmedSurface t ? t.BasisSurface : surface) is not global::Kerf.Geometry.OffsetSurface offset)
        {
            return false;
        }
        Surface inner = Untrimmed(offset.BasisSurface);
        // (a B-spline basis too: one carried on straight already on another side, or any whose continuation passes the checks)
        if (inner is not (ExtrusionSurface or RevolutionSurface or CylindricalSurface or ConicalSurface or SphericalSurface or ToroidalSurface
                          or global::Kerf.Geometry.BSplineSurface or global::Kerf.Geometry.BezierSurface))
        {
            return false;
        }
        surface.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        Surface basis;
        try
        {
            basis = new TrimmedSurface(inner, u1, u2, v1, v2);
            ExtendSurfStraight(ref basis, length, inU, after, tolerance);
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return false;
        }
        double d = offset.Offset;
        basis.ParameterBounds(out double b1, out double b2, out double c1, out double c2);
        double bound = inU ? (after ? u2 : u1) : (after ? v2 : v1);
        double far = inU ? (after ? b2 : b1) : (after ? c2 : c1);
        // A basis whose isos are its lines of curvature: an extrusion's, a surface of revolution's (with its axis), or such a
        // basis already carried on straight here (its strips are extrusions of those lines and cones on them, whose isos are
        // too), known without reading derivatives that an approximation of it blurs
        Principal? principal = inner switch
        {
            RevolutionSurface r => new Principal(r.Axis),
            ElementarySurface e => new Principal(new Axis3D(e.CoordinateSystem.Origin, new Direction3D(new Vector3D(e.CoordinateSystem.XDirection).Cross(new Vector3D(e.CoordinateSystem.YDirection))))),
            ExtrusionSurface => new Principal(null),
            _ => PrincipalIsos.TryGetValue(inner, out Principal? known) ? known : null,
        };
        Axis3D? axis = principal?.Axis;
        const int Samples = 9;
        double tol = 1e-3 * global::Kerf.Engine.Foundation.Precision.Confusion();
        for (int k = 0; k < Samples; k++)
        {
            double w = inU ? v1 + (v2 - v1) * k / (Samples - 1) : u1 + (u2 - u1) * k / (Samples - 1);
            if (!(Normal(basis, inU ? bound : w, inU ? w : bound) is { } n0) || !(Normal(basis, inU ? far : w, inU ? w : far) is { } n1))
            {
                continue;
            }
            // Developable along the line: the offset's line is the basis's moved by d n, n the same at both ends
            if (Math.Abs(d) * (n1 - n0).Magnitude > tol)
            {
                return false;
            }
            // The offset's iso across is the basis's (a line of curvature there): their tangents along one line
            inner.D1(inU ? bound : w, inU ? w : bound, out _, out Vector3D bu, out Vector3D bv);
            offset.D1(inU ? bound : w, inU ? w : bound, out _, out Vector3D ou, out Vector3D ov);
            Vector3D bt = inU ? bu : bv, ot = inU ? ou : ov;
            if (principal is null && (!(bt.Magnitude > 0 && ot.Magnitude > 0) || bt.Cross(ot).Magnitude > 1e-9 * bt.Magnitude * ot.Magnitude))
            {
                return false;
            }
            // Clear of the axis by more than the offset: a surface of revolution's offset folds within it
            if (axis is { } ax)
            {
                Point3D p = basis.Value(inU ? far : w, inU ? w : far);
                Vector3D a = new(ax.Direction), r = new(ax.Origin, p);
                if (!((r - a * r.Dot(a)).Magnitude > Math.Abs(d) + 10 * global::Kerf.Engine.Foundation.Precision.Confusion()))
                {
                    return false;
                }
            }
        }
        global::Kerf.Geometry.OffsetSurface made;
        try
        {
            made = offset.WithBasisSurface(basis);
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return false;
        }
        // Evaluated everywhere: an offset of a basis with a point (a surface of revolution's pole, made a B-spline) has no normal
        // there, and its evaluation fails (review 1's corpus C5 and E7, an ellipse's quarter revolved, threw)
        made.ParameterBounds(out double mu1, out double mu2, out double mv1, out double mv2);
        for (int i = 0; i <= 6; i++)
        {
            for (int j = 0; j <= 6; j++)
            {
                try
                {
                    made.D1(mu1 + (mu2 - mu1) * i / 6, mv1 + (mv2 - mv1) * j / 6, out Point3D p, out _, out _);
                    if (!double.IsFinite(p.X + p.Y + p.Z))
                    {
                        return false;
                    }
                }
                catch (Exception caught) when (Refusal.IsFailure(caught))
                {
                    return false;
                }
            }
        }
        // Not folded where the continuation ends: the offset's iso along the far end runs the basis's way (a basis that bends
        // across its lines within the offset there, near a tangent cone's apex, would turn it back)
        for (int k = 0; k < Samples; k++)
        {
            double w = inU ? c1 + (c2 - c1) * (k + 0.5) / Samples : b1 + (b2 - b1) * (k + 0.5) / Samples;
            basis.D1(inU ? far : w, inU ? w : far, out _, out Vector3D bu, out Vector3D bv);
            made.D1(inU ? far : w, inU ? w : far, out _, out Vector3D ou, out Vector3D ov);
            Vector3D bt = inU ? bv : bu, ot = inU ? ov : ou;
            if (bt.Magnitude > 0 && !(bt.Dot(ot) > 0))
            {
                return false;
            }
        }
        if (principal is not null)
        {
            PrincipalIsos.AddOrUpdate(Untrimmed(made.BasisSurface), principal);
        }
        result = made;
        return true;
    }

    // Kerf (decision 2898): the bases made here by carrying on straight a basis whose isos are its lines of curvature, with the
    // axis it turns about if any; weak, so a surface dropped is forgotten
    private static readonly System.Runtime.CompilerServices.ConditionalWeakTable<Surface, Principal> PrincipalIsos = new();

    private sealed record Principal(Axis3D? Axis);

    private static Vector3D? Normal(Surface s, double u, double v)
    {
        s.D1(u, v, out _, out Vector3D du, out Vector3D dv);
        Vector3D n = du.Cross(dv);
        double m = n.Magnitude;
        return m > 1e-12 * (du.Magnitude * dv.Magnitude + 1e-300) && m > 0 ? n / m : null;
    }

    private static Surface Untrimmed(Surface s) => s is TrimmedSurface t ? Untrimmed(t.BasisSurface) : s;

    // Where the surface closes on itself across its parameters' bounds (a whole turn), its approximation closes only within
    // its tolerance: the two sides made one (their poles' mean), so a straight continuation along the seam leaves from one
    // line, not two lines a hair apart that part further along it
    private static void Closed(Surface surface, global::Kerf.Geometry.BSplineSurface bs)
    {
        surface.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        Surface basis = surface is TrimmedSurface t ? t.BasisSurface : surface;
        double scale = 1.0;
        for (int i = 1; i <= bs.UControlPointCount; i++)
        {
            for (int j = 1; j <= bs.VControlPointCount; j++)
            {
                scale = Math.Max(scale, Math.Abs(bs.Pole(i, j).X) + Math.Abs(bs.Pole(i, j).Y) + Math.Abs(bs.Pole(i, j).Z));
            }
        }
        double tol = 10 * global::Kerf.Engine.Foundation.Precision.Confusion() + 1e-12 * scale;
        bool rational = bs.IsURational || bs.IsVRational;
        // A side that is a point within the tolerance (a pole of a sphere or of a surface of revolution) made one point
        Collapse(bs, true, 1, tol, rational);
        Collapse(bs, true, bs.UControlPointCount, tol, rational);
        Collapse(bs, false, 1, tol, rational);
        Collapse(bs, false, bs.VControlPointCount, tol, rational);
        if (!bs.IsUPeriodic && basis.IsUPeriodic && u2 - u1 >= basis.UPeriod * (1 - 1e-9))
        {
            int n = bs.UControlPointCount;
            bool close = Enumerable.Range(1, bs.VControlPointCount).All(j => bs.Pole(1, j).DistanceTo(bs.Pole(n, j)) <= tol);
            for (int j = 1; close && j <= bs.VControlPointCount; j++)
            {
                Point3D mean = Mid(bs.Pole(1, j), bs.Pole(n, j));
                double w = rational ? (bs.Weight(1, j) + bs.Weight(n, j)) / 2 : 1.0;
                bs.SetPole(1, j, mean, w);
                bs.SetPole(n, j, mean, w);
            }
        }
        if (!bs.IsVPeriodic && basis.IsVPeriodic && v2 - v1 >= basis.VPeriod * (1 - 1e-9))
        {
            int n = bs.VControlPointCount;
            bool close = Enumerable.Range(1, bs.UControlPointCount).All(i => bs.Pole(i, 1).DistanceTo(bs.Pole(i, n)) <= tol);
            for (int i = 1; close && i <= bs.UControlPointCount; i++)
            {
                Point3D mean = Mid(bs.Pole(i, 1), bs.Pole(i, n));
                double w = rational ? (bs.Weight(i, 1) + bs.Weight(i, n)) / 2 : 1.0;
                bs.SetPole(i, 1, mean, w);
                bs.SetPole(i, n, mean, w);
            }
        }
    }

    private static Point3D Mid(Point3D a, Point3D b) => new((a.X + b.X) / 2, (a.Y + b.Y) / 2, (a.Z + b.Z) / 2);

    private static void Collapse(global::Kerf.Geometry.BSplineSurface bs, bool uSide, int index, double tol, bool rational)
    {
        int n = uSide ? bs.VControlPointCount : bs.UControlPointCount;
        Point3D P(int k) => uSide ? bs.Pole(index, k) : bs.Pole(k, index);
        double x = 0, y = 0, z = 0;
        for (int k = 1; k <= n; k++)
        {
            (x, y, z) = (x + P(k).X, y + P(k).Y, z + P(k).Z);
        }
        Point3D mean = new(x / n, y / n, z / n);
        for (int k = 1; k <= n; k++)
        {
            if (P(k).DistanceTo(mean) > tol)
            {
                return;
            }
        }
        for (int k = 1; k <= n; k++)
        {
            double w = rational ? (uSide ? bs.Weight(index, k) : bs.Weight(k, index)) : 1.0;
            if (uSide)
            {
                bs.SetPole(index, k, mean, w);
            }
            else
            {
                bs.SetPole(k, index, mean, w);
            }
        }
    }

    // The surface as a B-spline over its own parameters: exactly where it can be (a B-spline or Bezier, an extrusion of one or
    // of a line, a surface of revolution or an elementary one: ExactBSpline); else approximated, within the confusion tolerance
    // and checked, or refused (decision 2898)
    private static global::Kerf.Geometry.BSplineSurface AsBSpline(Surface surface, double tolerance) =>
        ExactBSpline(surface) ?? Approximated(surface, tolerance);

    /// <summary>
    /// Kerf (decision 2898): <paramref name="surface"/> as a B-spline over its own parameters, exactly, or null where it can't
    /// be made so: a B-spline or Bézier as it is; an extrusion of a B-spline, a Bézier or a line, its poles the curve's moved
    /// along the direction (degree 1 across); a surface of revolution, or a cylinder, cone, sphere or torus, as
    /// <c>A(v) + cos u B(v) + sin u C(v)</c>, its meridian's own poles turned (the meridian exact where it is a B-spline or
    /// Bézier, approximated to a part in 1e11 of its size otherwise) and cos and sin over the turn's angles as one polynomial
    /// B-spline to 1e-12. OCCT's conversions keep neither a circle's angle (rational arcs) nor, past a curve's kink in speed
    /// (a C1 knot), the curve: an approximation there was 3.4e-3 out, unsaid (review 1's MUST 1).
    /// </summary>
    private static global::Kerf.Geometry.BSplineSurface? ExactBSpline(Surface surface)
    {
        Surface basis = surface is TrimmedSurface t ? t.BasisSurface : surface;
        if (basis is global::Kerf.Geometry.BSplineSurface || basis is global::Kerf.Geometry.BezierSurface)
        {
            return (global::Kerf.Geometry.BSplineSurface)GeomConvert.SurfaceToBSplineSurface(surface).Copy();
        }
        surface.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        if (global::Kerf.Engine.Foundation.Precision.IsInfinite(u1) || global::Kerf.Engine.Foundation.Precision.IsInfinite(u2)
            || global::Kerf.Engine.Foundation.Precision.IsInfinite(v1) || global::Kerf.Engine.Foundation.Precision.IsInfinite(v2))
        {
            return null;
        }
        global::Kerf.Geometry.BSplineSurface? made = null;
        try
        {
            made = basis switch
            {
                ExtrusionSurface e => ExtrusionAsBSpline(e, u1, u2, v1, v2),
                RevolutionSurface or CylindricalSurface or ConicalSurface or SphericalSurface or ToroidalSurface => RevolvedAsBSpline(basis, u1, u2, v1, v2),
                _ => null,
            };
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return null;
        }
        // Checked against the surface itself: a conversion that isn't the surface is never taken
        return made is not null && Matches(made, surface, u1, u2, v1, v2, 1e-9) ? made : null;
    }

    // Whether b is s over [u1, u2] x [v1, v2], point for point, within tol relative to the size (a grid of 13 x 13, each
    // knot line of either between)
    private static bool Matches(Surface b, Surface s, double u1, double u2, double v1, double v2, double tol)
    {
        double size = 1.0;
        var us = Grid(u1, u2, b, s, true);
        var vs = Grid(v1, v2, b, s, false);
        var worst = 0.0;
        foreach (double u in us)
        {
            foreach (double v in vs)
            {
                Point3D p = s.Value(u, v), q = b.Value(u, v);
                size = Math.Max(size, p.Distance0());
                worst = Math.Max(worst, p.DistanceTo(q));
            }
        }
        return worst <= tol * size;
    }

    // Samples of [a, b]: 13 even ones, and each knot of the B-spline (or of an offset's or trimmed surface's B-spline basis)
    // in that direction with its neighbours a part in 1e4 of the range either side, where the surfaces' speeds may jump
    private static List<double> Grid(double a, double b, Surface x, Surface y, bool inU)
    {
        var list = new List<double>();
        for (int k = 0; k <= 12; k++)
        {
            list.Add(a + (b - a) * k / 12.0);
        }
        foreach (Surface s in new[] { x, y })
        {
            Surface inner = s;
            while (true)
            {
                if (inner is TrimmedSurface tr)
                {
                    inner = tr.BasisSurface;
                }
                else if (inner is global::Kerf.Geometry.OffsetSurface os)
                {
                    inner = os.BasisSurface;
                }
                else
                {
                    break;
                }
            }
            IReadOnlyList<double>? knots = inner switch
            {
                global::Kerf.Geometry.BSplineSurface bs => inU ? bs.UKnots : bs.VKnots,
                ExtrusionSurface e when inU && Untrimmed(e.BasisCurve) is global::Kerf.Geometry.BSplineCurve3D c => c.Knots,
                RevolutionSurface r when !inU && Untrimmed(r.BasisCurve) is global::Kerf.Geometry.BSplineCurve3D c => c.Knots,
                _ => null,
            };
            foreach (double k in knots ?? [])
            {
                foreach (double x0 in new[] { k - 1e-4 * (b - a), k, k + 1e-4 * (b - a) })
                {
                    if (x0 >= a && x0 <= b)
                    {
                        list.Add(x0);
                    }
                }
            }
        }
        return list;
    }

    private static Curve3D Untrimmed(Curve3D c) => c is TrimmedCurve3D t ? Untrimmed(t.BasisCurve) : c;

    // An extrusion of a B-spline, Bezier or line over [u1, u2] x [v1, v2]: the curve's poles (exact, its own parameters) moved
    // by v1 and v2 along the direction
    private static global::Kerf.Geometry.BSplineSurface? ExtrusionAsBSpline(ExtrusionSurface e, double u1, double u2, double v1, double v2)
    {
        Curve3D c = Untrimmed(e.BasisCurve);
        if (c is not (global::Kerf.Geometry.BSplineCurve3D or global::Kerf.Geometry.BezierCurve3D or LineCurve3D))
        {
            return null;
        }
        var curve = (global::Kerf.Geometry.BSplineCurve3D)GeomConvert.CurveToBSplineCurve(new TrimmedCurve3D(c, u1, u2)).Copy();
        if (curve.IsPeriodic)
        {
            curve.SetNotPeriodic();
        }
        Vector3D dir = new(e.Direction);
        int n = curve.ControlPointCount;
        var poles = new NCollection_Array2<Point3D>(1, n, 1, 2);
        var weights = new NCollection_Array2<double>(1, n, 1, 2);
        for (int i = 1; i <= n; i++)
        {
            Point3D p = curve.Pole(i);
            poles[i, 1] = new Point3D(p.X + v1 * dir.X, p.Y + v1 * dir.Y, p.Z + v1 * dir.Z);
            poles[i, 2] = new Point3D(p.X + v2 * dir.X, p.Y + v2 * dir.Y, p.Z + v2 * dir.Z);
            weights[i, 1] = weights[i, 2] = curve.IsRational ? curve.Weight(i) : 1.0;
        }
        NCollection_Array1<double> uKnots = Array1(curve.Knots);
        NCollection_Array1<int> uMults = Array1(curve.Multiplicities);
        NCollection_Array1<double> vKnots = Array1<double>([v1, v2]);
        NCollection_Array1<int> vMults = Array1<int>([2, 2]);
        return curve.IsRational
            ? new global::Kerf.Geometry.BSplineSurface(poles, weights, uKnots, vKnots, uMults, vMults, curve.Degree, 1, false, false)
            : new global::Kerf.Geometry.BSplineSurface(poles, uKnots, vKnots, uMults, vMults, curve.Degree, 1, false, false);
    }

    // A surface of revolution (or a cylinder, cone, sphere or torus: their meridian UIso(0) turned about their axis) over
    // [u1, u2] x [v1, v2] as a B-spline in the same parameters: P(u, v) = A(v) + cos u B(v) + sin u C(v), with A the meridian's
    // point on the axis, B its radius and C = axis ^ B. Each is an affine image of the meridian, so its poles are the meridian's
    // poles' images, with the meridian's weights; cos u and sin u are a polynomial B-spline over [u1, u2] (the unit circle,
    // approximated in its own angle), whose poles (x_i, y_i) give the surface's poles A_j + x_i B_j + y_i C_j.
    private static global::Kerf.Geometry.BSplineSurface? RevolvedAsBSpline(Surface basis, double u1, double u2, double v1, double v2)
    {
        Axis3D axis;
        Curve3D meridian;
        if (basis is RevolutionSurface r)
        {
            axis = r.Axis;
            meridian = r.BasisCurve;
        }
        else
        {
            CoordinateSystem frame = ((ElementarySurface)basis).CoordinateSystem;
            Vector3D z = new Vector3D(frame.XDirection).Cross(new Vector3D(frame.YDirection));
            axis = new Axis3D(frame.Origin, new Direction3D(z));
            meridian = basis.UIsoCurve(0);
        }
        global::Kerf.Geometry.BSplineCurve3D? m = MeridianSpline(meridian, v1, v2);
        global::Kerf.Geometry.BSplineCurve3D? turn = UnitTurn(u1, u2);
        if (m is null || turn is null)
        {
            return null;
        }
        Vector3D a = new(axis.Direction);
        Point3D o = axis.Origin;
        int nu = turn.ControlPointCount, nv = m.ControlPointCount;
        var poles = new NCollection_Array2<Point3D>(1, nu, 1, nv);
        var weights = new NCollection_Array2<double>(1, nu, 1, nv);
        for (int j = 1; j <= nv; j++)
        {
            Vector3D q = new(o, m.Pole(j));
            double h = q.Dot(a);
            Vector3D radius = q - a * h;
            Vector3D side = a.Cross(radius);
            for (int i = 1; i <= nu; i++)
            {
                Point3D c = turn.Pole(i);
                poles[i, j] = new Point3D(o.X + a.X * h + c.X * radius.X + c.Y * side.X,
                                          o.Y + a.Y * h + c.X * radius.Y + c.Y * side.Y,
                                          o.Z + a.Z * h + c.X * radius.Z + c.Y * side.Z);
                weights[i, j] = m.IsRational ? m.Weight(j) : 1.0;
            }
        }
        NCollection_Array1<double> uKnots = Array1(turn.Knots), vKnots = Array1(m.Knots);
        NCollection_Array1<int> uMults = Array1(turn.Multiplicities), vMults = Array1(m.Multiplicities);
        return m.IsRational
            ? new global::Kerf.Geometry.BSplineSurface(poles, weights, uKnots, vKnots, uMults, vMults, turn.Degree, m.Degree, false, false)
            : new global::Kerf.Geometry.BSplineSurface(poles, uKnots, vKnots, uMults, vMults, turn.Degree, m.Degree, false, false);
    }

    // (cos u, sin u, 0) over [u1, u2] as a polynomial B-spline in u itself, within 1e-12 (or null)
    private static global::Kerf.Geometry.BSplineCurve3D? UnitTurn(double u1, double u2)
    {
        var circle = new CircleCurve3D(new Circle3D(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 1.0));
        var arc = new TrimmedCurve3D(circle, u1, u2);
        foreach (double tol in new[] { 1e-13, 1e-12 })
        {
            var approx = new ApproxCurve(arc, tol, C2, 64, 14);
            if (approx.IsWithin && approx.Curve() is global::Kerf.Geometry.BSplineCurve3D b
                && Math.Abs(b.FirstParameter - u1) <= 1e-12 * (1 + Math.Abs(u1)) && Math.Abs(b.LastParameter - u2) <= 1e-12 * (1 + Math.Abs(u2)))
            {
                return (global::Kerf.Geometry.BSplineCurve3D)b.Copy();
            }
        }
        return null;
    }

    // Where no exact B-spline is made (an offset surface, whose basis isn't carried on straight as itself: see
    // TryExtendOffsetStraight), as ExtendSurfByLength approximates it (decision 2797), within the confusion tolerance, and
    // checked again against the surface, knot lines of its basis included (an offset's speed jumps at its basis's C1 knots,
    // where an approximation's own errors are largest). Never OCCT's conversion of a surface it can't convert exactly: of an
    // offset surface that approximates to 1e-4, unsaid. Where none is within, refused (decision 2898).
    private static global::Kerf.Geometry.BSplineSurface Approximated(Surface surface, double tolerance)
    {
        double tol = global::Kerf.Engine.Foundation.Precision.Confusion();
        surface.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        // Within the confusion tolerance: OCCT's (C1, 16 spans), then more spans, then C0 where the surface's speed jumps (an
        // offset across its basis's C1 knots): the first within it on the check's grid. Else, where the operation's own
        // tolerance is coarser, within that, said (a warning, geometry.conversion-inexact, with how far it is from the
        // surface: a freeform face's offset across a knot where its basis is only C1 or C0, a loft's to a square)
        foreach (double within in tolerance > tol ? new[] { tol, tolerance } : new[] { tol })
        {
            foreach (var (order, spans) in new[] { (C1, 16), (C1, 64), (C0, 64) })
            {
                // (a surface that can't be evaluated where the approximation reads it, an offset at a pole, has none)
                ApproxSurface theApprox;
                try
                {
                    theApprox = new(surface, within, order, order, 14, 14, spans, 1);
                }
                catch (Exception caught) when (Refusal.IsFailure(caught))
                {
                    continue;
                }
                if (theApprox.IsWithin && theApprox.Surface() is global::Kerf.Geometry.BSplineSurface b
                    && Furthest(b, surface, u1, u2, v1, v2) is var furthest && furthest <= within)
                {
                    if (furthest > tol && global::Kerf.InexactFits.IsWatched)
                    {
                        global::Kerf.InexactFits.Report(Math.Max(furthest, theApprox.Deviation), tol, "a mitred offset's face carried on straight");
                    }
                    return (global::Kerf.Geometry.BSplineSurface)b.Copy();
                }
            }
        }
        throw new StraightNotExactException("GeomLib.ExtendSurfStraight: the surface can't be carried on straight exactly: "
            + "no B-spline of it within the tolerance");
    }

    // How far b is from s on the grid of Matches
    private static double Furthest(Surface b, Surface s, double u1, double u2, double v1, double v2)
    {
        double furthest = 0;
        foreach (double u in Grid(u1, u2, b, s, true))
        {
            foreach (double v in Grid(v1, v2, b, s, false))
            {
                double d;
                try
                {
                    d = s.Value(u, v).DistanceTo(b.Value(u, v));
                }
                catch (Exception caught) when (Refusal.IsFailure(caught))
                {
                    return double.PositiveInfinity;
                }
                furthest = double.IsNaN(d) ? double.PositiveInfinity : Math.Max(furthest, d);
            }
        }
        return furthest;
    }

    // The straight span appended to bs (unfrozen, clamped and of degree 2 or more in the direction); false where a rational
    // surface's weights would fall below a quarter of their value at the bound
    private static bool StraightSpan(global::Kerf.Geometry.BSplineSurface bs, double length, bool inU, bool after,
                                     out global::Kerf.Geometry.BSplineSurface? extended)
    {
        extended = null;
        int p = inU ? bs.UDegree : bs.VDegree;
        int nAlong = inU ? bs.UControlPointCount : bs.VControlPointCount;
        int nAcross = inU ? bs.VControlPointCount : bs.UControlPointCount;
        IReadOnlyList<double> flat = inU ? bs.UKnotSequence : bs.VKnotSequence;
        bool rational = bs.IsURational || bs.IsVRational;
        Point3D Pole(int a, int b) => inU ? bs.Pole(a, b) : bs.Pole(b, a);
        double Weight(int a, int b) => rational ? (inU ? bs.Weight(a, b) : bs.Weight(b, a)) : 1.0;

        // The bound's row and the one next to it, and the derivative's factor there (a clamped end)
        int end = after ? nAlong : 1, next = after ? nAlong - 1 : 2;
        double bound = after ? flat[nAlong + p - 1] : flat[0];
        double inner = after ? flat[nAlong - 1] : flat[p + 1];
        double factor = p / Math.Abs(bound - inner);
        if (!double.IsFinite(factor))
        {
            return false;
        }

        // Each row's homogeneous point at the bound and its derivative outwards
        var hx = new double[nAcross, 4];
        var dx = new double[nAcross, 4];
        double fastest = 0;
        var speeds = new double[nAcross];
        for (int b = 1; b <= nAcross; b++)
        {
            Point3D pe = Pole(end, b), pn = Pole(next, b);
            double we = Weight(end, b), wn = Weight(next, b);
            double[] he = [we * pe.X, we * pe.Y, we * pe.Z, we];
            double[] hn = [wn * pn.X, wn * pn.Y, wn * pn.Z, wn];
            for (int c = 0; c < 4; c++)
            {
                hx[b - 1, c] = he[c];
                dx[b - 1, c] = factor * (he[c] - hn[c]);
            }
            // The row's speed in space at the bound: (D - P D_w) / w
            double sx = (dx[b - 1, 0] - pe.X * dx[b - 1, 3]) / we;
            double sy = (dx[b - 1, 1] - pe.Y * dx[b - 1, 3]) / we;
            double sz = (dx[b - 1, 2] - pe.Z * dx[b - 1, 3]) / we;
            speeds[b - 1] = Math.Sqrt(sx * sx + sy * sy + sz * sz);
            fastest = Math.Max(fastest, speeds[b - 1]);
        }
        if (!(fastest > 0.0) || !double.IsFinite(fastest))
        {
            return false;
        }
        // The surface's own speed across the bound, sampled along it (a row of poles isn't on the surface, and its speed
        // isn't the surface's): δ makes the mean of them reach the length. A face carried on to its axis (a pole, offset)
        // has every line at one speed, so each reaches the axis there
        bs.ParameterBounds(out double su1, out double su2, out double sv1, out double sv2);
        double meanSpeed = 0;
        int counted = 0;
        const int Samples = 17;
        var sampled = new double[Samples];
        for (int k = 0; k < Samples; k++)
        {
            double w = inU ? sv1 + (sv2 - sv1) * k / (Samples - 1) : su1 + (su2 - su1) * k / (Samples - 1);
            bs.D1(inU ? bound : w, inU ? w : bound, out _, out Vector3D du, out Vector3D dv);
            sampled[k] = (inU ? du : dv).Magnitude;
        }
        double quickest = sampled.Max();
        foreach (double sp in sampled.Where(x => x >= 0.1 * quickest && double.IsFinite(x)))
        {
            meanSpeed += sp;
            counted++;
        }
        if (counted == 0 || !(meanSpeed > 0.0))
        {
            return false;
        }
        double delta = length / (meanSpeed / counted);
        for (int b = 0; b < nAcross; b++)
        {
            if (hx[b, 3] + delta * dx[b, 3] < 0.25 * hx[b, 3])
            {
                return false;
            }
        }

        // The new poles and weights, rows along the direction extended
        int nNew = nAlong + p;
        var poles = new NCollection_Array2<Point3D>(1, inU ? nNew : nAcross, 1, inU ? nAcross : nNew);
        var weights = new NCollection_Array2<double>(1, inU ? nNew : nAcross, 1, inU ? nAcross : nNew);
        int shift = after ? 0 : p;
        for (int a = 1; a <= nAlong; a++)
        {
            for (int b = 1; b <= nAcross; b++)
            {
                Set(a + shift, b, Pole(a, b), Weight(a, b));
            }
        }
        for (int k = 1; k <= p; k++)
        {
            int a = after ? nAlong + k : p + 1 - k;
            double s = delta * k / p;
            for (int b = 0; b < nAcross; b++)
            {
                double w = hx[b, 3] + s * dx[b, 3];
                var q = new Point3D((hx[b, 0] + s * dx[b, 0]) / w, (hx[b, 1] + s * dx[b, 1]) / w, (hx[b, 2] + s * dx[b, 2]) / w);
                Set(a, b + 1, q, w);
            }
        }

        // Where the lines meet in a point at the far end (a pole carried on to its axis), they are made to meet exactly: their
        // ends, a hair apart where the rows' speeds aren't quite alike (a loft's approximated rings), would leave a tiny
        // curve there for an edge that is a point
        {
            int far = after ? nNew : 1;
            double mx = 0, my = 0, mz = 0;
            for (int b = 1; b <= nAcross; b++)
            {
                Point3D q = inU ? poles[far, b] : poles[b, far];
                (mx, my, mz) = (mx + q.X, my + q.Y, mz + q.Z);
            }
            Point3D mean = new(mx / nAcross, my / nAcross, mz / nAcross);
            double spread = 0;
            for (int b = 1; b <= nAcross; b++)
            {
                spread = Math.Max(spread, (inU ? poles[far, b] : poles[b, far]).DistanceTo(mean));
            }
            if (nAcross > 1 && spread > 0 && spread <= 10 * global::Kerf.Engine.Foundation.Precision.Confusion() + 1e-9 * length)
            {
                for (int b = 1; b <= nAcross; b++)
                {
                    Set(far, b, mean, inU ? weights[far, b] : weights[b, far]);
                }
            }
        }

        // The knots: the bound's multiplicity p, the new bound's p + 1
        IReadOnlyList<double> knots = inU ? bs.UKnots : bs.VKnots;
        IReadOnlyList<int> mults = inU ? bs.UMultiplicities : bs.VMultiplicities;
        var newKnots = new NCollection_Array1<double>(1, knots.Count + 1);
        var newMults = new NCollection_Array1<int>(1, knots.Count + 1);
        for (int i = 0; i < knots.Count; i++)
        {
            newKnots[i + 1 + (after ? 0 : 1)] = knots[i];
            newMults[i + 1 + (after ? 0 : 1)] = mults[i];
        }
        if (after)
        {
            newMults[knots.Count] = p;
            newKnots[knots.Count + 1] = bound + delta;
            newMults[knots.Count + 1] = p + 1;
        }
        else
        {
            newMults[2] = p;
            newKnots[1] = bound - delta;
            newMults[1] = p + 1;
        }
        NCollection_Array1<double> otherKnots = Array1(inU ? bs.VKnots : bs.UKnots);
        NCollection_Array1<int> otherMults = Array1(inU ? bs.VMultiplicities : bs.UMultiplicities);
        int uDeg = bs.UDegree, vDeg = bs.VDegree;
        bool uPer = inU ? false : bs.IsUPeriodic, vPer = inU ? bs.IsVPeriodic : false;
        extended = inU
            ? (rational ? new global::Kerf.Geometry.BSplineSurface(poles, weights, newKnots, otherKnots, newMults, otherMults, uDeg, vDeg, uPer, vPer)
                        : new global::Kerf.Geometry.BSplineSurface(poles, newKnots, otherKnots, newMults, otherMults, uDeg, vDeg, uPer, vPer))
            : (rational ? new global::Kerf.Geometry.BSplineSurface(poles, weights, otherKnots, newKnots, otherMults, newMults, uDeg, vDeg, uPer, vPer)
                        : new global::Kerf.Geometry.BSplineSurface(poles, otherKnots, newKnots, otherMults, newMults, uDeg, vDeg, uPer, vPer));

        // The join is C1 by construction: the knot lowered to p - 1 (no change beyond rounding; kept as it is if not)
        int joint = after ? knots.Count : 2;
        double tol = 1e-3 * global::Kerf.Engine.Foundation.Precision.Confusion();
        if (inU)
        {
            extended.RemoveUKnot(joint, p - 1, tol);
        }
        else
        {
            extended.RemoveVKnot(joint, p - 1, tol);
        }
        return true;

        void Set(int a, int b, Point3D q, double w)
        {
            if (inU)
            {
                poles[a, b] = q;
                weights[a, b] = w;
            }
            else
            {
                poles[b, a] = q;
                weights[b, a] = w;
            }
        }
    }

    /// <summary>
    /// Kerf (decision 2893): <paramref name="s"/>, a surface of revolution (a sphere, torus, cone, cylinder, a surface of
    /// revolution or an offset of one) over a whole turn and over its meridian's parameters [<paramref name="v1"/>,
    /// <paramref name="v2"/>], carried on straight past either end of the meridian (by <paramref name="lengthFirst"/> before
    /// <paramref name="v1"/>, <paramref name="lengthLast"/> after <paramref name="v2"/>; nought: not there), as a surface
    /// of revolution of the meridian carried on along its tangents. Its turn stays exact and closed, as it can't in one
    /// approximated B-spline. False where <paramref name="s"/> isn't found to be such a surface.
    /// </summary>
    internal static bool TryExtendRevolvedStraight(Surface s, double v1, double v2, double lengthFirst, double lengthLast,
                                                   out Surface? result)
    {
        result = null;
        // (a trimmed offset surface holds the offset of its basis trimmed)
        static Surface Untrimmed(Surface x) => x is TrimmedSurface t ? Untrimmed(t.BasisSurface) : x;
        s = Untrimmed(s);
        Surface basis = s is global::Kerf.Geometry.OffsetSurface o ? Untrimmed(o.BasisSurface) : s;
        Axis3D axis;
        switch (basis)
        {
            case RevolutionSurface r:
                axis = r.Axis;
                break;
            case SphericalSurface or ToroidalSurface or ConicalSurface or CylindricalSurface:
            {
                CoordinateSystem frame = ((ElementarySurface)basis).CoordinateSystem;
                Vector3D z = new Vector3D(frame.XDirection).Cross(new Vector3D(frame.YDirection));
                axis = new Axis3D(frame.Origin, new Direction3D(z));
                break;
            }
            default:
                return false;
        }
        Curve3D? meridian = s switch
        {
            RevolutionSurface rs => rs.BasisCurve,
            global::Kerf.Geometry.OffsetSurface os => OffsetMeridian(os, basis, axis, v1, v2),
            _ => s.UIsoCurve(0),
        };
        if (meridian is null)
        {
            return false;
        }
        // The surface must be the meridian turned about the axis by u
        for (int k = 0; k < 4; k++)
        {
            double u = 0.3 + 1.4 * k, v = v1 + (v2 - v1) * (0.2 + 0.2 * k);
            Point3D a = s.Value(u, v), b = meridian.Value(v).Rotated(axis, u);
            if (!(a.DistanceTo(b) <= 1e-9 * (1 + a.Distance0())))
            {
                return false;
            }
        }
        global::Kerf.Geometry.BSplineCurve3D? curve = MeridianSpline(meridian, v1, v2);
        if (curve is null)
        {
            return false;
        }
        if (lengthFirst > 0.0 && !StraightCurve(ref curve, lengthFirst, false))
        {
            return false;
        }
        if (lengthLast > 0.0 && !StraightCurve(ref curve, lengthLast, true))
        {
            return false;
        }
        // An end at a pole, or carried on to the axis, within the tolerance of the axis, put on it: approximated or carried
        // on, it may fall a hair across, and the surface would cross itself there
        Vector3D along = new(axis.Direction);
        foreach (int end in new[] { 1, curve.ControlPointCount })
        {
            Point3D q = curve.Pole(end);
            Vector3D r = new(axis.Origin, q);
            Vector3D radial = r - along * r.Dot(along);
            if (radial.Magnitude > 0 && radial.Magnitude <= 10 * global::Kerf.Engine.Foundation.Precision.Confusion() * (1 + q.Distance0()))
            {
                curve.SetPole(end, new Point3D(q.X - radial.X, q.Y - radial.Y, q.Z - radial.Z));
            }
        }

        result = new RevolutionSurface(curve, axis);
        return true;
    }

    // The meridian of an offset of a surface of revolution, exactly (the offset surface's own iso is approximated to 1e-6):
    // the basis's meridian offset in its plane, along the normal there (the meridian's tangent turned a right angle in its
    // plane, as the surface's normal is where the meridian is off the axis)
    private static Curve3D? OffsetMeridian(global::Kerf.Geometry.OffsetSurface offset, Surface basis, Axis3D axis, double v1, double v2)
    {
        Curve3D meridian = basis is RevolutionSurface r ? r.BasisCurve : basis.UIsoCurve(0);
        // The meridian's plane: its normal is the direction of the turn at a point off the axis
        Vector3D a = new(axis.Direction);
        Vector3D? across = null;
        for (int k = 1; k < 8 && across is null; k++)
        {
            Vector3D r0 = new(axis.Origin, meridian.Value(v1 + (v2 - v1) * k / 8.0));
            Vector3D turn = a.Cross(r0);
            if (turn.Magnitude > 1e-9 * (1 + r0.Magnitude))
            {
                across = turn / turn.Magnitude;
            }
        }
        if (across is null)
        {
            return null;
        }
        // Geom_OffsetCurve's point is C + d (T ^ V) / |T ^ V|; the surface's normal at u = 0 is (turn ^ T), so V = -turn
        try
        {
            return new OffsetCurve3D(meridian, offset.Offset, new Direction3D(-across.Value));
        }
        catch (Exception caught) when (Refusal.IsFailure(caught))
        {
            return null;
        }
    }

    private static double Distance0(this Point3D p) => Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z);

    // The meridian over [v1, v2] as a B-spline over the same parameters: exactly where it is one or a Bezier, else
    // approximated to a part in 1e11 of its size (its tangent at the ends is what the straight continuation follows)
    private static global::Kerf.Geometry.BSplineCurve3D? MeridianSpline(Curve3D meridian, double v1, double v2)
    {
        Curve3D basis = meridian is TrimmedCurve3D t ? t.BasisCurve : meridian;
        if (basis is global::Kerf.Geometry.BSplineCurve3D or global::Kerf.Geometry.BezierCurve3D)
        {
            var exact = (global::Kerf.Geometry.BSplineCurve3D)GeomConvert.CurveToBSplineCurve(basis).Copy();
            if (exact.IsPeriodic)
            {
                exact.SetNotPeriodic();
            }
            exact.Segment(v1, v2);
            return exact;
        }
        Point3D a = meridian.Value(v1), b = meridian.Value(v2), c = meridian.Value(0.5 * (v1 + v2));
        double size = Math.Max(a.DistanceTo(b), Math.Max(a.DistanceTo(c), b.DistanceTo(c)));
        var trimmed = new TrimmedCurve3D(meridian, v1, v2);
        // Decision 2898: smooth where it can be; else only C1 or C0 (an offset of a meridian with a C1 knot has a kink in speed
        // there, which a C2 approximation smooths over, out by up to 2.9e-5 in a volume while it said it was within); and
        // each checked against the curve itself, its basis's knots and their neighbours included
        foreach (double tol in new[] { Math.Max(1e-11, 1e-11 * size), global::Kerf.Engine.Foundation.Precision.Confusion() })
        {
            foreach (Continuity order in new[] { C2, C1, C0 })
            {
                var approx = new ApproxCurve(trimmed, tol, order, 200, 14);
                if (approx.IsWithin && approx.Curve() is global::Kerf.Geometry.BSplineCurve3D spline && OnCurve(spline, meridian, v1, v2, tol))
                {
                    return (global::Kerf.Geometry.BSplineCurve3D)spline.Copy();
                }
            }
        }
        return null;
    }

    // Whether spline is curve over [v1, v2] within tol: at 65 even points, and at each knot of the B-spline under curve (an offset
    // curve's basis, a trimmed curve's) with its neighbours a part in 1e4 of the range either side
    private static bool OnCurve(global::Kerf.Geometry.BSplineCurve3D spline, Curve3D curve, double v1, double v2, double tol)
    {
        var ts = new List<double>();
        for (int k = 0; k <= 64; k++)
        {
            ts.Add(v1 + (v2 - v1) * k / 64.0);
        }
        Curve3D inner = curve;
        while (true)
        {
            if (inner is TrimmedCurve3D t)
            {
                inner = t.BasisCurve;
            }
            else if (inner is OffsetCurve3D o)
            {
                inner = o.BasisCurve;
            }
            else
            {
                break;
            }
        }
        if (inner is global::Kerf.Geometry.BSplineCurve3D b)
        {
            foreach (double k in b.Knots)
            {
                foreach (double x in new[] { k - 1e-4 * (v2 - v1), k, k + 1e-4 * (v2 - v1) })
                {
                    if (x >= v1 && x <= v2)
                    {
                        ts.Add(x);
                    }
                }
            }
        }
        return ts.All(x => spline.Value(x).DistanceTo(curve.Value(x)) <= tol);
    }

    // The curve carried on straight by length past its end or before its start: one span on its homogeneous tangent line,
    // the knot at the old end lowered to C1 (exact, as the join is C1)
    private static bool StraightCurve(ref global::Kerf.Geometry.BSplineCurve3D curve, double length, bool after)
    {
        var c = (global::Kerf.Geometry.BSplineCurve3D)curve.Copy();
        if (c.Degree < 2)
        {
            c.IncreaseDegree(2);
        }
        int p = c.Degree, n = c.ControlPointCount;
        IReadOnlyList<double> flat = c.KnotSequence;
        double bound = after ? flat[n + p] : flat[0];
        double inner = after ? flat[n - 1] : flat[p + 1];
        double factor = p / Math.Abs(bound - inner);
        int end = after ? n : 1, next = after ? n - 1 : 2;
        bool rational = c.IsRational;
        double we = rational ? c.Weight(end) : 1.0, wn = rational ? c.Weight(next) : 1.0;
        Point3D pe = c.Pole(end), pn = c.Pole(next);
        double[] h = [we * pe.X, we * pe.Y, we * pe.Z, we];
        double[] d = [factor * (h[0] - wn * pn.X), factor * (h[1] - wn * pn.Y), factor * (h[2] - wn * pn.Z), factor * (we - wn)];
        c.D1(bound, out _, out Vector3D speed);
        double delta = length / speed.Magnitude;
        if (!double.IsFinite(delta) || h[3] + delta * d[3] < 0.25 * h[3])
        {
            return false;
        }
        var poles = new NCollection_Array1<Point3D>(1, n + p);
        var weights = new NCollection_Array1<double>(1, n + p);
        int shift = after ? 0 : p;
        for (int i = 1; i <= n; i++)
        {
            poles[i + shift] = c.Pole(i);
            weights[i + shift] = rational ? c.Weight(i) : 1.0;
        }
        for (int k = 1; k <= p; k++)
        {
            int i = after ? n + k : p + 1 - k;
            double s = delta * k / p;
            double w = h[3] + s * d[3];
            poles[i] = new Point3D((h[0] + s * d[0]) / w, (h[1] + s * d[1]) / w, (h[2] + s * d[2]) / w);
            weights[i] = w;
        }
        IReadOnlyList<double> knots = c.Knots;
        IReadOnlyList<int> mults = c.Multiplicities;
        var newKnots = new NCollection_Array1<double>(1, knots.Count + 1);
        var newMults = new NCollection_Array1<int>(1, knots.Count + 1);
        for (int i = 0; i < knots.Count; i++)
        {
            newKnots[i + 1 + (after ? 0 : 1)] = knots[i];
            newMults[i + 1 + (after ? 0 : 1)] = mults[i];
        }
        if (after)
        {
            newMults[knots.Count] = p;
            newKnots[knots.Count + 1] = bound + delta;
            newMults[knots.Count + 1] = p + 1;
        }
        else
        {
            newMults[2] = p;
            newKnots[1] = bound - delta;
            newMults[1] = p + 1;
        }
        var extended = rational
            ? new global::Kerf.Geometry.BSplineCurve3D(poles, weights, newKnots, newMults, p)
            : new global::Kerf.Geometry.BSplineCurve3D(poles, newKnots, newMults, p);
        extended.RemoveKnot(after ? knots.Count : 2, p - 1, 1e-3 * global::Kerf.Engine.Foundation.Precision.Confusion());
        curve = extended;
        return true;
    }

    private static NCollection_Array1<T> Array1<T>(IReadOnlyList<T> values)
    {
        var array = new NCollection_Array1<T>(1, values.Count);
        for (int i = 0; i < values.Count; i++)
        {
            array[i + 1] = values[i];
        }
        return array;
    }
}

/// <summary>
/// Kerf (decision 2898): a mitred offset's face that can't be carried on straight exactly (no B-spline of it, or of its
/// offset's basis carried on, within the confusion tolerance): the offset is refused, <c>offset.mitre-not-straight</c>, never
/// built on an approximation past its tolerance.
/// </summary>
internal sealed class StraightNotExactException : ConstructionErrorException
{
    public StraightNotExactException(string message) : base(message) { }
}
