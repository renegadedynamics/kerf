// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Conversion;
using Kerf.Geometry;
using static Kerf.Geometry.Continuity;

namespace Kerf.Engine.Geometry.Library;

internal static partial class GeomLib
{
    /// <summary>
    /// Kerf (decision 5001, the owner's decision 9 of 5 December 2026): extends the bounded surface by about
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
    /// <exception cref="ConstructionErrorException">No straight extension could be made.</exception>
    internal static void ExtendSurfStraight(ref Surface surface, double length, bool inU, bool after)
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

        global::Kerf.Geometry.BSplineSurface bs = AsBSpline(surface);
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
            bs = Approximated(bs);
            Closed(surface, bs);
        }
        throw new ConstructionErrorException("GeomLib.ExtendSurfStraight: no straight extension");
    }

    // Where the surface closes on itself across its parameters' bounds (a whole turn), its approximation closes only within
    // its tolerance: the two sides made one (their poles' mean), so a straight continuation along the seam leaves from one
    // line, not two lines a hair apart that part further along it
    private static void Closed(Surface surface, global::Kerf.Geometry.BSplineSurface bs)
    {
        surface.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        Surface basis = surface is TrimmedSurface t ? t.BasisSurface : surface;
        double scale = 1.0;
        for (int i = 1; i <= bs.UPoleCount; i++)
        {
            for (int j = 1; j <= bs.VPoleCount; j++)
            {
                scale = Math.Max(scale, Math.Abs(bs.Pole(i, j).X) + Math.Abs(bs.Pole(i, j).Y) + Math.Abs(bs.Pole(i, j).Z));
            }
        }
        double tol = 10 * global::Kerf.Engine.Foundation.Precision.Confusion() + 1e-12 * scale;
        bool rational = bs.IsURational || bs.IsVRational;
        // A side that is a point within the tolerance (a pole of a sphere or of a surface of revolution) made one point
        Collapse(bs, true, 1, tol, rational);
        Collapse(bs, true, bs.UPoleCount, tol, rational);
        Collapse(bs, false, 1, tol, rational);
        Collapse(bs, false, bs.VPoleCount, tol, rational);
        if (!bs.IsUPeriodic && basis.IsUPeriodic && u2 - u1 >= basis.UPeriod * (1 - 1e-9))
        {
            int n = bs.UPoleCount;
            bool close = Enumerable.Range(1, bs.VPoleCount).All(j => bs.Pole(1, j).DistanceTo(bs.Pole(n, j)) <= tol);
            for (int j = 1; close && j <= bs.VPoleCount; j++)
            {
                Point3D mean = Mid(bs.Pole(1, j), bs.Pole(n, j));
                double w = rational ? (bs.Weight(1, j) + bs.Weight(n, j)) / 2 : 1.0;
                bs.SetPole(1, j, mean, w);
                bs.SetPole(n, j, mean, w);
            }
        }
        if (!bs.IsVPeriodic && basis.IsVPeriodic && v2 - v1 >= basis.VPeriod * (1 - 1e-9))
        {
            int n = bs.VPoleCount;
            bool close = Enumerable.Range(1, bs.UPoleCount).All(i => bs.Pole(i, 1).DistanceTo(bs.Pole(i, n)) <= tol);
            for (int i = 1; close && i <= bs.UPoleCount; i++)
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
        int n = uSide ? bs.VPoleCount : bs.UPoleCount;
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

    // The surface as a B-spline over its own parameters: exactly where it is one, or a Bezier, trimmed or not; else approximated
    // as ExtendSurfByLength approximates it
    private static global::Kerf.Geometry.BSplineSurface AsBSpline(Surface surface)
    {
        Surface basis = surface is TrimmedSurface t ? t.BasisSurface : surface;
        if (basis is global::Kerf.Geometry.BSplineSurface || basis is global::Kerf.Geometry.BezierSurface)
        {
            return (global::Kerf.Geometry.BSplineSurface)GeomConvert.SurfaceToBSplineSurface(surface).Copy();
        }
        return Approximated(surface);
    }

    // As ExtendSurfByLength takes a surface that isn't a B-spline (decision 11306): the approximation where it is within the
    // confusion tolerance, else the exact conversion (never for an elementary surface, whose curves would be in other
    // parameters), and where there is none the approximation, said past its tolerance
    private static global::Kerf.Geometry.BSplineSurface Approximated(Surface surface)
    {
        double tol = global::Kerf.Engine.Foundation.Precision.Confusion();
        ApproxSurface theApprox = new(surface, tol, C1, C1, 14, 14, 16, 1);
        if (theApprox.IsWithin)
        {
            return (global::Kerf.Geometry.BSplineSurface)theApprox.Surface()!.Copy();
        }
        // An elementary surface's exact conversion changes its parameters (a circle's rational arcs), which the curves on it
        // are in: never taken
        Surface basis = surface is TrimmedSurface t ? t.BasisSurface : surface;
        if (basis is ElementarySurface && theApprox.HasResult)
        {
            global::Kerf.InexactFits.Report(theApprox.Deviation, tol, "a surface extended straight");
            return (global::Kerf.Geometry.BSplineSurface)theApprox.Surface()!.Copy();
        }
        try
        {
            return (global::Kerf.Geometry.BSplineSurface)GeomConvert.SurfaceToBSplineSurface(surface).Copy();
        }
        catch (Exception caught) when (Refusal.IsFailure(caught) && theApprox.HasResult)
        {
            global::Kerf.InexactFits.Report(theApprox.Deviation, tol, "a surface extended straight");
            return (global::Kerf.Geometry.BSplineSurface)theApprox.Surface()!.Copy();
        }
    }

    // The straight span appended to bs (unfrozen, clamped and of degree 2 or more in the direction); false where a rational
    // surface's weights would fall below a quarter of their value at the bound
    private static bool StraightSpan(global::Kerf.Geometry.BSplineSurface bs, double length, bool inU, bool after,
                                     out global::Kerf.Geometry.BSplineSurface? extended)
    {
        extended = null;
        int p = inU ? bs.UDegree : bs.VDegree;
        int nAlong = inU ? bs.UPoleCount : bs.VPoleCount;
        int nAcross = inU ? bs.VPoleCount : bs.UPoleCount;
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
    /// Kerf (decision 5001): <paramref name="s"/>, a surface of revolution (a sphere, torus, cone, cylinder, a surface of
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
                CoordinateSystem frame = ((ElementarySurface)basis).Position;
                Vector3D z = new Vector3D(frame.XDirection).Crossed(new Vector3D(frame.YDirection));
                axis = new Axis3D(frame.Location, new Direction3D(z));
                break;
            }
            default:
                return false;
        }
        Curve3D? meridian = s switch
        {
            RevolutionSurface rs => rs.BasisCurve,
            global::Kerf.Geometry.OffsetSurface os => OffsetMeridian(os, basis, axis, v1, v2),
            _ => s.UIso(0),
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
        foreach (int end in new[] { 1, curve.PoleCount })
        {
            Point3D q = curve.Pole(end);
            Vector3D r = new(axis.Location, q);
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
        Curve3D meridian = basis is RevolutionSurface r ? r.BasisCurve : basis.UIso(0);
        // The meridian's plane: its normal is the direction of the turn at a point off the axis
        Vector3D a = new(axis.Direction);
        Vector3D? across = null;
        for (int k = 1; k < 8 && across is null; k++)
        {
            Vector3D r0 = new(axis.Location, meridian.Value(v1 + (v2 - v1) * k / 8.0));
            Vector3D turn = a.Crossed(r0);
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
        foreach (double tol in new[] { Math.Max(1e-11, 1e-11 * size), global::Kerf.Engine.Foundation.Precision.Confusion() })
        {
            var approx = new ApproxCurve(trimmed, tol, C2, 64, 14);
            if (approx.IsWithin)
            {
                return (global::Kerf.Geometry.BSplineCurve3D)approx.Curve()!.Copy();
            }
        }
        return null;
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
        int p = c.Degree, n = c.PoleCount;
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
