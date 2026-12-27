// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Concurrent;
using System.Runtime.CompilerServices;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Meshing;

/// <summary>
/// Kerf: bounds on a surface's first and second derivatives over a box of its parameters, proved from its poles (decision
/// 2869), for <see cref="MeshDeviation"/>: a B-spline or a Bézier surface, rational or not and not periodic, or an
/// extrusion or a revolution of a line or of such a curve.
/// </summary>
/// <remarks>
/// <para>
/// The surface is cut into its Bézier patches (knots inserted until each inner knot is as many as the degree), and the patch
/// under a box cut down to the box (de Casteljau), in homogeneous form: A = w P and w. A Bézier's derivatives are Béziers
/// whose poles are its poles' differences, and a Bézier's value is a convex combination of its poles, so no larger than the
/// largest; the weights are positive (a surface with one that isn't is left to sampling), so w is at least the box's least.
/// Taken about a centre c, S − c is a weighted mean of the box's poles less c, so no further than the furthest, and S_u = (A_u
/// − w_u (S − c)) / w, S_uu = (A_uu − 2 w_u S_u − w_uu (S − c)) / w, S_uv = (A_uv − w_u S_v − w_v S_u − w_uv (S − c)) / w,
/// likewise in v, each part bounded from its own poles. As the box shrinks its poles close on the surface, so the bounds
/// close on the derivatives' own sizes there.
/// </para>
/// <para>
/// An extrusion's S_u and S_uu are its curve's, S_v its direction, the others nothing. A revolution's S_v and S_vv are its
/// curve's, S_u and S_uu its distance from the axis, which is convex along the curve so at most its poles' furthest (a
/// line's furthest end of the box), and S_uv the axis crossed with its curve's first derivative, so the size of that
/// derivative's part square to the axis: nothing on a cylinder (decision 84403).
/// </para>
/// </remarks>
internal sealed class PoleBounds
{
    private readonly Patches? _patches;
    private readonly Kind _kind;
    private readonly Axis3D _axis;
    private readonly Axis3D _line;
    private readonly double _scale;
    private readonly Transform3D _placing;
    private readonly Face _faceShape;
    private (double ULo, double UHi, double VLo, double VHi)? _faceBounds;

    private enum Kind
    {
        Surface,
        Extrusion,
        Revolution,
        LineRevolution,
        Flat,
        None,
    }

    // Kerf (decision 3173): what a frozen TShape's geometry makes (its Bézier patches, cut by knot insertion, the cost of a
    // B-spline of many poles) is kept with it, by the bounds asked for; a PoleBounds is that placed as the shape is. The
    // patches are the same whoever made them, so two threads that make them at once keep either; their bounds per patch
    // are kept in a concurrent table. Nothing is kept inside a working overlay, nor for a shape that isn't frozen
    private enum Asked
    {
        Curve,
        Surface,
        AnySurface,
        OffsetBasis,
    }

    private sealed record Made(Patches? Patches, Kind Kind, Axis3D Axis = default, Axis3D Line = default);

    private sealed class Slots
    {
        public readonly Made?[] Kept = new Made?[4];
    }

    private static readonly ConditionalWeakTable<TShape, Slots> KeptMade = new();

    // Null where the geometry isn't bounded from poles; a Made with no patches only for the kinds that need none
    private static Made? Kept(in Shape shape, Asked asked, Func<Made?> make)
    {
        if (shape.TShape() is not { IsFrozen: true } tShape || WorkingOverlay.Current is not null)
        {
            return make();
        }

        Slots slots = KeptMade.GetValue(tShape, static _ => new Slots());
        if (Volatile.Read(ref slots.Kept[(int)asked]) is { } kept)
        {
            return kept.Kind == Kind.None ? null : kept;
        }

        Made made = make() ?? new Made(null, Kind.None);
        Volatile.Write(ref slots.Kept[(int)asked], made);
        return made.Kind == Kind.None ? null : made;
    }

    private PoleBounds(Made made, Transform3D placing, Face face) : this(made.Patches, made.Kind, placing, face, made.Axis, made.Line)
    {
    }

    /// <summary>Bounds on a surface's derivatives' sizes over a box.</summary>
    public readonly record struct Sizes(double U, double V, double UU, double VV, double UV);

    private PoleBounds(Patches? patches, Kind kind, Transform3D placing, Face face, Axis3D axis = default, Axis3D line = default)
    {
        (_patches, _kind, _placing, _faceShape, _axis, _line) = (patches, kind, placing, face, axis, line);
        _scale = Math.Abs(placing.ScaleFactor);
    }

    /// <summary>
    /// Kerf (decision 2719): bounds for an edge's curve over its parameters, placed as the edge is: U and UU its speed's
    /// and its acceleration's, the others nothing; null where the curve isn't a B-spline or a Bézier. A periodic B-spline
    /// is bounded as its copy made non-periodic, which is the same curve over a period: the edge's own (decision 3570).
    /// </summary>
    public static PoleBounds? OfCurve(in Edge edge)
    {
        try
        {
            Curve3D? curve = Tool.Curve(edge, out Placement location, out double first, out double last);
            if (curve is null)
            {
                return null;
            }

            return Kept(edge, Asked.Curve, () => Patches.Of(Unperiodic(Over(Plain(curve), first, last), true)) is { } c ? new Made(c, Kind.Surface) : null)
                is { } made ? new PoleBounds(made, location.Transform, default) : null;
        }
        catch (Exception e) when (Foundation.Refusal.IsFailure(e))
        {
            return null;
        }
    }

    /// <summary>
    /// Kerf (decision 2719): as <see cref="Of(in Face)"/>, with a periodic B-spline surface bounded as its copy made
    /// non-periodic (the same surface over a period), for the distance's search; the mesher keeps <see cref="Of(in Face)"/>.
    /// </summary>
    public static PoleBounds? OfAny(in Face face)
    {
        try
        {
            Surface? surface = Tool.Surface(face, out Placement location);
            return Kept(face, Asked.AnySurface, () =>
            {
                Surface? basis = surface is TrimmedSurface trimmed ? trimmed.BasisSurface : surface;
                if (basis is BSplineSurface spline && (spline.IsUPeriodic || spline.IsVPeriodic))
                {
                    // Made non-periodic and cut to a period, which clamps its knots
                    spline.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
                    BSplineSurface flat = spline.IsUPeriodic ? spline.WithUNonPeriodic() : spline;
                    flat = flat.IsVPeriodic ? flat.WithVNonPeriodic() : flat;
                    basis = flat.Segmented(u1, u2, v1, v2);
                }

                return From(basis, unperiodic: true);
            }) is { } made ? new PoleBounds(made, location.Transform, face) : null;
        }
        catch (Exception e) when (Foundation.Refusal.IsFailure(e))
        {
            return null;
        }
    }

    /// <summary>The bounds for the face's surface, or null where its kind isn't bounded from poles.</summary>
    public static PoleBounds? Of(in Face face)
    {
        try
        {
            Surface? surface = Tool.Surface(face, out Placement location);
            // The mesher's surface is placed: a location's scale scales every derivative
            return Kept(face, Asked.Surface, () => From(surface is TrimmedSurface trimmed ? trimmed.BasisSurface : surface))
                is { } made ? new PoleBounds(made, location.Transform, face) : null;
        }
        catch (Exception e) when (Foundation.Refusal.IsFailure(e))
        {
            return null;
        }
    }

    /// <summary>
    /// Kerf (decision 2735): for a face on an offset surface, the bounds for the surface it is offset from (placed as the
    /// face is), that surface and the offset; null where the face isn't on one or its basis isn't bounded from poles.
    /// </summary>
    public static (PoleBounds Bounds, Surface Basis, double Offset)? OfOffsetBasis(in Face face)
    {
        try
        {
            Surface? surface = Tool.Surface(face, out Placement location);
            if ((surface is TrimmedSurface trimmed ? trimmed.BasisSurface : surface) is not OffsetSurface offset)
            {
                return null;
            }

            Surface basis = offset.BasisSurface is TrimmedSurface t ? t.BasisSurface : offset.BasisSurface;
            return Kept(face, Asked.OffsetBasis, () => From(basis, unperiodic: true)) is { } made
                ? (new PoleBounds(made, location.Transform, face), basis, offset.Offset) : null;
        }
        catch (Exception e) when (Foundation.Refusal.IsFailure(e))
        {
            return null;
        }
    }

    // A periodic curve is bounded as its copy made non-periodic where unperiodic (the distance's search, decision 2719);
    // the mesher keeps periodic sweeps sampled
    private static Made? From(Surface? basis, bool unperiodic = false)
    {
        switch (basis)
        {
            case BSplineSurface spline when !spline.IsUPeriodic && !spline.IsVPeriodic:
                return Patches.Of(spline) is { } t ? new Made(t, Kind.Surface) : null;
            case BezierSurface bezier:
                return Patches.Of(bezier) is { } b ? new Made(b, Kind.Surface) : null;
            case ExtrusionSurface extrusion:
                return Plain(extrusion.BasisCurve) is LineCurve3D ? new Made(null, Kind.Flat)
                    : Patches.Of(Unperiodic(extrusion.BasisCurve, unperiodic)) is { } c ? new Made(c, Kind.Extrusion) : null;
            case RevolutionSurface revolution:
                return Plain(revolution.BasisCurve) is LineCurve3D line
                    ? new Made(null, Kind.LineRevolution, revolution.Axis, line.Axis)
                    : Patches.Of(Unperiodic(revolution.BasisCurve, unperiodic)) is { } r ? new Made(r, Kind.Revolution, revolution.Axis) : null;
            default:
                return null;
        }
    }

    // Kerf (decision 3570): a periodic B-spline whose range [first, last] leaves its own period, as its copy that starts at
    // first: its poles then bound the whole range. Outside them there was no bound (or the end patches carried on)
    private static Curve3D Over(Curve3D curve, double first, double last)
    {
        const double tol = 1e-9;
        return curve is BSplineCurve3D { IsPeriodic: true } spline && double.IsFinite(first) && !Foundation.Precision.IsInfinite(first)
            && (first < spline.FirstParameter - tol || last > spline.LastParameter + tol)
            ? spline.WithOrigin(first, tol) : curve;
    }

    // Made non-periodic, a period's knots aren't clamped at its ends: it is cut to the period, which clamps them
    private static Curve3D Unperiodic(Curve3D curve, bool unperiodic) =>
        unperiodic && Plain(curve) is BSplineCurve3D { IsPeriodic: true } periodic
            ? periodic.WithNonPeriodic().Segmented(periodic.FirstParameter, periodic.LastParameter) : curve;

    private static Curve3D Plain(Curve3D curve) => curve is TrimmedCurve3D trimmed ? trimmed.BasisCurve : curve;

    /// <summary>
    /// The parameters of the poles' knots. Outside them a B-spline is its end span's polynomial carried on, which its poles
    /// don't bound; the first and last patches are carried on with it there (decision 2683), so a box past these is
    /// bounded too. A direction the bounds don't depend on is unbounded.
    /// </summary>
    public (double ULo, double UHi, double VLo, double VHi) Domain => _kind switch
    {
        Kind.Surface => (_patches!.ULo, _patches.UHi, _patches.VLo, _patches.VHi),
        Kind.Extrusion => (_patches!.ULo, _patches.UHi, double.NegativeInfinity, double.PositiveInfinity),
        Kind.Revolution => (double.NegativeInfinity, double.PositiveInfinity, _patches!.ULo, _patches.UHi),
        _ => (double.NegativeInfinity, double.PositiveInfinity, double.NegativeInfinity, double.PositiveInfinity),
    };

    /// <summary>
    /// Kerf (decision 3454): where the surface (or the curve) is only continuous, in its own parameters; null where it's
    /// nowhere so. The second derivatives' bounds don't hold across one.
    /// </summary>
    public Creases? Creases => _kind switch
    {
        Kind.Surface => _patches!.Creases,
        Kind.Extrusion => _patches!.CreasesAlong,
        Kind.Revolution => _patches!.CreasesAcross,
        _ => null,
    };

    // The searches' closeness: a point's nearest is proved to within this share of its distance
    private const double Close = 1e-4;

    // The most boxes one search divides the surface into
    private const int Budget = 6000;

    /// <summary>
    /// A bound below the point's distance from the whole surface, by branch and bound over its parameters: each box's
    /// least distance is at least its middle's less the first derivatives' bounds times its half-widths, and at least its
    /// middle's offset along the normal there less the second derivatives' (the surface's leaving its tangent plane), and
    /// a box that can't be nearer than the nearest found yet is set aside. <paramref name="upper"/> is the distance to a
    /// point of the surface already found (a foot). The bound is within <see cref="Close"/> of the distance where the search
    /// settles within its budget, and less where it doesn't.
    /// </summary>
    public double Nearest(Topology.Adaptors.FaceSurfaceAdaptor surface, in Point3D point, double upper)
    {
        try
        {
            if (Extent(surface, point, upper) is not var (u0, u1, v0, v1))
            {
                return 0.0;
            }

            var boxes = new PriorityQueue<(double U0, double U1, double V0, double V1), double>();
            boxes.Enqueue((u0, u1, v0, v1), 0.0);
            double best = upper, unsettled = double.PositiveInfinity;
            for (int count = 0; boxes.TryDequeue(out var box, out double below); count++)
            {
                if (below >= best * (1 - Close))
                {
                    // Every box left is at least as far: the search is done
                    break;
                }

                if (count >= Budget)
                {
                    unsettled = Math.Min(unsettled, below);
                    break;
                }

                double cu = 0.5 * (box.U0 + box.U1), cv = 0.5 * (box.V0 + box.V1), hu = 0.5 * (box.U1 - box.U0), hv = 0.5 * (box.V1 - box.V0);
                surface.D1(cu, cv, out Point3D at, out Vector3D su, out Vector3D sv);
                var r = new Vector3D(at, point);
                double distance = r.Magnitude;
                best = Math.Min(best, distance);
                Sizes sizes = Over(box.U0, box.U1, box.V0, box.V1);
                double lower = distance - (sizes.U * hu + sizes.V * hv);
                Vector3D normal = su.Cross(sv);
                double size = normal.Magnitude;
                if (size > 1e-300)
                {
                    double bend = 0.5 * (sizes.UU * hu * hu + 2 * sizes.UV * hu * hv + sizes.VV * hv * hv);
                    lower = Math.Max(lower, Math.Abs(r.Dot(normal)) / size - bend);
                }

                if (!double.IsFinite(lower))
                {
                    return 0.0;
                }

                lower = Math.Max(below, lower);
                if (lower >= best * (1 - Close))
                {
                    continue;
                }

                // Divided across its longer side, as the surface measures it
                if (sizes.U * hu >= sizes.V * hv)
                {
                    boxes.Enqueue((box.U0, cu, box.V0, box.V1), lower);
                    boxes.Enqueue((cu, box.U1, box.V0, box.V1), lower);
                }
                else
                {
                    boxes.Enqueue((box.U0, box.U1, box.V0, cv), lower);
                    boxes.Enqueue((box.U0, box.U1, cv, box.V1), lower);
                }
            }

            return Math.Max(0.0, Math.Min(best * (1 - Close), unsettled));
        }
        catch (Exception e) when (Foundation.Refusal.IsFailure(e))
        {
            return 0.0;
        }
    }

    // The parameters searched for the point's nearest: its knots, all the way round a revolution, and where the surface
    // runs on without them (an extrusion's direction, a line's) as far as a point could be nearer than upper
    private (double U0, double U1, double V0, double V1)? Extent(Topology.Adaptors.FaceSurfaceAdaptor surface, in Point3D point, double upper)
    {
        var box = FaceBox;
        double mu = 0.5 * (box.ULo + box.UHi), mv = 0.5 * (box.VLo + box.VHi);
        switch (_kind)
        {
            case Kind.Surface:
                return Domain;
            case Kind.Revolution:
                return (0.0, 2 * Math.PI, _patches!.ULo, _patches.UHi);
            case Kind.Extrusion:
            {
                // S(u, v) = C(u) + v b placed: a point's offset along b from C(u), which is within the poles', bounds v
                surface.D1(_patches!.ULo, 0.0, out _, out _, out Vector3D b);
                double length = b.Magnitude;
                var along = b / length;
                double lo = double.PositiveInfinity, hi = double.NegativeInfinity;
                foreach (Point3D pole in _patches.Poles)
                {
                    double x = new Vector3D(pole.Transformed(_placing).XYZ()).Dot(along);
                    (lo, hi) = (Math.Min(lo, x), Math.Max(hi, x));
                }

                double at = new Vector3D(point.XYZ()).Dot(along);
                return (_patches.ULo, _patches.UHi, (at - hi - upper) / length, (at - lo + upper) / length);
            }
            case Kind.LineRevolution:
            {
                // Turning keeps a point's distance from the axis's point, and the line runs at the placing's scale: a point
                // of the line further along than the distance across can't be nearer
                Point3D centre = _axis.Origin.Transformed(_placing);
                double reach = point.DistanceTo(centre) + surface.Value(0.0, mv).DistanceTo(centre) + upper;
                return (0.0, 2 * Math.PI, mv - reach / _scale, mv + reach / _scale);
            }
            default:
            {
                // A plane of two lines: its parameters stretch it by at least the root of its least eigenvalue
                surface.D1(mu, mv, out Point3D at, out Vector3D a, out Vector3D b);
                double aa = a.Dot(a), ab = a.Dot(b), bb = b.Dot(b);
                double least = 0.5 * (aa + bb) - Math.Sqrt(0.25 * (aa - bb) * (aa - bb) + ab * ab);
                if (!(least > 1e-24))
                {
                    return null;
                }

                double reach = (point.DistanceTo(at) + upper) / Math.Sqrt(least);
                return (mu - reach, mu + reach, mv - reach, mv + reach);
            }
        }
    }

    /// <summary>
    /// Kerf (decision 2735): as <see cref="Over(double, double, double, double, bool)"/>, with a box holding the surface over
    /// [u0, u1] × [v0, v1], placed as the face is: its poles cut to the box hold it (a B-spline's or a Bézier's points are
    /// weighted means of its poles, the weights positive). For a revolution the box holds its curve over [v0, v1]; null
    /// where the kind has no poles to cut (a line's sweep) or is an extrusion.
    /// </summary>
    public Sizes Over(double u0, double u1, double v0, double v1, out (Point3D Min, Point3D Max)? hull)
    {
        var box = _kind is Kind.Surface or Kind.Revolution ? new Hull() : null;
        Sizes sizes = Over(u0, u1, v0, v1, false, box);
        hull = box is { Empty: false } ? box.Placed(_placing) : null;
        return sizes;
    }

    /// <summary>
    /// Kerf (decision 2719): as <see cref="Over(double, double, double, double, bool)"/>, with the poles cut to the box,
    /// placed as the face is, whose convex hull holds the surface there; empty where the kind isn't a B-spline's or a
    /// Bézier's own surface (or curve).
    /// </summary>
    public Sizes Over(double u0, double u1, double v0, double v1, List<Point3D> poles)
    {
        poles.Clear();
        if (_kind != Kind.Surface)
        {
            return Over(u0, u1, v0, v1, false, null);
        }

        var box = new Hull { Points = poles };
        Sizes sizes = Over(u0, u1, v0, v1, false, box);
        for (int i = 0; i < poles.Count; i++)
        {
            poles[i] = poles[i].Transformed(_placing);
        }

        return sizes;
    }

    /// <summary>The bounds on the derivatives' sizes over [u0, u1] × [v0, v1], which is within <see cref="Domain"/>.</summary>
    public Sizes Over(double u0, double u1, double v0, double v1, bool whole = false) => Over(u0, u1, v0, v1, whole, null);

    // The least box of the cut poles, as they are found
    private sealed class Hull
    {
        private double _x0 = double.PositiveInfinity, _y0 = double.PositiveInfinity, _z0 = double.PositiveInfinity;
        private double _x1 = double.NegativeInfinity, _y1 = double.NegativeInfinity, _z1 = double.NegativeInfinity;

        // The poles themselves, where they are wanted
        public List<Point3D>? Points;

        public bool Empty => !(_x0 <= _x1);

        public void Add(in Point3D p)
        {
            Points?.Add(p);
            (_x0, _y0, _z0) = (Math.Min(_x0, p.X), Math.Min(_y0, p.Y), Math.Min(_z0, p.Z));
            (_x1, _y1, _z1) = (Math.Max(_x1, p.X), Math.Max(_y1, p.Y), Math.Max(_z1, p.Z));
        }

        // The box of the placed corners, which holds the placed poles
        public (Point3D Min, Point3D Max) Placed(Transform3D placing)
        {
            var placed = new Hull();
            foreach (double x in new[] { _x0, _x1 })
            {
                foreach (double y in new[] { _y0, _y1 })
                {
                    foreach (double z in new[] { _z0, _z1 })
                    {
                        placed.Add(new Point3D(x, y, z).Transformed(placing));
                    }
                }
            }

            return (new Point3D(placed._x0, placed._y0, placed._z0), new Point3D(placed._x1, placed._y1, placed._z1));
        }
    }

    private Sizes Over(double u0, double u1, double v0, double v1, bool whole, Hull? hull)
    {
        switch (_kind)
        {
            case Kind.Flat:
                return new Sizes(_scale, _scale, 0, 0, 0);
            case Kind.LineRevolution:
            {
                // The line's points at the box's ends, the further from the axis; its speed is 1
                double rho = Math.Max(FromAxis(_line.Origin.Translated(new Vector3D(_line.Direction) * v0)),
                                      FromAxis(_line.Origin.Translated(new Vector3D(_line.Direction) * v1)));
                // Turning, S_uv is the axis crossed with the line's direction: nothing for a line along the axis, a cylinder
                double across = new Vector3D(_axis.Direction).Cross(new Vector3D(_line.Direction)).Magnitude;
                return new Sizes(_scale * rho, _scale, _scale * rho, 0, _scale * across);
            }
            case Kind.Revolution:
            {
                Sizes c = _patches!.Over(v0, v1, 0, 1, out double rho, _axis, whole, hull);
                return new Sizes(_scale * rho, _scale * c.U, _scale * rho, _scale * c.UU, _scale * c.UV);
            }
            case Kind.Extrusion:
            {
                Sizes c = _patches!.Over(u0, u1, 0, 1, out _, null, whole);
                return new Sizes(_scale * c.U, _scale, _scale * c.UU, 0, 0);
            }
            default:
            {
                Sizes s = _patches!.Over(u0, u1, v0, v1, out _, null, whole, hull);
                return new Sizes(_scale * s.U, _scale * s.V, _scale * s.UU, _scale * s.VV, _scale * s.UV);
            }
        }
    }

    // The face's own parameters' box, worked out only where a search needs it
    private (double ULo, double UHi, double VLo, double VHi) FaceBox
    {
        get
        {
            if (_faceBounds is null)
            {
                BrepTools.UVBounds(_faceShape, out double u0, out double u1, out double v0, out double v1);
                _faceBounds = (u0, u1, v0, v1);
            }

            return _faceBounds.Value;
        }
    }

    private double FromAxis(Point3D p) => FromAxis(_axis, p);

    private static double FromAxis(in Axis3D axis, in Point3D p)
    {
        var r = new Vector3D(axis.Origin, p);
        double h = r.Dot(new Vector3D(axis.Direction));
        return Math.Sqrt(Math.Max(0, r.Dot(r) - h * h));
    }

    // A surface (or a curve: one patch wide in v, of degree 0) as its Bézier patches, each pole homogeneous (w x, w y, w z, w)
    private sealed class Patches
    {
        private readonly double[,,] _net;
        private readonly double[] _u, _v;
        private readonly int _p, _q;

        // Each whole patch's bounds, once worked out
        // (concurrent: a frozen shape's patches are kept and shared across threads, decision 3173; a patch's bounds are the
        // same whoever works them out)
        private readonly ConcurrentDictionary<(int, int), (Sizes Sizes, double Rho)> _whole = new();

        /// <summary>Its creases; those of a curve extruded, along U; and of a curve turned, along V. Null where it has none.</summary>
        public readonly Creases? Creases, CreasesAlong, CreasesAcross;

        private Patches(double[,,] net, double[] u, double[] v, int p, int q, bool[]? fullU = null, bool[]? fullV = null)
        {
            (_net, _u, _v, _p, _q) = (net, u, v, p, q);
            double[] cu = [.. Enumerable.Range(1, Math.Max(0, u.Length - 2)).Where(i => fullU?[i] == true && IsCrease(i, alongU: true)).Select(i => u[i])];
            double[] cv = [.. Enumerable.Range(1, Math.Max(0, v.Length - 2)).Where(i => fullV?[i] == true && IsCrease(i, alongU: false)).Select(i => v[i])];
            double lu = u[^1] - u[0], lv = v[^1] - v[0];
            Creases = cu.Length + cv.Length > 0 ? new Creases(cu, cv, lu, lv) : null;
            (CreasesAlong, CreasesAcross) = cu.Length > 0 ? (new Creases(cu, [], lu, lv), new Creases([], cu, lv, lu)) : (null, null);
        }

        // Whether the derivative across the i-th break jumps anywhere along it. On either side it is (A' - w' S) / w, with the
        // same S and w, so its jump is (dA' - dw' S) / w, and times w^2 the polynomial dA' w - dw' A, no larger than its
        // Bernstein coefficients. A jump under 1e-9 of the derivatives there, or that rounding makes, is none (a circle's
        // quarters joined at a knot as deep as its degree): over a span it moves no point by more than 1e-9 of the span
        private bool IsCrease(int i, bool alongU)
        {
            int p = alongU ? _p : _q, q = alongU ? _q : _p, at = i * p;
            double[] knots = alongU ? _u : _v;
            double before = knots[i] - knots[i - 1], after = knots[i + 1] - knots[i];
            for (int patch = 0; patch < (alongU ? _v : _u).Length - 1; patch++)
            {
                double Net(int k, int j, int c) => alongU ? _net[k, patch * q + j, c] : _net[patch * q + j, k, c];
                double cx = Net(at, 0, 0) / Net(at, 0, 3), cy = Net(at, 0, 1) / Net(at, 0, 3), cz = Net(at, 0, 2) / Net(at, 0, 3);
                var a = new Vector3D[q + 1];
                var da = new Vector3D[q + 1];
                var w = new double[q + 1];
                var dw = new double[q + 1];
                double speed = 0, least = double.PositiveInfinity, most = 0;
                for (int j = 0; j <= q; j++)
                {
                    // About a pole of the break, so that a surface far from the origin rounds no worse than its size
                    Vector3D Pole(int k) => new(Net(k, j, 0) - Net(k, j, 3) * cx, Net(k, j, 1) - Net(k, j, 3) * cy, Net(k, j, 2) - Net(k, j, 3) * cz);
                    (a[j], w[j]) = (Pole(at), Net(at, j, 3));
                    Vector3D left = (a[j] - Pole(at - 1)) * (p / before), right = (Pole(at + 1) - a[j]) * (p / after);
                    double wl = (w[j] - Net(at - 1, j, 3)) * p / before, wr = (Net(at + 1, j, 3) - w[j]) * p / after;
                    (da[j], dw[j]) = (right - left, wr - wl);
                    least = Math.Min(least, w[j]);
                    most = Math.Max(most, w[j]);
                    speed = Math.Max(speed, Math.Max(left.Magnitude + Math.Abs(wl) / w[j] * a[j].Magnitude, right.Magnitude + Math.Abs(wr) / w[j] * a[j].Magnitude));
                }

                double rounding = 1e-14 * p * most * (Math.Abs(cx) + Math.Abs(cy) + Math.Abs(cz)) / Math.Min(before, after);
                double jump = 0;
                for (int k = 0; k <= 2 * q; k++)
                {
                    Vector3D sum = default;
                    for (int j = Math.Max(0, k - q); j <= Math.Min(q, k); j++)
                    {
                        sum += (da[j] * w[k - j] - a[k - j] * dw[j]) * (Choose(q, j) * Choose(q, k - j) / Choose(2 * q, k));
                    }

                    jump = Math.Max(jump, sum.Magnitude);
                }

                if (jump > least * (1e-9 * speed + rounding))
                {
                    return true;
                }
            }

            return false;

            static double Choose(int n, int k)
            {
                double c = 1;
                for (int j = 1; j <= k; j++)
                {
                    c *= (double)(n - k + j) / j;
                }

                return c;
            }
        }

        public double ULo => _u[0];

        // The poles, Cartesian
        public IEnumerable<Point3D> Poles
        {
            get
            {
                for (int i = 0; i < _net.GetLength(0); i++)
                {
                    for (int j = 0; j < _net.GetLength(1); j++)
                    {
                        yield return new Point3D(_net[i, j, 0] / _net[i, j, 3], _net[i, j, 1] / _net[i, j, 3], _net[i, j, 2] / _net[i, j, 3]);
                    }
                }
            }
        }

        public double UHi => _u[^1];

        public double VLo => _v[0];

        public double VHi => _v[^1];

        public static Patches? Of(BSplineSurface s)
        {
            bool rational = s.IsURational || s.IsVRational;
            var net = new double[s.UControlPointCount, s.VControlPointCount, 4];
            for (int i = 0; i < s.UControlPointCount; i++)
            {
                for (int j = 0; j < s.VControlPointCount; j++)
                {
                    Set(net, i, j, s.Pole(i + 1, j + 1), rational ? s.Weight(i + 1, j + 1) : 1.0);
                }
            }

            return Extract(net, Flat(s.UKnotCount, s.UKnot, s.UMultiplicity), Flat(s.VKnotCount, s.VKnot, s.VMultiplicity), s.UDegree, s.VDegree);
        }

        public static Patches? Of(BezierSurface s)
        {
            bool rational = s.IsURational || s.IsVRational;
            var net = new double[s.UDegree + 1, s.VDegree + 1, 4];
            for (int i = 0; i <= s.UDegree; i++)
            {
                for (int j = 0; j <= s.VDegree; j++)
                {
                    Set(net, i, j, s.Pole(i + 1, j + 1), rational ? s.Weight(i + 1, j + 1) : 1.0);
                }
            }

            return Positive(net) ? new Patches(net, [0, 1], [0, 1], s.UDegree, s.VDegree) : null;
        }

        // A curve, one patch wide in v; null for a curve of another kind, or periodic
        public static Patches? Of(Curve3D curve)
        {
            switch (Plain(curve))
            {
                case BezierCurve3D bezier:
                {
                    var net = new double[bezier.ControlPointCount, 1, 4];
                    for (int i = 0; i < bezier.ControlPointCount; i++)
                    {
                        Set(net, i, 0, bezier.Pole(i + 1), bezier.IsRational ? bezier.Weight(i + 1) : 1.0);
                    }

                    return Positive(net) ? new Patches(net, [0, 1], [0, 1], bezier.Degree, 0) : null;
                }
                case BSplineCurve3D spline when !spline.IsPeriodic:
                {
                    var net = new double[spline.ControlPointCount, 1, 4];
                    for (int i = 0; i < spline.ControlPointCount; i++)
                    {
                        Set(net, i, 0, spline.Pole(i + 1), spline.IsRational ? spline.Weight(i + 1) : 1.0);
                    }

                    return Extract(net, Flat(spline.KnotCount, spline.Knot, spline.Multiplicity), [0, 1], spline.Degree, 0);
                }
                default:
                    return null;
            }
        }

        private static void Set(double[,,] net, int i, int j, in Point3D p, double w)
        {
            (net[i, j, 0], net[i, j, 1], net[i, j, 2], net[i, j, 3]) = (w * p.X, w * p.Y, w * p.Z, w);
        }

        private static bool Positive(double[,,] net)
        {
            for (int i = 0; i < net.GetLength(0); i++)
            {
                for (int j = 0; j < net.GetLength(1); j++)
                {
                    if (!(net[i, j, 3] > 0) || !double.IsFinite(net[i, j, 3] + net[i, j, 0] + net[i, j, 1] + net[i, j, 2]))
                    {
                        return false;
                    }
                }
            }

            return true;
        }

        private static double[] Flat(int count, Func<int, double> knot, Func<int, int> multiplicity)
        {
            var flat = new List<double>();
            for (int i = 1; i <= count; i++)
            {
                for (int m = 0; m < multiplicity(i); m++)
                {
                    flat.Add(knot(i));
                }
            }

            return [.. flat];
        }

        // The B-spline net cut into Bézier patches: each inner knot inserted (Boehm) until it's p deep in u, then q in v.
        // Null where the knots aren't clamped at the ends (p + 1 deep), as a B-spline's must be for its first and last poles
        // to start a patch
        private static Patches? Extract(double[,,] net, double[] tu, double[] tv, int p, int q)
        {
            int n = net.GetLength(0), m = net.GetLength(1);
            if (tu.Length != n + p + 1 || tv.Length != m + q + 1 || !Positive(net) || !Clamped(tu, p) || !Clamped(tv, q))
            {
                return null;
            }

            // In u: each column of the net as a sequence of poles
            if (Refine(net, tu, p, alongU: true) is not var (byU, u, fullU) || Refine(byU, tv, q, alongU: false) is not var (both, v, fullV))
            {
                return null;
            }

            return new Patches(both, u, v, p, q, fullU, fullV);
        }

        private static bool Clamped(double[] t, int degree)
        {
            for (int k = 1; k <= degree; k++)
            {
                if (t[k] != t[0] || t[^(k + 1)] != t[^1])
                {
                    return false;
                }
            }

            return t[^1] > t[0];
        }

        // Knots inserted along one direction until every inner knot is degree deep; the distinct knots returned, with whether each was so already. Null where
        // an inner knot is deeper than the degree, a break in the surface its patches wouldn't follow
        private static (double[,,] Net, double[] Breaks, bool[] Full)? Refine(double[,,] net, double[] t, int degree, bool alongU)
        {
            var knots = new List<double>(t);
            var breaks = new List<double> { t[0] };
            for (int k = degree + 1; k < t.Length - degree - 1; k++)
            {
                if (t[k] != breaks[^1])
                {
                    breaks.Add(t[k]);
                }
            }

            breaks.Add(t[^1]);
            // The breaks as deep as the degree already: only there can the derivative jump
            var full = new bool[breaks.Count];
            for (int b = 1; b < breaks.Count - 1; b++)
            {
                int depth = knots.Count(x => x == breaks[b]);
                if (depth > degree)
                {
                    return null;
                }

                full[b] = depth == degree;
                for (; depth < degree; depth++)
                {
                    net = Insert(net, knots, degree, breaks[b], alongU);
                }
            }

            return (net, [.. breaks], full);
        }

        // One knot inserted at x: the poles of the span it falls in blended (Boehm's algorithm)
        private static double[,,] Insert(double[,,] net, List<double> t, int p, double x, bool alongU)
        {
            int n = alongU ? net.GetLength(0) : net.GetLength(1), other = alongU ? net.GetLength(1) : net.GetLength(0);
            int k = p;
            while (k + 1 < n && t[k + 1] <= x)
            {
                k++;
            }

            var result = alongU ? new double[n + 1, other, 4] : new double[other, n + 1, 4];
            for (int o = 0; o < other; o++)
            {
                for (int i = 0; i <= n; i++)
                {
                    double alpha = i <= k - p ? 1.0 : i > k ? 0.0 : (x - t[i]) / (t[i + p] - t[i]);
                    for (int c = 0; c < 4; c++)
                    {
                        double here = i < n ? At(net, i, o, c, alongU) : 0.0, before = i > 0 ? At(net, i - 1, o, c, alongU) : 0.0;
                        double value = alpha * here + (1 - alpha) * before;
                        if (alongU)
                        {
                            result[i, o, c] = value;
                        }
                        else
                        {
                            result[o, i, c] = value;
                        }
                    }
                }
            }

            t.Insert(k + 1, x);
            return result;
        }

        private static double At(double[,,] net, int i, int o, int c, bool alongU) => alongU ? net[i, o, c] : net[o, i, c];

        // The bounds over the box, from each patch it meets cut down to its part of the box; in rho the furthest of those
        // patches' poles from an axis, if given
        // (or, where whole, each patch's bounds over all of it, kept: looser, and far cheaper)
        public Sizes Over(double u0, double u1, double v0, double v1, out double rho, Axis3D? about, bool whole = false,
                          Hull? hull = null)
        {
            Sizes most = default;
            rho = 0;
            for (int a = 0; a + 1 < _u.Length; a++)
            {
                if (!Meets(_u, a, u0, u1))
                {
                    continue;
                }

                for (int b = 0; b + 1 < _v.Length; b++)
                {
                    if (!Meets(_v, b, v0, v1))
                    {
                        continue;
                    }

                    double r;
                    Sizes s;
                    // A first or last patch carried on past the knots isn't its own span's: bounded over the box, never kept
                    bool past = (a == 0 && u0 < _u[0]) || (a + 2 == _u.Length && u1 > _u[^1])
                                || (b == 0 && v0 < _v[0]) || (b + 2 == _v.Length && v1 > _v[^1]);
                    if (whole && hull is null && !past)
                    {
                        if (!_whole.TryGetValue((a, b), out var kept))
                        {
                            kept.Sizes = Patch(a, b, _u[a], _u[a + 1], _v[b], _v[b + 1], out kept.Rho, about);
                            _whole.TryAdd((a, b), kept);
                        }

                        (s, r) = kept;
                    }
                    else
                    {
                        // The first and last patches carried on past the knots, as the spline is (decision 2683)
                        s = Patch(a, b, a == 0 ? u0 : Math.Max(u0, _u[a]), a + 2 == _u.Length ? u1 : Math.Min(u1, _u[a + 1]),
                                  b == 0 ? v0 : Math.Max(v0, _v[b]), b + 2 == _v.Length ? v1 : Math.Min(v1, _v[b + 1]), out r, about, hull);
                    }

                    rho = Math.Max(rho, r);
                    most = new Sizes(Math.Max(most.U, s.U), Math.Max(most.V, s.V), Math.Max(most.UU, s.UU), Math.Max(most.VV, s.VV), Math.Max(most.UV, s.UV));
                }
            }

            return most;
        }

        // Whether patch a's span meets [lo, hi] over a length, or for a point, holds it (the first that does); the first
        // and last patches reach on past the ends, where a box's own parameters may lie by a confusion
        private static bool Meets(double[] breaks, int a, double lo, double hi)
        {
            double start = a == 0 ? double.NegativeInfinity : breaks[a], end = a + 2 == breaks.Length ? double.PositiveInfinity : breaks[a + 1];
            return hi > lo ? end > lo && start < hi : start <= lo && lo < end || (lo == end && a + 2 == breaks.Length);
        }

        [ThreadStatic]
        private static double[,,]? t_patch;

        // Patch (a, b) cut to [u0, u1] × [v0, v1], and its bounds
        private Sizes Patch(int a, int b, double u0, double u1, double v0, double v1, out double rho, Axis3D? about,
                            Hull? hull = null)
        {
            int p = _p, q = _q;
            // A patch's poles, cut in a buffer kept for the thread: a new one for each box was most of what bounding cost
            // the distance's searches in memory. Nothing here calls back into Patch while it is in use
            double[,,] h = t_patch is { } kept && kept.GetLength(0) == p + 1 && kept.GetLength(1) == q + 1 ? kept : t_patch = new double[p + 1, q + 1, 4];
            for (int i = 0; i <= p; i++)
            {
                for (int j = 0; j <= q; j++)
                {
                    for (int c = 0; c < 4; c++)
                    {
                        h[i, j, c] = _net[a * p + i, b * q + j, c];
                    }
                }
            }

            double du = _u[a + 1] - _u[a], dv = _v[b + 1] - _v[b];
            Cut(h, (u0 - _u[a]) / du, (u1 - _u[a]) / du, alongU: true);
            Cut(h, (v0 - _v[b]) / dv, (v1 - _v[b]) / dv, alongU: false);
            // The box's lengths in the parameters: a derivative's poles are scaled by them
            double lu = u1 - u0, lv = v1 - v0;

            // The centre, the furthest pole from it, the least weight
            double cx = 0, cy = 0, cz = 0, least = double.PositiveInfinity;
            for (int i = 0; i <= p; i++)
            {
                for (int j = 0; j <= q; j++)
                {
                    (cx, cy, cz) = (cx + h[i, j, 0] / h[i, j, 3], cy + h[i, j, 1] / h[i, j, 3], cz + h[i, j, 2] / h[i, j, 3]);
                    least = Math.Min(least, h[i, j, 3]);
                }
            }

            if (!(least > 0) || !double.IsFinite(cx + cy + cz))
            {
                // A patch carried on past the knots through a zero of its weight: nothing finite bounds it
                hull?.Add(new Point3D(double.NegativeInfinity, double.NegativeInfinity, double.NegativeInfinity));
                hull?.Add(new Point3D(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity));
                rho = double.PositiveInfinity;
                return new Sizes(double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity, double.PositiveInfinity);
            }

            int count = (p + 1) * (q + 1);
            (cx, cy, cz) = (cx / count, cy / count, cz / count);
            double reach = 0, reachAcross = 0;
            rho = 0;
            for (int i = 0; i <= p; i++)
            {
                for (int j = 0; j <= q; j++)
                {
                    var pole = new Point3D(h[i, j, 0] / h[i, j, 3], h[i, j, 1] / h[i, j, 3], h[i, j, 2] / h[i, j, 3]);
                    hull?.Add(pole);
                    reach = Math.Max(reach, pole.DistanceTo(new Point3D(cx, cy, cz)));
                    if (about is { } axis)
                    {
                        rho = Math.Max(rho, FromAxis(axis, pole));
                        reachAcross = Math.Max(reachAcross, FromAxis(new Axis3D(new Point3D(cx, cy, cz), axis.Direction), pole));
                    }

                    // About the centre: A = w (P − c)
                    (h[i, j, 0], h[i, j, 1], h[i, j, 2]) = (h[i, j, 0] - h[i, j, 3] * cx, h[i, j, 1] - h[i, j, 3] * cy, h[i, j, 2] - h[i, j, 3] * cz);
                }
            }

            // A Bézier's derivatives' poles: p ΔH / l, p (p − 1) Δ²H / l², p q ΔΔH / (lu lv)
            // (across: a curve turned about an axis, its first derivative's part square to the axis)
            (double A, double W) across = default, u1st = default, v1st = default, uu = default, vv = default, uv = default;
            Span<double> d = stackalloc double[4];
            for (int i = 0; i <= p; i++)
            {
                for (int j = 0; j <= q; j++)
                {
                    if (i < p && lu > 0)
                    {
                        for (int c = 0; c < 4; c++)
                        {
                            d[c] = p * (h[i + 1, j, c] - h[i, j, c]) / lu;
                        }

                        u1st = Larger(u1st, d);
                        if (about is { } axis)
                        {
                            double along = d[0] * axis.Direction.X + d[1] * axis.Direction.Y + d[2] * axis.Direction.Z;
                            (d[0], d[1], d[2]) = (d[0] - along * axis.Direction.X, d[1] - along * axis.Direction.Y, d[2] - along * axis.Direction.Z);
                            across = Larger(across, d);
                        }
                    }

                    if (j < q && lv > 0)
                    {
                        for (int c = 0; c < 4; c++)
                        {
                            d[c] = q * (h[i, j + 1, c] - h[i, j, c]) / lv;
                        }

                        v1st = Larger(v1st, d);
                    }

                    if (i + 1 < p && lu > 0)
                    {
                        for (int c = 0; c < 4; c++)
                        {
                            d[c] = p * (p - 1) * (h[i + 2, j, c] - 2 * h[i + 1, j, c] + h[i, j, c]) / (lu * lu);
                        }

                        uu = Larger(uu, d);
                    }

                    if (j + 1 < q && lv > 0)
                    {
                        for (int c = 0; c < 4; c++)
                        {
                            d[c] = q * (q - 1) * (h[i, j + 2, c] - 2 * h[i, j + 1, c] + h[i, j, c]) / (lv * lv);
                        }

                        vv = Larger(vv, d);
                    }

                    if (i < p && j < q && lu > 0 && lv > 0)
                    {
                        for (int c = 0; c < 4; c++)
                        {
                            d[c] = p * q * (h[i + 1, j + 1, c] - h[i + 1, j, c] - h[i, j + 1, c] + h[i, j, c]) / (lu * lv);
                        }

                        uv = Larger(uv, d);
                    }
                }
            }

            double su = (u1st.A + u1st.W * reach) / least, sv = (v1st.A + v1st.W * reach) / least;
            double suu = (uu.A + 2 * u1st.W * su + uu.W * reach) / least;
            double svv = (vv.A + 2 * v1st.W * sv + vv.W * reach) / least;
            double suv = (uv.A + u1st.W * sv + v1st.W * su + uv.W * reach) / least;
            if (lu == 0 || lv == 0)
            {
                // A box of no length in a direction: its derivatives there are the poles' at a point, so bounded from a box
                // about it that has length; the box is widened by a little and bounded again
                return Widened(a, b, u0, u1, v0, v1, out rho, about);
            }

            // A curve has no mixed derivative; turned, the surface's is the axis crossed with its first derivative
            return new Sizes(su, sv, suu, svv, about is null ? suv : (across.A + across.W * reachAcross) / least);
        }

        // A box of no length in a direction widened to a hundredth of its patch there, within the patch
        private Sizes Widened(int a, int b, double u0, double u1, double v0, double v1, out double rho, Axis3D? about)
        {
            double eu = (_u[a + 1] - _u[a]) * 0.01, ev = (_v[b + 1] - _v[b]) * 0.01;
            if (u1 - u0 == 0)
            {
                (u0, u1) = (a == 0 ? u0 - eu : Math.Max(_u[a], u0 - eu), a + 2 == _u.Length ? u1 + eu : Math.Min(_u[a + 1], u1 + eu));
            }

            if (v1 - v0 == 0)
            {
                (v0, v1) = (b == 0 ? v0 - ev : Math.Max(_v[b], v0 - ev), b + 2 == _v.Length ? v1 + ev : Math.Min(_v[b + 1], v1 + ev));
            }

            return Patch(a, b, u0, u1, v0, v1, out rho, about);
        }

        // The net cut to [s0, s1] of its patch's [0, 1] along one direction (de Casteljau, twice); past [0, 1] for a first or
        // last patch carried on past the knots, the construction's affine combinations continuing the polynomial
        private static void Cut(double[,,] h, double s0, double s1, bool alongU)
        {
            int degree = (alongU ? h.GetLength(0) : h.GetLength(1)) - 1, other = alongU ? h.GetLength(1) : h.GetLength(0);
            if (degree == 0)
            {
                return;
            }

            Span<double> row = stackalloc double[degree + 1];
            for (int o = 0; o < other; o++)
            {
                for (int c = 0; c < 4; c++)
                {
                    for (int i = 0; i <= degree; i++)
                    {
                        row[i] = alongU ? h[i, o, c] : h[o, i, c];
                    }

                    if (s0 < 0)
                    {
                        // The right part from s0, then of that the left part up to (s1 − s0) / (1 − s0): s0 / s1 would blow the
                        // rounding up where s1 is small beside s0
                        Right(row, s0);
                        Left(row, (s1 - s0) / (1 - s0));
                    }
                    else
                    {
                        // The left part up to s1, then of that the right part from s0 / s1
                        Left(row, s1);
                        if (s1 > 0)
                        {
                            Right(row, s0 / s1);
                        }
                    }

                    for (int i = 0; i <= degree; i++)
                    {
                        if (alongU)
                        {
                            h[i, o, c] = row[i];
                        }
                        else
                        {
                            h[o, i, c] = row[i];
                        }
                    }
                }
            }
        }

        // A Bézier's poles over [0, s]: the first of each de Casteljau level
        private static void Left(Span<double> row, double s)
        {
            int n = row.Length - 1;
            Span<double> work = stackalloc double[n + 1];
            row.CopyTo(work);
            for (int level = 1; level <= n; level++)
            {
                for (int i = n; i >= level; i--)
                {
                    work[i] = (1 - s) * work[i - 1] + s * work[i];
                }

                row[level] = work[level];
            }

            row[0] = work[0];
        }

        // A Bézier's poles over [s, 1]: the last of each de Casteljau level
        private static void Right(Span<double> row, double s)
        {
            int n = row.Length - 1;
            for (int level = 1; level <= n; level++)
            {
                for (int i = 0; i <= n - level; i++)
                {
                    row[i] = (1 - s) * row[i] + s * row[i + 1];
                }
            }
        }

        // The larger vector part and weight part, of those so far and a coefficient
        private static (double A, double W) Larger((double A, double W) most, ReadOnlySpan<double> d) =>
            (Math.Max(most.A, Math.Sqrt(d[0] * d[0] + d[1] * d[1] + d[2] * d[2])), Math.Max(most.W, Math.Abs(d[3])));
    }
}
