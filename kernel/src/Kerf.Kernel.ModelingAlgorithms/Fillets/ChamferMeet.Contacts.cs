// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Extrema;
using Kerf.Engine.Fillets;
using Kerf.Engine.Fillets.Data;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

internal static partial class ChamferMeet
{
    // Points looked at in each knot span of a contact's curve, and in the whole of a contact that has no knots
    private const int ContactSpanPoints = 8;

    private const int ContactPlainPoints = 64;

    // Steps that refine each local peak of a contact's error (parabolic, so a smooth peak takes four or five)
    private const int ContactPeakSteps = 24;

    // A contact may be off its distance by this share of the distance (and the edge's tolerance): the contacts' own error is
    // then within 0.2% of the chamfer's length, so what it takes off is right to about 0.4% of itself, whatever the part's size.
    // Relative, as the chamfer's size is: an absolute allowance (OCCT's fit, 1e-4) refused right chamfers on a part 100 times
    // the size, its contacts 0.012 off a chamfer of 40, and passed a tube a hundredth the size whose contacts were 3% off its
    // chamfer of 0.003 (lane CHP's review; decision 96902, placeholder)
    internal const double ContactAllowance = 2e-3;

    /// <summary>
    /// How far ChFi3d's contacts lie from the distance asked, past what's allowed, the most on any stripe. Each stripe is held
    /// to the spec ChFi3d built it from, the first given of its edges' (a tangent chain is one contour, built from that one),
    /// its reference side the side of the stripe that spec's reference face is on: both sides of one length or two, the
    /// reference side of a distance and an angle. Each contact, its curve on the stripe's surface, is looked at on every knot
    /// span of it (and wherever it crosses a knot line of the surface) with eight points, and at the point of it whose foot is
    /// each knot of its edges' curves; each local peak of the error past a quarter of the allowance is refined (successive
    /// parabolas). Distances are to the nearest point of the stripe's own edges with its foot inside an edge (a closed edge's
    /// whole curve); points past the edges' ends (an end nearer than any foot), within twice the chamfer of an open spine's
    /// ends (ChFi3d sets its end sections from the corner's faces) and contacts on a face that isn't one of the edges' own
    /// (carried on onto a tangent face) aren't looked at. ChFi3d keeps the distance from its guide, not the edge
    /// (<c>BlendFunc_Corde</c>), so a guide off its edge moves the contact by as much (lane CHP, decision 96902, placeholder).
    /// Returns the error less what's allowed (<see cref="ContactAllowance"/> of the distance and the edge's tolerance), so
    /// positive where off, and null where nothing could be looked at.
    /// </summary>
    internal static double? ContactsOff(MakeChamfer chamfer, EdgeChamfer[] specs, Face[] referenceFaces, out double worst)
    {
        worst = 0;
        double? excess = null;
        ChBuilder builder = chamfer.InternalBuilder();
        foreach (Stripe stripe in builder._listStripe)
        {
            Look();
            if (stripe.Spine() is not { EdgeCount: > 0 } spine || builder._badstripes.Any(b => ReferenceEquals(b, stripe))
                || stripe.SetOfSurfData() is not { } set)
            {
                continue;
            }
            Edge[] own = [.. Enumerable.Range(1, spine.EdgeCount).Select(spine.Edges)];
            int first = Array.FindIndex(specs, s => own.Any(e => e.IsSame(s.Edge)));
            if (first < 0)
            {
                continue;
            }
            EdgeChamfer spec = specs[first];
            double? second = spec.Angle?.Radians is null && spec.SecondDistance is { } d2 && d2 != spec.Distance ? d2 : null;
            bool equal = second is null && spec.Angle?.Radians is null;
            Face reference = referenceFaces[first];

            // The reference side: S1 or S2 of the stripe, where the spec's reference face is
            int side = 0;
            for (int k = 1; !equal && side == 0 && k <= set.Length(); k++)
            {
                SurfData data = set.Value(k);
                side = reference.IsDefault ? 0
                    : builder._ds.Shape(data.IndexOfS1()) is { IsDefault: false } s1 && s1.IsSame(reference) ? 1
                    : builder._ds.Shape(data.IndexOfS2()) is { IsDefault: false } s2 && s2.IsSame(reference) ? 2 : 0;
            }
            if (!equal && side == 0)
            {
                continue;
            }
            EdgeCurve[] edges = [.. own.Select(EdgeCurve.Of).OfType<EdgeCurve>()];
            if (edges.Length == 0)
            {
                continue;
            }
            double width = 2 * Math.Max(spec.Distance, second ?? spec.Distance);
            var feet = new EdgeFeet(edges);
            var beside = new List<(Shape Face, bool HasOwn)>();
            Point3D[] ends = spine.FirstVertex().IsSame(spine.LastVertex()) ? [] : [Tool.Pnt(spine.FirstVertex()), Tool.Pnt(spine.LastVertex())];
            for (int k = 1; k <= set.Length(); k++)
            {
                SurfData data = set.Value(k);
                foreach ((FaceInterference on, int index, int thisSide) in new[] { (data.InterferenceOnS1(), data.IndexOfS1(), 1), (data.InterferenceOnS2(), data.IndexOfS2(), 2) })
                {
                    bool isReference = equal || thisSide == side;
                    if (builder._ds.Shape(index) is not { IsDefault: false, Type: ShapeKind.Face } shape
                        || !HasOwn(shape)
                        || (!isReference && spec.Angle?.Radians is not null)
                        || Contact(builder, data, on) is not { } contact)
                    {
                        continue;
                    }
                    double distance = isReference ? spec.Distance : second ?? spec.Distance;
                    double allowed = ContactAllowance * distance;
                    double a = Math.Min(on.FirstParameter(), on.LastParameter()), b = Math.Max(on.FirstParameter(), on.LastParameter());
                    if (!(b > a) || ContactError(contact.At, contact.Knots, a, b, edges, feet, distance, allowed, ends, width) is not { } error)
                    {
                        continue;
                    }
                    worst = Math.Max(worst, error.Off);
                    double over = error.Off - (allowed + error.EdgeTolerance);
                    excess = excess is { } e ? Math.Max(e, over) : over;
                }
            }

            // Whether a face has one of the stripe's edges; asked once a face, which a chain's surfaces share
            bool HasOwn(Shape face)
            {
                foreach ((Shape known, bool has) in beside)
                {
                    if (known.IsSame(face))
                    {
                        return has;
                    }
                }
                bool found = own.Any(e => OnFace(e, face));
                beside.Add((face, found));
                return found;
            }
        }
        return excess;
    }

    // A stripe's contact on one side: its curve on the stripe's surface (as ChFi3d's own interference parameters run on it,
    // whatever the surface, an exact one of ChFiKPart's or an approximated one), with the parameters where it crosses a knot
    // of either (a line across the surface's knot lines, or its own knots)
    private static (Func<double, Point3D> At, double[] Knots)? Contact(ChBuilder builder, SurfData data, FaceInterference on)
    {
        if (builder._ds.Surface(data.Surf()).Surface() is not { } surface || on.PCurveOnSurf() is not { } curve)
        {
            return null;
        }
        Curve2D basis = curve is TrimmedCurve2D trimmed ? trimmed.BasisCurve : curve;
        var knots = new List<double>();
        if (basis is BSplineCurve2D spline)
        {
            knots.AddRange(spline.Knots);
        }
        else if (basis is LineCurve2D line && surface is BSplineSurface patch)
        {
            Point2D origin = line.EvalD0(0), next = line.EvalD0(1);
            double du = next.X - origin.X, dv = next.Y - origin.Y;
            if (Math.Abs(du) > 1e-15)
            {
                knots.AddRange(patch.UKnots.Select(k => (k - origin.X) / du));
            }
            if (Math.Abs(dv) > 1e-15)
            {
                knots.AddRange(patch.VKnots.Select(k => (k - origin.Y) / dv));
            }
        }
        return (t => { Point2D uv = curve.EvalD0(t); return surface.EvalD0(uv.X, uv.Y); }, [.. knots]);
    }

    // An edge's curve and range, and whether it closes on itself (no end to run past)
    internal sealed record EdgeCurve(Curve3D Curve, double First, double Last, bool Closed, double Tolerance, double[] Knots, Curve3D Basis)
    {
        public static EdgeCurve? Of(Edge edge)
        {
            if (Tool.Degenerated(edge) || Tool.Curve(edge, out double first, out double last) is not { } curve || !(last > first))
            {
                return null;
            }
            Exploration.Vertices(edge, out Vertex v1, out Vertex v2);
            bool closed = !v1.IsDefault && v1.IsSame(v2);
            return new EdgeCurve(curve, first, last, closed, Tool.Tolerance(edge), [.. KnotsOf(curve).Where(t => t > first && t < last)], BasisOf(curve));
        }
    }

    private static Curve3D BasisOf(Curve3D curve) => curve is TrimmedCurve3D trimmed ? BasisOf(trimmed.BasisCurve) : curve;

    private static IReadOnlyList<double> KnotsOf(Curve3D curve) => curve switch
    {
        BSplineCurve3D spline => spline.Knots,
        TrimmedCurve3D trimmed => KnotsOf(trimmed.BasisCurve),
        _ => [],
    };

    // The feet of a contact's points on the edges, the points taken in order along it: each edge's last foot, the hint for the
    // next (NaN where there was none), and what is worked out once for a stripe's edges, not at every point (decision 82501)
    internal sealed class EdgeFeet
    {
        private readonly EdgeCurve[] _edges;
        private readonly Point3D[] _starts, _finishes;
        private readonly EdgeExtent?[] _extents;
        private readonly double[] _hints;

        // The edges passed over at the last point projected as plainly further than another, and that point; and those of them
        // that may have a foot inside there, which is asked for only if the next point would follow every edge's
        private readonly bool[] _leftOut, _unasked;
        private Point3D _last;

        // No point of the edge is nearer than this to _last: worked out at some point before, less the way from there
        private readonly double[] _atLeast;

        // The closed form that the full projection on a line or an arc is (CurvePointExtrema asks this same routine), kept from
        // point to point: every call sets all it answers with
        private readonly ExtPElC _elementary = new();
        private int _nearestLast;

        public EdgeFeet(EdgeCurve[] edges)
        {
            _edges = edges;
            _starts = [.. edges.Select(static e => e.Curve.EvalD0(e.First))];
            _finishes = [.. edges.Select(static e => e.Curve.EvalD0(e.Last))];
            _extents = [.. edges.Select((e, i) => EdgeExtent.Of(e, _starts[i], _finishes[i]))];
            _hints = [.. edges.Select(static _ => double.NaN)];
            _leftOut = new bool[edges.Length];
            _unasked = new bool[edges.Length];
            _atLeast = new double[edges.Length];
        }

        // Before another contact's points
        public void Restart()
        {
            Array.Fill(_hints, double.NaN);
            Array.Clear(_unasked);
            Array.Fill(_atLeast, double.NegativeInfinity);
        }

        // The distance from p to the nearest of the edges, its foot inside one; null where every foot is past an end. Each edge's
        // foot is followed from the last one by Newton's method; the edges' full projection is asked where a foot isn't found
        // so, or where the distance is more than near off the one asked, so that a point is never judged off on a foot that
        // isn't its nearest
        public (double Distance, double Tolerance, int Edge, double Foot)? Nearest(Point3D p, double distance, double near)
        {
            if (Followed(p) is { } found && Math.Abs(found.Distance - distance) <= near)
            {
                return found;
            }

            // The nearest of the edges, the lowest numbered of two as near. The last point's nearest is asked first, and a line or
            // a circle that is all further than the nearest known isn't asked: its foot couldn't be the nearest
            (double Distance, double Tolerance, int Edge, double Foot)? best = null;
            double way = p.DistanceTo(_last);
            _last = p;
            for (int k = 0; k < _edges.Length; k++)
            {
                int i = k == 0 ? _nearestLast : k <= _nearestLast ? k - 1 : k;
                _atLeast[i] -= way;
                _leftOut[i] = false;
                if (best is { } sofar)
                {
                    if (!(_atLeast[i] > sofar.Distance))
                    {
                        _atLeast[i] = AtLeast(i, p);
                    }
                    _leftOut[i] = _atLeast[i] > sofar.Distance;
                }
                _unasked[i] = _leftOut[i] && !_extents[i]!.HasNoFoot(p);
                _hints[i] = double.NaN;
                if (!_leftOut[i])
                {
                    best = Nearer(best, Project(i, p), i);
                }
            }
            if (best is { } nearest)
            {
                _nearestLast = nearest.Edge;
            }

            // Nearer an end of an edge that isn't closed than any foot inside: past the edges' ends, at a corner, not looked at
            // (another edge's foot further off isn't this point's). An edge left out is all further, its ends too
            for (int i = 0; i < _edges.Length; i++)
            {
                if (!_leftOut[i] && !_edges[i].Closed
                    && (best is not { } known || p.DistanceTo(_starts[i]) < known.Distance - Precision.Confusion()
                        || p.DistanceTo(_finishes[i]) < known.Distance - Precision.Confusion()))
                {
                    return null;
                }
            }
            return best;
        }

        // The nearest foot where every edge's is followed from its last one; null where any isn't
        private (double Distance, double Tolerance, int Edge, double Foot)? Followed(Point3D p)
        {
            for (int i = 0; i < _edges.Length; i++)
            {
                if (!_unasked[i] && double.IsNaN(_hints[i]))
                {
                    return null;
                }
            }
            (double Distance, double Tolerance, int Edge, double Foot)? best = null;
            foreach (bool unasked in (ReadOnlySpan<bool>)[false, true])
            {
                for (int i = 0; i < _edges.Length; i++)
                {
                    if (_unasked[i] != unasked)
                    {
                        continue;
                    }
                    if (unasked)
                    {
                        Project(i, _last);
                    }
                    if (double.IsNaN(_hints[i]) || FootAlong(_edges[i], p, _hints[i]) is not { } t)
                    {
                        return null;
                    }
                    _hints[i] = t;
                    best = Nearer(best, p.DistanceTo(_edges[i].Curve.EvalD0(t)), i);
                }
            }
            Array.Clear(_unasked);
            return best;
        }

        private (double Distance, double Tolerance, int Edge, double Foot)? Nearer((double Distance, double Tolerance, int Edge, double Foot)? best, double d, int i) =>
            d < double.MaxValue && (best is not { } known || d < known.Distance || (d == known.Distance && i < known.Edge)) ? (d, _edges[i].Tolerance, i, _hints[i]) : best;

        // The distance from p to its nearest foot inside the edge, by the full projection, and that foot kept as the edge's hint;
        // the largest number and no hint where it has none inside
        private double Project(int i, Point3D p)
        {
            EdgeCurve edge = _edges[i];
            _hints[i] = double.NaN;
            double nearest = double.MaxValue;
            ProjectPointOnCurve? projection = null;
            switch (edge.Basis)
            {
                case LineCurve3D line:
                    _elementary.Perform(p, line.Line, Precision.Confusion(), edge.First, edge.Last);
                    break;
                case CircleCurve3D round when !edge.Closed:
                    _elementary.Perform(p, round.Circle, Precision.Confusion(), edge.First, edge.Last);
                    break;
                default:
                    projection = new ProjectPointOnCurve(p, edge.Curve, edge.First, edge.Last);
                    break;
            }
            int count = projection is not null ? projection.NbPoints() : _elementary.IsDone ? _elementary.ExtCount : 0;
            double margin = 1e-3 * (edge.Last - edge.First);
            for (int k = 1; k <= count; k++)
            {
                double t = projection is not null ? projection.Parameter(k) : _elementary.Point(k).Parameter();
                if (projection is null && edge.Basis is CircleCurve3D)
                {
                    t = ElCLib.InPeriod(t, edge.First, edge.First + (2 * Math.PI)); // as CurvePointExtrema gives it
                }
                if (!edge.Closed && (t - edge.First <= margin || edge.Last - t <= margin))
                {
                    continue; // past the edge's end, at a corner
                }
                double d = projection is not null ? projection.Distance(k) : Math.Sqrt(_elementary.SquareDistance(k));
                if (d < nearest)
                {
                    (nearest, _hints[i]) = (d, t);
                }
            }
            if (edge.Closed)
            {
                // A closed edge's seam: its ends are points of it like any other
                double toStart = p.DistanceTo(_starts[i]), toFinish = p.DistanceTo(_finishes[i]);
                if (toStart < nearest)
                {
                    (nearest, _hints[i]) = (toStart, edge.First);
                }
                if (toFinish < nearest)
                {
                    (nearest, _hints[i]) = (toFinish, edge.Last);
                }
            }
            return nearest;
        }

        // A distance no point of the edge can be nearer than, less a million times the rounding of it; 0, so the edge is never left
        // out, for a curve that is neither a line nor a circle
        private double AtLeast(int i, Point3D p)
        {
            if (_extents[i] is not { } extent)
            {
                return 0;
            }
            double d = extent.Distance(p, _starts[i], _finishes[i]);
            return d - (1e-9 * (d + extent.Size + Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z)));
        }
    }

    // A line's segment or a circle's arc, for the distance to the nearest point of it: Along the segment's way, or the middle of
    // the arc from Center; Reach the segment's length squared, or the cosine of half the arc with a margin (below -1 for a whole
    // round); Size the largest number its points are worked out from
    private sealed record EdgeExtent(bool Round, Point3D Center, Vector3D Axis, double Radius, Vector3D Along, double Reach, double Size)
    {
        public static EdgeExtent? Of(EdgeCurve edge, Point3D start, Point3D finish)
        {
            double size = Math.Abs(start.X) + Math.Abs(start.Y) + Math.Abs(start.Z) + Math.Abs(finish.X) + Math.Abs(finish.Y) + Math.Abs(finish.Z);
            switch (edge.Basis)
            {
                case LineCurve3D when !edge.Closed:
                    var along = new Vector3D(start, finish);
                    return new EdgeExtent(false, start, default, 0, along, along.Dot(along), size + Math.Abs(edge.First) + Math.Abs(edge.Last));
                case CircleCurve3D round:
                    Circle3D circle = round.Circle;
                    double half = ((edge.Last - edge.First) / 2) + 1e-6;
                    var middle = new Vector3D(circle.Origin, edge.Curve.EvalD0((edge.First + edge.Last) / 2));
                    return new EdgeExtent(true, circle.Origin, new Vector3D(circle.Axis.Direction), circle.Radius, middle,
                                          edge.Closed || half >= Math.PI ? -2 : Math.Cos(half), size + circle.Radius);
                default:
                    return null;
            }
        }

        // True only where p's feet on the whole line or round are all plainly outside the segment or the arc, so that projecting
        // p finds none inside (one within a thousandth of the edge from an end isn't inside either)
        public bool HasNoFoot(Point3D p)
        {
            var to = new Vector3D(Center, p);
            double along = to.Dot(Along);
            if (!Round)
            {
                return Reach > 1e-18 * Size * Size && (along < 0 || along > Reach);
            }
            double height = to.Dot(Axis);
            double outwards = to.Cross(Axis).Magnitude; // not a difference of squares, which cancels near the axis
            return outwards > 1e-6 * (Size + Math.Abs(height)) && Radius > 1e-6 * Size && Math.Abs(along) < outwards * Radius * Reach;
        }

        public double Distance(Point3D p, Point3D start, Point3D finish)
        {
            var to = new Vector3D(Center, p);
            if (!Round)
            {
                double share = Reach > 0 ? Math.Clamp(to.Dot(Along) / Reach, 0, 1) : 0;
                return p.DistanceTo(Center.Translated(share * Along));
            }
            double height = to.Dot(Axis);
            double outwards = to.Cross(Axis).Magnitude; // not a difference of squares, which cancels near the axis

            // Where the point is outside the arc's sector, the nearest point of the arc is an end of it
            if (to.Dot(Along) < outwards * Radius * Reach)
            {
                return Math.Min(p.DistanceTo(start), p.DistanceTo(finish));
            }
            return Math.Sqrt(((outwards - Radius) * (outwards - Radius)) + (height * height));
        }
    }

    // The foot of p on the edge's curve by Newton's method from t; null where it doesn't converge inside the edge (a closed
    // edge's parameter is carried round its seam)
    internal static double? FootAlong(EdgeCurve edge, Point3D p, double t)
    {
        double range = edge.Last - edge.First;
        for (int iteration = 0; iteration < 12; iteration++)
        {
            edge.Curve.D2(t, out Point3D c, out Vector3D d1, out Vector3D d2);
            var to = new Vector3D(p, c);
            double f = to.Dot(d1), df = d1.Dot(d1) + to.Dot(d2);
            if (!(df > 0))
            {
                return null;
            }
            double step = f / df;
            t -= step;
            if (t < edge.First || t > edge.Last)
            {
                if (!edge.Closed)
                {
                    return null;
                }
                t = edge.First + (((t - edge.First) % range) + range) % range;
            }
            if (Math.Abs(step) <= 1e-12 * range)
            {
                double margin = 1e-3 * range;
                return edge.Closed || (t - edge.First > margin && edge.Last - t > margin) ? t : null;
            }
        }
        return null;
    }

    // The values in order, each once
    private static double[] SortedOnce(List<double> values)
    {
        values.Sort();
        int count = 0;
        for (int i = 0; i < values.Count; i++)
        {
            if (count == 0 || values[i] != values[count - 1])
            {
                values[count++] = values[i];
            }
        }
        return [.. values.Take(count)];
    }

    // The most a contact's curve over [a, b] is off the distance from the edges, and the tolerance of the edge it was nearest there
    private static (double Off, double EdgeTolerance, double At)? ContactError(Func<double, Point3D> contact, double[] contactKnots, double a, double b, EdgeCurve[] edges, EdgeFeet feetAlong, double distance, double near,
                                                                                    Point3D[] ends, double endWidth)
    {
        feetAlong.Restart();
        double? Error(double t, out double tolerance, out int edge, out double foot)
        {
            (tolerance, edge, foot) = (0, -1, double.NaN);
            Point3D p = contact(t);
            foreach (Point3D end in ends)
            {
                if (end.DistanceTo(p) < endWidth)
                {
                    return null;
                }
            }
            if (feetAlong.Nearest(p, distance, near) is not { } found)
            {
                return null;
            }
            (tolerance, edge, foot) = (found.Tolerance, found.Edge, found.Foot);
            return Math.Abs(found.Distance - distance);
        }
        double? ErrorAt(double t, out double tolerance) => Error(t, out tolerance, out _, out _);

        // The parameters looked at: every knot span of the contact
        var at = new List<double> { a, b };
        double[] knots = [a, .. contactKnots.Where(t => t > a && t < b).Order().Distinct(), b];
        if (knots.Length == 2)
        {
            for (int i = 1; i < ContactPlainPoints; i++)
            {
                at.Add(a + ((b - a) * i / ContactPlainPoints));
            }
        }
        for (int s = 0; s + 1 < knots.Length; s++)
        {
            for (int i = 0; i <= ContactSpanPoints; i++)
            {
                at.Add(knots[s] + ((knots[s + 1] - knots[s]) * i / ContactSpanPoints));
            }
        }

        // And the edges' knots: where two points in a row have their feet on one edge either side of a knot of it, the
        // point between them at that knot's share of the way (the peaks between are refined after)
        double[] first = SortedOnce(at);
        var feet = new (int Edge, double Foot)[first.Length];
        var known = new (double? Error, double Tolerance)[first.Length];
        at.Clear();
        for (int i = 0; i < first.Length; i++)
        {
            double? e = Error(first[i], out double tolerance, out int edge, out double foot);
            feet[i] = (edge, foot);
            known[i] = (e, tolerance);
        }
        for (int i = 0; i + 1 < first.Length; i++)
        {
            if (feet[i].Edge < 0 || feet[i].Edge != feet[i + 1].Edge || feet[i].Foot == feet[i + 1].Foot)
            {
                continue;
            }
            double f0 = feet[i].Foot, f1 = feet[i + 1].Foot;
            EdgeCurve along = edges[feet[i].Edge];
            if (along.Closed && Math.Abs(f1 - f0) > (along.Last - along.First) / 2)
            {
                continue; // across a closed edge's seam
            }
            foreach (double knot in edges[feet[i].Edge].Knots)
            {
                if ((knot - f0) * (knot - f1) < 0)
                {
                    at.Add(first[i] + ((first[i + 1] - first[i]) * (knot - f0) / (f1 - f0)));
                }
            }
        }

        double[] ts = at.Count == 0 ? first : SortedOnce([.. first, .. at]);
        var errors = new double?[ts.Length];
        var tolerances = new double[ts.Length];
        double off = 0, edgeTolerance = 0, offAt = double.NaN;
        bool any = false;
        for (int i = 0, k = 0; i < ts.Length; i++)
        {
            if (k < first.Length && first[k] == ts[i])
            {
                (errors[i], tolerances[i]) = known[k++];
            }
            else
            {
                errors[i] = ErrorAt(ts[i], out tolerances[i]);
            }
            if (errors[i] is { } e)
            {
                any = true;
                if (e > off)
                {
                    (off, edgeTolerance, offAt) = (e, tolerances[i], ts[i]);
                }
            }
        }
        if (!any)
        {
            return null;
        }

        // Each local peak past a quarter of the allowance refined between its neighbours (a peak sampled below that is round-off
        // and the fit's ripple on a tangent chain; refining each cost 14 times the build there, lane CHP's review): successive parabolas through the best three, a bisection of the
        // wider side where a parabola's vertex falls outside them, until a step is a billionth of the bracket
        for (int i = 1; i + 1 < ts.Length; i++)
        {
            if (errors[i] is not { } e || errors[i - 1] is not { } before || errors[i + 1] is not { } after || e < before || e < after
                || e < near / 4)
            {
                continue;
            }
            (double X, double F) p0 = (ts[i - 1], before), p1 = (ts[i], e), p2 = (ts[i + 1], after);
            double tolerance1 = tolerances[i], width = ts[i + 1] - ts[i - 1];
            for (int step = 0; step < ContactPeakSteps; step++)
            {
                double num = ((p1.X - p0.X) * (p1.X - p0.X) * (p1.F - p2.F)) - ((p1.X - p2.X) * (p1.X - p2.X) * (p1.F - p0.F));
                double den = ((p1.X - p0.X) * (p1.F - p2.F)) - ((p1.X - p2.X) * (p1.F - p0.F));
                double x = den != 0 ? p1.X - (0.5 * num / den) : double.NaN;
                if (!(x > p0.X && x < p2.X) || Math.Abs(x - p1.X) <= 1e-9 * width)
                {
                    x = p1.X - p0.X > p2.X - p1.X ? (p0.X + p1.X) / 2 : (p1.X + p2.X) / 2;
                }
                if (Math.Abs(x - p1.X) <= 1e-9 * width)
                {
                    break;
                }
                double fx = ErrorAt(x, out double tx) ?? 0;
                if (fx > p1.F)
                {
                    if (x < p1.X)
                    {
                        p2 = p1;
                    }
                    else
                    {
                        p0 = p1;
                    }
                    (p1, tolerance1) = ((x, fx), tx);
                }
                else if (x < p1.X)
                {
                    p0 = (x, fx);
                }
                else
                {
                    p2 = (x, fx);
                }
            }
            if (p1.F > off)
            {
                (off, edgeTolerance, offAt) = (p1.F, tolerance1, p1.X);
            }
        }
        return (off, edgeTolerance, offAt);
    }
}
