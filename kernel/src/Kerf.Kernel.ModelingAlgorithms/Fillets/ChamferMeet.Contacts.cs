// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Fillets;
using Kerf.Engine.Fillets.Data;
using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Foundation;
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
            Point3D[] ends = spine.FirstVertex().IsSame(spine.LastVertex()) ? [] : [Tool.Pnt(spine.FirstVertex()), Tool.Pnt(spine.LastVertex())];
            for (int k = 1; k <= set.Length(); k++)
            {
                SurfData data = set.Value(k);
                foreach ((FaceInterference on, int index, int thisSide) in new[] { (data.InterferenceOnS1(), data.IndexOfS1(), 1), (data.InterferenceOnS2(), data.IndexOfS2(), 2) })
                {
                    bool isReference = equal || thisSide == side;
                    if (builder._ds.Shape(index) is not { IsDefault: false, Type: ShapeKind.Face } shape
                        || !own.Any(e => OnFace(e, shape))
                        || (!isReference && spec.Angle?.Radians is not null)
                        || Contact(builder, data, on) is not { } contact)
                    {
                        continue;
                    }
                    double distance = isReference ? spec.Distance : second ?? spec.Distance;
                    double allowed = ContactAllowance * distance;
                    double a = Math.Min(on.FirstParameter(), on.LastParameter()), b = Math.Max(on.FirstParameter(), on.LastParameter());
                    if (!(b > a) || ContactError(contact.At, contact.Knots, a, b, edges, distance, allowed, ends, width) is not { } error)
                    {
                        continue;
                    }
                    worst = Math.Max(worst, error.Off);
                    double over = error.Off - (allowed + error.EdgeTolerance);
                    excess = excess is { } e ? Math.Max(e, over) : over;
                }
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
    private sealed record EdgeCurve(Curve3D Curve, double First, double Last, bool Closed, double Tolerance, double[] Knots)
    {
        public static EdgeCurve? Of(Edge edge)
        {
            if (Tool.Degenerated(edge) || Tool.Curve(edge, out double first, out double last) is not { } curve || !(last > first))
            {
                return null;
            }
            Exploration.Vertices(edge, out Vertex v1, out Vertex v2);
            bool closed = !v1.IsDefault && v1.IsSame(v2);
            return new EdgeCurve(curve, first, last, closed, Tool.Tolerance(edge), [.. KnotsOf(curve).Where(t => t > first && t < last)]);
        }
    }

    private static IReadOnlyList<double> KnotsOf(Curve3D curve) => curve switch
    {
        BSplineCurve3D spline => spline.Knots,
        TrimmedCurve3D trimmed => KnotsOf(trimmed.BasisCurve),
        _ => [],
    };

    // The distance from p to the nearest of the edges, its foot inside one; null where every foot is past an end. Each edge's
    // foot is followed from the last one by Newton's method (the contact's points are taken in order along it); the edges'
    // full projection is asked where a foot isn't found so, or where the distance is more than near off the one asked, so that
    // a point is never judged off on a foot that isn't its nearest
    private static (double Distance, double Tolerance, int Edge, double Foot)? ToEdges(Point3D p, EdgeCurve[] edges, double[] hints, double distance, double near)
    {
        (double Distance, double Tolerance, int Edge, double Foot)? best = null;
        bool followed = true;
        for (int i = 0; i < edges.Length; i++)
        {
            if (double.IsNaN(hints[i]) || FootAlong(edges[i], p, hints[i]) is not { } t)
            {
                followed = false;
                continue;
            }
            hints[i] = t;
            double d = p.DistanceTo(edges[i].Curve.EvalD0(t));
            if (best is not { } known || d < known.Distance)
            {
                best = (d, edges[i].Tolerance, i, t);
            }
        }
        if (followed && best is { } found && Math.Abs(found.Distance - distance) <= near)
        {
            return best;
        }
        best = null;
        for (int i = 0; i < edges.Length; i++)
        {
            EdgeCurve edge = edges[i];
            hints[i] = double.NaN;
            double nearest = double.MaxValue;
            var projection = new ProjectPointOnCurve(p, edge.Curve, edge.First, edge.Last);
            double margin = 1e-3 * (edge.Last - edge.First);
            for (int k = 1; k <= projection.NbPoints(); k++)
            {
                double t = projection.Parameter(k);
                if (!edge.Closed && (t - edge.First <= margin || edge.Last - t <= margin))
                {
                    continue; // past the edge's end, at a corner
                }
                double d = projection.Distance(k);
                if (d < nearest)
                {
                    (nearest, hints[i]) = (d, t);
                }
            }
            if (edge.Closed)
            {
                // A closed edge's seam: its ends are points of it like any other
                foreach (double t in new[] { edge.First, edge.Last })
                {
                    double d = p.DistanceTo(edge.Curve.EvalD0(t));
                    if (d < nearest)
                    {
                        (nearest, hints[i]) = (d, t);
                    }
                }
            }
            if (nearest < double.MaxValue && (best is not { } known || nearest < known.Distance))
            {
                best = (nearest, edge.Tolerance, i, hints[i]);
            }
        }

        // Nearer an end of an edge that isn't closed than any foot inside: past the edges' ends, at a corner, not looked at
        // (another edge's foot further off isn't this point's)
        foreach (EdgeCurve edge in edges.Where(static e => !e.Closed))
        {
            foreach (double t in new[] { edge.First, edge.Last })
            {
                if (best is not { } known || p.DistanceTo(edge.Curve.EvalD0(t)) < known.Distance - Precision.Confusion())
                {
                    return null;
                }
            }
        }
        return best;
    }

    // The foot of p on the edge's curve by Newton's method from t; null where it doesn't converge inside the edge (a closed
    // edge's parameter is carried round its seam)
    private static double? FootAlong(EdgeCurve edge, Point3D p, double t)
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

    // The most a contact's curve over [a, b] is off the distance from the edges, and the tolerance of the edge it was nearest there
    private static (double Off, double EdgeTolerance, double At)? ContactError(Func<double, Point3D> contact, double[] contactKnots, double a, double b, EdgeCurve[] edges, double distance, double near,
                                                                                    Point3D[] ends, double endWidth)
    {
        double[] hints = [.. edges.Select(static _ => double.NaN)];
        double? Error(double t, out double tolerance, out int edge, out double foot)
        {
            (tolerance, edge, foot) = (0, -1, double.NaN);
            Point3D p = contact(t);
            if (ends.Any(e => e.DistanceTo(p) < endWidth) || ToEdges(p, edges, hints, distance, near) is not { } found)
            {
                return null;
            }
            (tolerance, edge, foot) = (found.Tolerance, found.Edge, found.Foot);
            return Math.Abs(found.Distance - distance);
        }
        double? ErrorAt(double t, out double tolerance) => Error(t, out tolerance, out _, out _);

        // The parameters looked at: every knot span of the contact
        var at = new SortedSet<double> { a, b };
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
        double[] first = [.. at];
        var feet = new (int Edge, double Foot)[first.Length];
        var known = new Dictionary<double, (double? Error, double Tolerance)>();
        for (int i = 0; i < first.Length; i++)
        {
            double? e = Error(first[i], out double tolerance, out int edge, out double foot);
            feet[i] = (edge, foot);
            known[first[i]] = (e, tolerance);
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

        double[] ts = [.. at];
        var errors = new double?[ts.Length];
        var tolerances = new double[ts.Length];
        double off = 0, edgeTolerance = 0, offAt = double.NaN;
        bool any = false;
        for (int i = 0; i < ts.Length; i++)
        {
            if (known.TryGetValue(ts[i], out var value))
            {
                (errors[i], tolerances[i]) = value;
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
