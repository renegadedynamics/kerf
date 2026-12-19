// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Fillets;
using Kerf.Engine.Fillets.Data;
using Kerf.Engine.Fillets.Api;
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

    /// <summary>
    /// How far ChFi3d's contacts lie from the distance asked, the most on any stripe, where a stripe's cut is known on that side
    /// (both sides of one length or two, the reference side of a distance and an angle): each contact's 3D curve is looked at on
    /// every knot span of it with eight points, and at the point of it whose foot is each knot of its edges' curves, and each local
    /// peak of the error is refined (successive parabolas), against the nearest point of the stripe's own edges with its foot inside an edge (a closed
    /// edge's whole curve); points past the edges' ends (the stripe runs on to a corner) aren't looked at. ChFi3d keeps the
    /// distance from its guide, not the edge (<c>BlendFunc_Corde</c>), so a guide off its edge moves the contact by as much
    /// (lane CHP, decision 96902, placeholder). Returns the error less what's allowed (twice the approximation's tolerance and
    /// the edge's), so positive where off, and null where nothing could be looked at.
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
            if (CutOf(specs, referenceFaces, own) is not { } asked)
            {
                continue;
            }
            EdgeCurve[] edges = [.. own.Select(EdgeCurve.Of).OfType<EdgeCurve>()];
            if (edges.Length == 0)
            {
                continue;
            }
            for (int k = 1; k <= set.Length(); k++)
            {
                SurfData data = set.Value(k);
                foreach ((FaceInterference on, int index) in new[] { (data.InterferenceOnS1(), data.IndexOfS1()), (data.InterferenceOnS2(), data.IndexOfS2()) })
                {
                    if (builder._ds.Shape(index) is not { IsDefault: false, Type: ShapeKind.Face } shape
                        || IsReference(asked.Cut, asked.References, ShapeCasts.Face(shape)) is not { } isReference
                        || (!isReference && asked.Cut.Angle is not null)
                        || on.LineIndex() <= 0 || builder._ds.Curve(on.LineIndex()).Curve() is not { } contact)
                    {
                        continue;
                    }
                    double distance = isReference ? asked.Cut.Distance : asked.Cut.Second ?? asked.Cut.Distance;
                    double a = Math.Min(on.FirstParameter(), on.LastParameter()), b = Math.Max(on.FirstParameter(), on.LastParameter());
                    if (!(b > a) || ContactError(contact, a, b, edges, distance, builder._tolapp3d) is not { } error)
                    {
                        continue;
                    }
                    worst = Math.Max(worst, error.Off);
                    double over = error.Off - ((2 * builder._tolapp3d) + error.EdgeTolerance);
                    excess = excess is { } e ? Math.Max(e, over) : over;
                }
            }
        }
        return excess;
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
    private static (double Off, double EdgeTolerance)? ContactError(Curve3D contact, double a, double b, EdgeCurve[] edges, double distance, double near)
    {
        double[] hints = [.. edges.Select(static _ => double.NaN)];
        double? Error(double t, out double tolerance, out int edge, out double foot)
        {
            (tolerance, edge, foot) = (0, -1, double.NaN);
            if (ToEdges(contact.EvalD0(t), edges, hints, distance, near) is not { } found)
            {
                return null;
            }
            (tolerance, edge, foot) = (found.Tolerance, found.Edge, found.Foot);
            return Math.Abs(found.Distance - distance);
        }
        double? ErrorAt(double t, out double tolerance) => Error(t, out tolerance, out _, out _);

        // The parameters looked at: every knot span of the contact
        var at = new SortedSet<double> { a, b };
        double[] knots = [a, .. KnotsOf(contact).Where(t => t > a && t < b), b];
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
        double off = 0, edgeTolerance = 0;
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
                    (off, edgeTolerance) = (e, tolerances[i]);
                }
            }
        }
        if (!any)
        {
            return null;
        }

        // Each local peak refined between its neighbours: successive parabolas through the best three, a bisection of the
        // wider side where a parabola's vertex falls outside them, until a step is a billionth of the bracket
        for (int i = 1; i + 1 < ts.Length; i++)
        {
            if (errors[i] is not { } e || errors[i - 1] is not { } before || errors[i + 1] is not { } after || e < before || e < after)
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
                (off, edgeTolerance) = (p1.F, tolerance1);
            }
        }
        return (off, edgeTolerance);
    }
}
