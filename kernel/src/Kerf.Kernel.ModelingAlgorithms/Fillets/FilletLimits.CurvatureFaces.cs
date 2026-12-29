// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Construction;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Fillets;

// The faces and edges of a curvature-continuous round, and what they are held to (lane FSH)
internal static partial class FilletLimits
{
    // The surface the section sweeps, its edges and its face
    private static void MakeRound(BrepBuilder builder, CurvatureRound round)
    {
        CurvatureSection section = round.Section;
        Point2D[] poles = section.Poles();
        var profile = new BSplineCurve3D([.. poles.Select(p => round.At(p, 0))], [0, 1], [section.Degree + 1, section.Degree + 1], section.Degree, false, section.Weights);
        round.Surface = round.Turned
            ? new RevolutionSurface(profile, new Axis3D(round.Origin, new Direction3D(round.Run)))
            : new ExtrusionSurface(profile, new Direction3D(round.Run));
        Face face = default;
        builder.MakeFace(ref face, round.Surface, Tolerance);

        // The contact lines as they are, with a curve on the new surface in place of the one on the old. The first parameter of a straight round's surface is the
        // section's and the second the run's; of an arc's the other way about
        bool[] forward = new bool[2];
        for (int i = 0; i < 2; i++)
        {
            Edge old = round.Contacts[i];
            Curve3D curve = Tool.Curve(old, out double first, out double last)!;
            (_, double at) = round.Place(curve.EvalD0(first));
            curve.D1(first, out Point3D start, out Vector3D tangent);
            Vector3D ahead = round.Turned ? round.Run.Cross(new Vector3D(round.Origin, start)) : round.Run;
            forward[i] = tangent.Dot(ahead) > 0;
            double sign = forward[i] ? 1 : -1;
            if (round.Ends.Length == 0)
            {
                at = forward[i] ? 0 : 2 * Math.PI;
            }
            Curve2D on = round.Turned
                ? new LineCurve2D(new Point2D(at - sign * first, i), new Direction2D(sign, 0))
                : new LineCurve2D(new Point2D(i, at - sign * first), new Direction2D(0, sign));
            Edge edge = default;
            double tolerance = Math.Max(Tolerance, Tool.Tolerance(old));
            builder.MakeEdge(ref edge, curve, tolerance);
            foreach (Vertex vertex in new[] { Exploration.FirstVertex(ForwardOf(old)), Exploration.LastVertex(ForwardOf(old)) }.Select(
                static (v, k) => ShapeCasts.Vertex(v.Oriented(k == 0 ? Orientation.Forward : Orientation.Reversed))))
            {
                builder.Add(edge, vertex);
            }
            if (Tool.CurveOnSurface(old, round.Beside[i], out _, out _) is { } beside)
            {
                builder.UpdateEdge(edge, beside, round.Beside[i], tolerance);
            }
            builder.UpdateEdge(edge, on, face, tolerance);
            builder.Range(edge, first, last);
            builder.SameRange(edge, true);
            builder.SameParameter(edge, true);
            round.NewContacts[i] = edge;
        }

        Edge? seam = null;
        if (round.Ends.Length == 0)
        {
            seam = SeamOf(builder, round, face, profile);
        }
        else
        {
            foreach (RoundEnd end in round.Ends)
            {
                end.Made = end.Flat ? FlatEnd(builder, round, end, face, poles) : CurvedEnd(builder, round, end, face);
            }
            for (int k = 0; k < poles.Length; k++)
            {
                (double low, double high) = round.Extent(poles[k]);
                if (round.Ends.All(static e => e.Flat) && !(high - low > 10 * Tolerance))
                {
                    throw new NotBuiltException("the round's two ends run into each other");
                }
            }
            if (round.Ends.Any(static e => !e.Flat))
            {
                for (int k = 0; k <= 64; k++)
                {
                    Point2D p = section.At(k / 64.0).At;
                    (double low, double high) = round.Extent(p);
                    if (!(high - low > 10 * Tolerance) || round.Ends.Any(e => e.Other?.Invoke(p) is { } other && other > low + 10 * Tolerance && other < high - 10 * Tolerance))
                    {
                        throw new NotBuiltException("the face the round ends on meets it more than once");
                    }
                }
            }
        }

        // Round the face, its surface's parameters to the left
        Wire wire = default;
        builder.MakeWire(ref wire);
        static Edge Turned(Edge edge, bool with) => ShapeCasts.Edge(edge.Oriented(with ? Orientation.Forward : Orientation.Reversed));
        Edge lowEnd = seam ?? round.Ends[0].Made, highEnd = seam ?? round.Ends[1].Made;
        Edge[] about = round.Turned
            ? [Turned(round.NewContacts[0], forward[0]), Turned(highEnd, true), Turned(round.NewContacts[1], !forward[1]), Turned(lowEnd, false)]
            : [Turned(lowEnd, true), Turned(round.NewContacts[1], forward[1]), Turned(highEnd, false), Turned(round.NewContacts[0], !forward[0])];
        foreach (Edge edge in about)
        {
            builder.Add(wire, edge);
        }
        wire.Closed(true);
        builder.Add(face, wire);
        round.Made = face;
    }

    private static Edge ForwardOf(Edge edge) => ShapeCasts.Edge(edge.Oriented(Orientation.Forward));

    // The vertex of a contact line nearest a place
    private static Vertex ContactVertex(CurvatureRound round, int side, Point3D at) =>
        round.Contacts[side].AllVertices().MinBy(v => v.Point.DistanceTo(at));

    private static Edge EdgeBetween(BrepBuilder builder, CurvatureRound round, Curve3D curve, double tolerance)
    {
        Edge edge = default;
        builder.MakeEdge(ref edge, curve, tolerance);
        builder.Add(edge, ContactVertex(round, 0, curve.EvalD0(0)).Oriented(Orientation.Forward));
        builder.Add(edge, ContactVertex(round, 1, curve.EvalD0(1)).Oriented(Orientation.Reversed));
        return edge;
    }

    private static Edge Finished(BrepBuilder builder, Edge edge)
    {
        builder.Range(edge, 0, 1);
        builder.SameRange(edge, true);
        builder.SameParameter(edge, true);
        return edge;
    }

    private static Edge SeamOf(BrepBuilder builder, CurvatureRound round, Face face, Curve3D profile)
    {
        Edge edge = EdgeBetween(builder, round, profile, Tolerance);
        builder.UpdateEdge(edge, new LineCurve2D(new Point2D(2 * Math.PI, 0), new Direction2D(0, 1)), new LineCurve2D(new Point2D(0, 0), new Direction2D(0, 1)), face, Tolerance);
        return Finished(builder, edge);
    }

    // The round's end on a plane: the section carried along the edge to it, a rational curve of the same weights, exact
    private static Edge FlatEnd(BrepBuilder builder, CurvatureRound round, RoundEnd end, Face face, Point2D[] poles)
    {
        CurvatureSection section = round.Section;
        int degree = section.Degree;
        double[] weights = section.Weights.ToArray();
        double[] along = [.. poles.Select(p => end.Along(p, default, default).At)];
        Point3D[] at = [.. poles.Select((p, k) => round.At(p, along[k]))];
        double[] knots = [0, 1];
        Edge edge = EdgeBetween(builder, round, new BSplineCurve3D(at, knots, [degree + 1, degree + 1], degree, false, weights), Tolerance);

        CoordinateSystem frame = new FaceSurfaceAdaptor(end.Beside, false).Plane().CoordinateSystem;
        Point2D[] flat = [.. at.Select(p => new Vector3D(frame.Origin, p)).Select(v => new Point2D(v.Dot(new Vector3D(frame.XDirection)), v.Dot(new Vector3D(frame.YDirection))))];
        builder.UpdateEdge(edge, new BSplineCurve2D(flat, knots, [degree + 1, degree + 1], degree, false, weights), end.Beside, Tolerance);

        Curve2D on;
        if (round.Turned)
        {
            on = new LineCurve2D(new Point2D(along[0], 0), new Direction2D(0, 1));
        }
        else if (along.Max() - along.Min() <= 1e-12 * (1 + Math.Abs(along[0])))
        {
            on = new LineCurve2D(new Point2D(0, along[0]), new Direction2D(1, 0));
        }
        else
        {
            // The parameter t itself, over the section's weights, takes a degree more
            double[] raised = CurvatureSection.Times(weights, [1, 1]), t = CurvatureSection.Times(weights, [0, 1]);
            double[] s = CurvatureSection.Times([.. weights.Select((w, k) => w * along[k])], [1, 1]);
            on = new BSplineCurve2D([.. raised.Select((w, k) => new Point2D(t[k] / w, s[k] / w))], knots, [degree + 2, degree + 2], degree + 1, false, raised);
        }
        builder.UpdateEdge(edge, on, face, Tolerance);
        return Finished(builder, edge);
    }

    // The round's end on a cylinder: fitted by quintics that have the curve's own second derivatives at their joins, as many as bring it within a
    // thousandth of the linear tolerance, measured between them
    private static Edge CurvedEnd(BrepBuilder builder, CurvatureRound round, RoundEnd end, Face face)
    {
        CurvatureSection section = round.Section;
        Cylinder3D cylinder = new FaceSurfaceAdaptor(end.Beside, false).Cylinder();
        CoordinateSystem frame = cylinder.CoordinateSystem;
        Vector3D fx = new(frame.XDirection), fy = new(frame.YDirection), fz = new(frame.ZDirection);

        // Where the round's side runs tangent into the cylinder the line along the edge from the contact only touches it. The section leaves the side as the fourth
        // power of its parameter, so the round's end leaves the contact as the square, smoothly, but is found from a square root of nearly nought
        bool[] cusp = new bool[2];
        double[] opening = new double[2];
        for (int i = 0; i < 2; i++)
        {
            Point2D contact = section.Contact(i);
            cusp[i] = Math.Abs(end.Along(contact, default, default).At - end.Other!(contact)) < 1e-4 * cylinder.Radius;
            if (cusp[i])
            {
                // That square's factor at the contact, from beside it: the second derivative there, which the root's own form is nought over nought for
                double Opened(double u)
                {
                    (Vector2D moved, Vector2D p1, Vector2D p2) = section.From(i, u);
                    return end.Touching!(i, moved, p1, p2).Second;
                }
                opening[i] = 3 * Opened(1e-3) - 3 * Opened(2e-3) + Opened(3e-3);
            }
        }

        // The angle the old end has on the cylinder at the first contact, whose turn the new one keeps
        Point3D begins = round.At(section.Contact(0), end.Along(section.Contact(0), default, default).At);
        double turn = 0;
        if (Tool.CurveOnSurface(end.Old, end.Beside, out double first, out double last) is { } was)
        {
            Point2D a = was.EvalD0(first), b = was.EvalD0(last);
            bool starts = Tool.Pnt(FirstVertex(end.Old)).DistanceTo(begins) < Tool.Pnt(Exploration.LastVertex(ForwardOf(end.Old))).DistanceTo(begins);
            turn = starts ? a.X : b.X;
        }

        // The point at the section's parameter q, its place on the round and its place on the cylinder, each with two derivatives
        double[][] Values(double q)
        {
            (Point2D p, Vector2D v, Vector2D vv) = section.At(q);
            double s, s1, s2;
            int touched = cusp[0] && (q <= 0.5 || !cusp[1]) ? 0 : cusp[1] ? 1 : -1;
            if (touched < 0)
            {
                (s, s1, s2) = end.Along(p, v, vv);
            }
            else
            {
                double u = touched == 0 ? q : 1 - q;
                (Vector2D moved, v, vv) = section.From(touched, u);
                (s, s1, s2) = end.Touching!(touched, moved, v, vv);
                s2 = u == 0 ? opening[touched] : s2;
            }
            Point3D at = round.At(p, s);
            Vector3D a1 = round.Direction(v, 0) + round.Run * s1, a2 = round.Direction(vv, 0) + round.Run * s2;
            Vector3D from = new(frame.Origin, at);
            double x = from.Dot(fx), y = from.Dot(fy), rr = cylinder.Radius * cylinder.Radius;
            double angle = Math.Atan2(y, x);
            angle += 2 * Math.PI * Math.Round((turn - angle) / (2 * Math.PI));
            double angle1 = (x * a1.Dot(fy) - y * a1.Dot(fx)) / rr, angle2 = (x * a2.Dot(fy) - y * a2.Dot(fx)) / rr;
            return
            [
                [at.X, a1.X, a2.X], [at.Y, a1.Y, a2.Y], [at.Z, a1.Z, a2.Z],
                [q, 1, 0], [s, s1, s2],
                [angle, angle1, angle2], [from.Dot(fz), a1.Dot(fz), a2.Dot(fz)],
            ];
        }
        var beside = new FaceSurfaceAdaptor(end.Beside, false);
        double target = Math.Max(1e-3 * Tolerance, 1e-12 * cylinder.Radius);
        double off = double.PositiveInfinity;
        for (int spans = 16; spans <= 256; spans *= 2)
        {
            double[][][] nodes = [.. Enumerable.Range(0, spans + 1).Select(k => Values((double)k / spans))];
            double[] Fitted(int of) => Quintic([.. nodes.Select(n => n[of])]);
            double[][] c = [.. Enumerable.Range(0, 7).Select(Fitted)];
            double[] knots = [.. Enumerable.Range(0, spans + 1).Select(k => (double)k / spans)];
            int[] counts = [.. Enumerable.Range(0, spans + 1).Select(k => k == 0 || k == spans ? 6 : 3)];
            var curve = new BSplineCurve3D([.. c[0].Select((x, k) => new Point3D(x, c[1][k], c[2][k]))], knots, counts, 5);
            var onRound = new BSplineCurve2D([.. c[3].Select((x, k) => new Point2D(x, c[4][k]))], knots, counts, 5);
            var onEnd = new BSplineCurve2D([.. c[5].Select((x, k) => new Point2D(x, c[6][k]))], knots, counts, 5);
            off = 0;
            for (int k = 0; k < 4 * spans; k++)
            {
                double q = (k + 0.5) / (4 * spans);
                Point3D at = curve.EvalD0(q);
                double[][] exact = Values(q);
                Point2D a = onRound.EvalD0(q), b = onEnd.EvalD0(q);
                off = Math.Max(off, Math.Max(at.DistanceTo(new Point3D(exact[0][0], exact[1][0], exact[2][0])),
                                             Math.Max(at.DistanceTo(round.Surface.EvalD0(a.X, a.Y)), at.DistanceTo(beside.Value(b.X, b.Y)))));
            }
            if (off <= target || (spans == 256 && off <= 0.1 * Tolerance))
            {
                Edge edge = EdgeBetween(builder, round, curve, Tolerance);
                builder.UpdateEdge(edge, onEnd, end.Beside, Tolerance);
                builder.UpdateEdge(edge, onRound, face, Tolerance);
                return Finished(builder, edge);
            }
            if (!double.IsFinite(off))
            {
                break;
            }
        }
        throw new NotBuiltException(string.Create(CultureInfo.InvariantCulture, $"its end on the cylinder it runs into couldn't be fitted closely enough (it came within {off:G3})"));
    }

    // The poles of the B-spline of degree 5 with three equal knots at each join, evenly spaced, that has these values and first two derivatives at them
    private static double[] Quintic(double[][] nodes)
    {
        int spans = nodes.Length - 1;
        double h = 1.0 / spans;
        double After(int k, int which) => which switch
        {
            0 => nodes[k][0],
            1 => nodes[k][0] + h * nodes[k][1] / 5,
            _ => nodes[k][0] + 2 * h * nodes[k][1] / 5 + h * h * nodes[k][2] / 20,
        };
        double Before(int k, int which) => which switch
        {
            0 => nodes[k][0],
            1 => nodes[k][0] - h * nodes[k][1] / 5,
            _ => nodes[k][0] - 2 * h * nodes[k][1] / 5 + h * h * nodes[k][2] / 20,
        };
        var poles = new List<double> { After(0, 0), After(0, 1), After(0, 2) };
        for (int k = 1; k < spans; k++)
        {
            poles.Add(Before(k, 2));
            poles.Add(2 * Before(k, 1) - Before(k, 2));
            poles.Add(After(k, 2));
        }
        poles.AddRange([Before(spans, 2), Before(spans, 1), Before(spans, 0)]);
        return [.. poles];
    }

    // Nothing else of the solid in the lens between the circular round and the new one, or touching the new face: what makes the one solid the other with the lens
    // taken off or added. Of the solid given too: near its contacts the section leaves on what the arc takes off, and a hole that lay there, which the circular round
    // took off whole, would be filled (an inside corner's boss, taken away)
    private static void ClearLens(Shape given, Shape result, Neighbours neighbours, CurvatureRound round, Face now)
    {
        Shape owner = result.AllSolids().Select(static s => (Shape)s).FirstOrDefault(s => s.AllFaces().Any(f => f.IsSame(now)));
        if (owner.IsDefault)
        {
            throw new NotBuiltException("its face isn't a solid's");
        }
        var edges = neighbours.Edges(now);
        Face Across(Edge edge) => neighbours.Faces(edge).First(f => !f.IsSame(now));
        var sides = new List<Face>();
        var ends = new List<(Edge Edge, Face Face)>();
        foreach (Edge edge in edges)
        {
            if (neighbours.Faces(edge).All(f => f.IsSame(now)))
            {
                continue;
            }
            if (round.Ends.Any(e => ReferenceEquals(Tool.Curve(e.Made, out _, out _), Tool.Curve(edge, out _, out _))))
            {
                ends.Add((edge, Across(edge)));
            }
            else
            {
                sides.Add(Across(edge));
            }
        }
        if (sides.Count != 2 || ends.Count != round.Ends.Length || sides[0].IsSame(sides[1]))
        {
            throw new NotBuiltException("the faces about the round aren't two sides and its ends");
        }
        var corners = new HashSet<Shape>(now.AllVertices().Select(static v => (Shape)v), ShapeHasher.Instance);
        BoundingBox lens = now.BoundsOrThrow(optimal: false).Union(round.Old.BoundsOrThrow(optimal: false));
        Point2D[] outline = LensOutline(round);
        (double low, double high) = round.Ends.Length == 0 ? (0, 2 * Math.PI)
            : (outline.Min(p => Finite(round.Extent(p).Low, round.Extent(round.Section.Contact(0)).Low)), outline.Max(p => Finite(round.Extent(p).High, round.Extent(round.Section.Contact(0)).High)));
        static double Finite(double v, double otherwise) => double.IsFinite(v) ? v : otherwise;
        Placement toRound = Placement.FromFrame(new Frame3D(round.Origin, new Direction3D(round.Run), new Direction3D(round.X))).Inverted();
        BoundingBox space = outline.SelectMany(p => Enumerable.Range(0, 9).Select(k => round.At(p, low + (high - low) * k / 8)))
            .Select(p => new Vector3D(round.Origin, p)).Select(v => new Point3D(v.Dot(round.X), v.Dot(round.Run.Cross(round.X)), v.Dot(round.Run)))
            .Aggregate(BoundingBox.Empty, static (b, p) => b.Including(p));

        foreach (Face face in owner.AllFaces())
        {
            Cancellation.ThrowIfRequested();
            if (face.IsSame(now) || sides.Any(s => s.IsSame(face)) || ends.Any(e => e.Face.IsSame(face)))
            {
                continue;
            }
            if (face.AllVertices().Any(v => corners.Contains(v)))
            {
                throw new NotBuiltException("another face meets the round at a corner");
            }
            BoundingBox box = face.BoundsOrThrow(optimal: false);
            if (box.IsEmpty || lens.IsEmpty || !box.Intersects(lens))
            {
                continue;
            }
            // On an inside edge the lens is partly beyond the circular solid. A face that meets the one the round ends on is at no distance from it, and could come
            // in there by the lens's end and go out again. Touching neither the new face nor the circular one it would cross that end in a closed loop, or an edge
            // of its own would go in and out: a flat face with straight edges can do neither
            if (!round.Convex && ends.Any(e => face.AllVertices().Any(v => e.Face.AllVertices().Any(w => w.IsSame(v)))) && MayEnter(face))
            {
                throw new NotBuiltException("whether a curved face beside the one the round ends on reaches into the round's space couldn't be told");
            }
            if (face.AllEdges().Any(e => !Tool.Degenerated(e) && InLens(e)) || Reaches(now, face) || ends.Any(e => !face.AllVertices().Any(v => e.Face.AllVertices().Any(w => w.IsSame(v))) && Reaches(e.Face, face)))
            {
                throw new NotBuiltException(NearBy(face));
            }
        }

        // The solid given: its own faces beside the round and at its ends are the same surfaces
        HashSet<(Surface, Placement)> own = [.. round.Beside.Concat(round.Ends.Select(static e => e.Beside)).Select(Lying)];
        foreach (Face face in given.AllFaces())
        {
            Cancellation.ThrowIfRequested();
            BoundingBox box = face.BoundsOrThrow(optimal: false);
            if (own.Contains(Lying(face)) || box.IsEmpty || !box.Intersects(lens))
            {
                continue;
            }
            if (face.AllEdges().Any(e => !Tool.Degenerated(e) && InLens(e)) || Reaches(now, face))
            {
                throw new NotBuiltException(NearBy(face));
            }
        }

        // An end face's other edges clear of the round's new end, but for those that leave its corners along the faces beside the edge
        foreach ((Edge end, Face face) in ends)
        {
            foreach (Edge edge in neighbours.Edges(face))
            {
                // The round's other end may lie on the same face; that the two don't reach each other is told along the round
                if (ends.Any(e => e.Edge.IsSame(edge)) || Tool.Degenerated(edge))
                {
                    continue;
                }
                if (edge.AllVertices().Any(v => corners.Contains(v)))
                {
                    if (!neighbours.Faces(edge).Any(f => sides.Any(s => s.IsSame(f))))
                    {
                        throw new NotBuiltException("an edge of the face the round ends on meets it at a corner");
                    }
                    continue;
                }
                if (InLens(edge) || Reaches(end, edge))
                {
                    throw new NotBuiltException(NearBy(face));
                }
            }
        }

        // Told by boxes along the round, not the world's axes, so that turning the part changes nothing
        bool MayEnter(Face face) =>
            (new FaceSurfaceAdaptor(face, false).GetType() != SurfaceKind.Plane && Meets(face))
            || face.AllEdges().Any(e => !Tool.Degenerated(e) && new EdgeCurveAdaptor(e).GetType() != CurveKind.Line && !ends.Any(f => f.Face.AllEdges().Any(g => g.IsSame(e))) && Meets(e));

        bool Meets(Shape shape)
        {
            BoundingBox box = shape.Moved(toRound).BoundsOrThrow(optimal: true);
            return !box.IsEmpty && box.Minimum.X < space.Maximum.X && box.Maximum.X > space.Minimum.X && box.Minimum.Y < space.Maximum.Y && box.Maximum.Y > space.Minimum.Y
                   && box.Minimum.Z < space.Maximum.Z && box.Maximum.Z > space.Minimum.Z;
        }

        bool InLens(Edge edge)
        {
            var curve = new EdgeCurveAdaptor(edge);
            for (int k = 0; k <= 4; k++)
            {
                (Point2D p, double along) = round.Place(curve.Value(curve.FirstParameter() + (curve.LastParameter() - curve.FirstParameter()) * k / 4));
                if (along > low - Tolerance && along < high + Tolerance && Within(outline, p))
                {
                    return true;
                }
            }
            return false;
        }

        string NearBy(Face face) => $"something else of the part, at {LocalFrame.Said(Tool.Pnt(face.AllVertices() is [var v, ..] ? v : now.AllVertices()[0]), "G6")}, is within the space between the circular round and this one, or touches this one";

        static bool Reaches(Shape one, Shape other)
        {
            var distance = new DistanceShapeShape(one, other);
            return !distance.IsDone || !(distance.Value() > Tolerance);
        }
    }

    private static (Surface, Placement) Lying(Face face) => (Tool.Surface(face, out Placement at)!, at);

    // Round the lens in the section's plane: the section out and the arc back
    private static Point2D[] LensOutline(CurvatureRound round) =>
        [.. Enumerable.Range(0, 65).Select(k => round.Section.At(k / 64.0).At), .. Enumerable.Range(0, 65).Select(k => ArcAt(round.Section, 1 - k / 64.0).At)];

    private static bool Within(Point2D[] outline, Point2D p)
    {
        bool within = false;
        for (int i = 0, j = outline.Length - 1; i < outline.Length; j = i++)
        {
            Point2D a = outline[i], b = outline[j];
            if (a.Y > p.Y != b.Y > p.Y && p.X < (b.X - a.X) * (p.Y - a.Y) / (b.Y - a.Y) + a.X)
            {
                within = !within;
            }
        }
        return within;
    }

    // The ball's arc from the first contact to the second, evenly
    private static (Point2D At, Vector2D First) ArcAt(CurvatureSection section, double t)
    {
        Point2D c = section.Centre;
        Vector2D a = new(c, section.Contact(0)), b = new(c, section.Contact(1));
        double sweep = Math.Atan2(a.X * b.Y - a.Y * b.X, a.Dot(b)), cos = Math.Cos(sweep * t), sin = Math.Sin(sweep * t);
        var at = new Vector2D(a.X * cos - a.Y * sin, a.X * sin + a.Y * cos);
        return (new Point2D(c.X + at.X, c.Y + at.Y), new Vector2D(-at.Y * sweep, at.X * sweep));
    }

    // What the solid gains by the lens: the round's run over each point between the arc and the section, integrated over the segments between the two at one parameter,
    // each counted by the way it crosses
    private static double LensVolume(CurvatureRound round)
    {
        CurvatureSection section = round.Section;
        (Point2D m, Vector2D along) = ArcAt(section, 0.5);
        double inwards = Math.Sign(along.X * (section.Centre.Y - m.Y) - along.Y * (section.Centre.X - m.X));
        double grown = CurvatureSection.Quadrature.Over(0, 1, 24, t =>
        {
            (Point2D a, Vector2D a1) = ArcAt(section, t);
            (Point2D s, Vector2D s1, _) = section.At(t);
            Vector2D across = new(a, s);
            return CurvatureSection.Quadrature.Over(0, 1, 1, l =>
            {
                Vector2D ahead = a1 + (s1 - a1) * l;
                var p = new Point2D(a.X + l * across.X, a.Y + l * across.Y);
                (double low, double high) = round.Extent(p);
                return (ahead.X * across.Y - ahead.Y * across.X) * (high - low) * (round.Turned ? p.X : 1);
            });
        });
        return (round.Convex ? -1 : 1) * inwards * grown;
    }

    // The size of the round, for its lens's figures to be small against
    private static double LensScale(CurvatureRound round)
    {
        Point2D a = round.Section.Contact(0), b = round.Section.Contact(1);
        double base2 = a.DistanceTo(b) * a.DistanceTo(b);
        (double low, double high) = round.Extent(a);
        return base2 * (high - low) * (round.Turned ? round.Section.Centre.X : 1);
    }

    // How much more the one solid holds than the other, by the faces that differ. A face only beside a contact line, and ending no round, has the same bounds in
    // both, and is left out
    private static double VolumeApart(Shape one, Shape other, List<CurvatureRound> rounds)
    {
        HashSet<(Surface, Placement)> beside = [.. rounds.SelectMany(static r => r.Beside).Select(Lying)];
        beside.ExceptWith(rounds.SelectMany(static r => r.Ends).Select(static e => Lying(e.Beside)));
        bool Counts(Face face) => !beside.Contains(Lying(face));
        var ones = new HashSet<Shape>(one.AllFaces().Select(static f => (Shape)f), ShapeHasher.Instance);
        var others = new HashSet<Shape>(other.AllFaces().Select(static f => (Shape)f), ShapeHasher.Instance);
        Face[] apart = [.. one.AllFaces().Where(f => !others.Contains(f) && Counts(f)), .. other.AllFaces().Where(f => !ones.Contains(f) && Counts(f)).Select(static f => ShapeCasts.Face(f.Reversed()))];
        var builder = new BrepBuilder();
        Compound all = default;
        builder.MakeCompound(ref all);
        foreach (Face face in apart)
        {
            builder.Add(all, face);
        }
        Point3D about = Tool.Pnt(apart.MinBy(static f => f.BoundsOrThrow(optimal: false).Size.Magnitude).AllVertices()[0]);
        return Kerf.Engine.Measurement.MassPropertiesBuilder.VolumeAbout(all, about, 1e-10);
    }

    // The round's face as built, against its section by its definition: how far off, its edges among it, and how far its curvature across the joins is from the
    // faces' own
    private static (double Off, double Bend) MeasuredRound(Neighbours neighbours, CurvatureRound round, Face now)
    {
        double off = 0, bend = 0;
        Surface surface = Tool.Surface(now)!;
        for (int i = 0; i <= 48; i++)
        {
            Point2D p = round.Section.Defined(i / 48.0);
            (double low, double high) = round.Extent(p);
            for (int k = 0; k <= 4; k++)
            {
                double along = low + (high - low) * k / 4;
                Point3D at = round.Turned ? surface.EvalD0(along, i / 48.0) : surface.EvalD0(i / 48.0, along);
                off = Math.Max(off, at.DistanceTo(round.At(p, along)));
            }
        }
        foreach (Edge edge in neighbours.Edges(now))
        {
            Curve3D curve = Tool.Curve(edge, out double first, out double last)!;
            foreach (Face face in neighbours.Faces(edge))
            {
                Surface on = Tool.Surface(face)!;
                Curve2D place = Tool.CurveOnSurface(edge, face, out _, out _) ?? throw new NotBuiltException("an edge of the round has no curve on a face beside it");
                for (int k = 0; k <= 32; k++)
                {
                    double t = first + (last - first) * k / 32;
                    Point2D uv = place.EvalD0(t);
                    off = Math.Max(off, curve.EvalD0(t).DistanceTo(on.EvalD0(uv.X, uv.Y)));
                }
            }

            // Across a contact line, square to it
            int side = Array.FindIndex(round.NewContacts, c => ReferenceEquals(Tool.Curve(c, out _, out _), curve) && new[] { first, last }.All(t =>
                round.Place(curve.EvalD0(t)).P.DistanceTo(round.Section.Contact(Array.IndexOf(round.NewContacts, c))) < 1e-6 * Math.Max(1, round.Section.Radius)));
            if (side < 0)
            {
                continue;
            }
            Face beside = neighbours.Faces(edge).First(f => !f.IsSame(now));
            Surface other = Tool.Surface(beside)!;
            Curve2D onOther = Tool.CurveOnSurface(edge, beside, out _, out _)!, onNow = Tool.CurveOnSurface(edge, now, out _, out _)!;
            for (int k = 0; k <= 8; k++)
            {
                double t = first + (last - first) * k / 8;
                (Point2D p, double along) = round.Place(curve.EvalD0(t));
                Vector3D across = round.Direction(round.Section.Leaving(side), along), up = round.Direction(new Vector2D(p, round.Section.Centre), along);
                (double k1, Vector3D n1) = Bending(surface, onNow.EvalD0(t), across, up);
                (double k2, Vector3D n2) = Bending(other, onOther.EvalD0(t), across, up);
                if (!(n1.Cross(n2).Magnitude <= 1e-7))
                {
                    throw new NotBuiltException("it meets a face beside the edge at an angle", offRound: true);
                }
                bend = Math.Max(bend, Math.Abs(k1 - k2));
            }
        }
        return (off, bend);
    }

    // A surface's normal curvature at a place in a direction, towards a side, and its unit normal on that side
    private static (double Curvature, Vector3D Normal) Bending(Surface surface, Point2D at, Vector3D direction, Vector3D towards)
    {
        surface.D2(at.X, at.Y, out _, out Vector3D du, out Vector3D dv, out Vector3D duu, out Vector3D dvv, out Vector3D duv);
        Vector3D n = du.Cross(dv);
        n *= (n.Dot(towards) < 0 ? -1 : 1) / n.Magnitude;
        double e = du.Dot(du), f = du.Dot(dv), g = dv.Dot(dv), det = e * g - f * f, p = direction.Dot(du), q = direction.Dot(dv);
        double a = (p * g - q * f) / det, b = (q * e - p * f) / det;
        double first = a * a * e + 2 * a * b * f + b * b * g;
        return ((a * a * duu.Dot(n) + 2 * a * b * duv.Dot(n) + b * b * dvv.Dot(n)) / first, n);
    }
}
