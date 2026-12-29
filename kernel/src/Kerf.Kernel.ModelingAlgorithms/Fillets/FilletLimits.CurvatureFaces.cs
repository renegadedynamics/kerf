// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Construction;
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
                Point2D[] across = [.. Enumerable.Range(0, 65).Select(k => section.At(k / 64.0).At)];
                double[] low = [.. across.Select(p => round.Extent(p).Low)], high = [.. across.Select(p => round.Extent(p).High)];
                // What lies between the places tried is allowed for by the second difference of what is measured, the gap itself
                double[] run = [.. low.Zip(high, static (a, b) => b - a)];
                bool clear = run.All(e => e > 10 * Tolerance + Between(run));
                for (int i = 0; i < 2; i++)
                {
                    if (round.Ends[i].Other is { } again)
                    {
                        // Where a line along the edge meets the cylinder again lies on one side of where it is ended, all along the section (they are the two roots, in
                        // one order): off the round, or past its other end, or at it all along, where both ends are on one cylinder
                        double[] other = [.. across.Select(again)], own = i == 0 ? low : high, far = i == 0 ? high : low;
                        double outwards = i == 0 ? -1 : 1;
                        double[] past = [.. far.Zip(other, (a, b) => (a - b) * outwards)];
                        clear &= other.Zip(own).All(e => (e.First - e.Second) * outwards >= -10 * Tolerance) || past.All(e => e >= Between(past) - 10 * Tolerance);
                    }
                }
                if (!clear)
                {
                    throw new NotBuiltException("the face the round ends on meets it more than once, or nearly");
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
    private static void ClearLens(Shape given, Face[] gone, Shape result, Neighbours neighbours, CurvatureRound round, Face now, Edge asked)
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
        Shape[] lens = Lens(round);
        // All of it measured about the round's own origin
        Placement home = round.Home;
        Shape made = now.Moved(home);
        (double from, double to) = Furthest(round, [.. Enumerable.Range(0, 65).Select(k => round.Section.At(k / 64.0).At)], [.. Enumerable.Range(0, 65).Select(k => ArcAt(round.Section, k / 64.0).At)]);
        Func<Shape, bool> apart = Stretches(round, from, to, 0, [.. Enumerable.Range(0, 257).Select(k => ArcAt(round.Section, k / 256.0).At)]);
        BoundingBox? around = lens.Append(round.Old.Moved(home)).Select(static s => Held(s)).Aggregate(Held(made), static (a, b) => b is { } one ? a?.Union(one) : null);

        // Whether any of a shape is in the lens or on it, or touches the new face. The boxes only pass over what they part; what they don't is measured, whatever its
        // kind: a face may lie in the lens whole, as a void's or a pocket's floor does, run through it from end to end, or come in by an end
        bool InTheWay(Shape shape)
        {
            Shape there = shape.Moved(home);
            return !(Held(there) is { } box && around is { } all && !box.Intersects(all.Enlarged(2 * Tolerance))) && !apart(there) && (lens.Any(l => Reaches(l, there)) || Reaches(made, there));
        }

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
            if (InTheWay(face))
            {
                throw new NotBuiltException(NearBy(face));
            }
        }

        // The solid given: its own faces beside the round and at its ends are the same surfaces
        HashSet<(Surface, Placement)> own = [.. round.Beside.Concat(round.Ends.Select(static e => e.Beside)).Select(Lying)];
        // Another solid's faces are ClearFill's to judge: what matters of it is whether it stands in the space filled, and it may touch the part, and the round's end
        var elsewhere = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (Shape solid in given.AllSolids().Select(static s => (Shape)s).OrderBy(s => s.AllEdges().Any(e => e.IsSame(asked))))
        {
            if (solid.AllEdges().Any(e => e.IsSame(asked)))
            {
                elsewhere.ExceptWith(solid.AllFaces().Select(static f => (Shape)f));
            }
            else
            {
                elsewhere.UnionWith(solid.AllFaces().Select(static f => (Shape)f));
            }
        }
        // Only those gone from the circular solid altogether: of one that is still there in part, what went was cut off either at this round, where what is left would
        // touch the lens, or at another round asked with it, which has a say of its own (the inside and the outside round of a thin bend)
        foreach (Face face in gone)
        {
            Cancellation.ThrowIfRequested();
            if (elsewhere.Contains(face))
            {
                continue;
            }
            if (!own.Contains(Lying(face)) && InTheWay(face))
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
                if (InTheWay(edge) || (!apart(edge.Moved(home)) && Reaches(end.Moved(home), edge.Moved(home))))
                {
                    throw new NotBuiltException(NearBy(face));
                }
            }
        }

        string NearBy(Face face) => $"something else of the part, at {LocalFrame.Said(Tool.Pnt(face.AllVertices() is [var v, ..] ? v : now.AllVertices()[0]), "G6")}, is in or near the space between the circular round and this one, or touches this one";

    }

    // The box known to hold the shape, its tolerances included: none where it fell back to a coarser one, was only measured from a mesh, or is empty or endless. What has
    // none is never passed over
    private static BoundingBox? Held(Shape shape) =>
        shape.CheckedBounds(optimal: false) is { Kind: ShapeBoxKind.Known } known && known.Box is { IsEmpty: false, IsInfinite: false } box ? box : null;

    // Whether a shape, about the round's own origin, is apart from the space between the section and other curves from the one contact to the other (the arc; or the sides by
    // way of the edge), and from the section's own surface, told without a search: the space is cut along the section into short stretches, each the straight lines between
    // the two at one share of their ways, boxed in the section's plane with what lies between the places tried allowed for, and the shape's own box
    // is taken along the section's axes, or about the round's axis by how near and how far from it the box is; past an end it is taken by the end's own plane, the space
    // ending that far, drawn in by so much from what stands there. About the axis every line of a turned space is as near as every
    // other, and the search for the nearest point can't be shown to have ended
    private static Func<Shape, bool> Stretches(CurvatureRound round, double low, double high, double drawn, params Point2D[][] others)
    {
        // The others end on, each at the next one's first place
        Point2D[] other = [.. others[0], .. others.Skip(1).SelectMany(static c => c.Skip(1))];
        int steps = other.Length - 1;
        Point2D[] own = [.. Enumerable.Range(0, steps + 1).Select(k => round.Section.At((double)k / steps).At)];
        double beside = 2 * Tolerance + others.Append(own).Max(static c => Math.Max(Between([.. c.Select(static p => p.X)]), Between([.. c.Select(static p => p.Y)])));
        // About an axis an end's plane parts the space from what lies past it where the round goes no further than half way
        double nearest = Math.Max(0, others.Append(own).Min(static c => c.Min(static p => p.X)) - beside), off = round.Turned ? nearest * Math.Sin(drawn) : 0;
        bool planes = round.Turned && round.Ends.Length > 0 && high - low + 2 * drawn <= Math.PI + 1e-12;
        Placement Laid(double angle) =>
            Placement.FromFrame(new Frame3D(Point3D.Origin, new Direction3D(round.Run), new Direction3D(round.X * Math.Cos(angle) + round.Run.Cross(round.X) * Math.Sin(angle)))).Inverted();
        Placement laid = Laid(0), first = Laid(low - drawn), last = Laid(high + drawn);
        double up = Math.Sign(round.Y.Dot(round.Turned ? round.Run : round.Run.Cross(round.X)));
        Point3D within = round.Near(own[steps / 2], (low + high) / 2);
        return Apart;

        // Where the shape's own box doesn't tell: a face of revolution about the round's axis by its outline in the section's plane, and a solid by its faces, one place of the
        // space being outside it
        bool Apart(Shape shape) => ByBox(shape) || shape.Type switch
        {
            ShapeKind.Face => round.Turned && RingOutline(round, ShapeCasts.Face(shape)) is { } pieces && pieces.All(b => Clear(b.X0, b.X1, b.Y0, b.Y1)),
            ShapeKind.Solid => shape.AllFaces().All(f => Apart(f)) && shape.ClassifyPoint(within) is { Diagnostics.Length: 0 } at && at.TryGetValue(out Containment where) && where == Containment.Out,
            _ => false,
        };

        bool ByBox(Shape shape)
        {
            if (Held(shape.Moved(laid)) is not { } box)
            {
                return false;
            }
            Point3D a = box.Minimum, b = box.Maximum;
            if (!round.Turned && (b.Z < low - 2 * Tolerance || a.Z > high + 2 * Tolerance))
            {
                return true;
            }
            if (planes && ((Held(shape.Moved(first)) is { } before && before.Maximum.Y < off - 2 * Tolerance) || (Held(shape.Moved(last)) is { } after && after.Minimum.Y > 2 * Tolerance - off)))
            {
                return true;
            }
            static double Nearest(double from, double to) => Math.Max(0, Math.Max(from, -to));
            (double x0, double x1) = round.Turned
                ? (double.Hypot(Nearest(a.X, b.X), Nearest(a.Y, b.Y)), double.Hypot(Math.Max(-a.X, b.X), Math.Max(-a.Y, b.Y)))
                : (a.X, b.X);
            (double y0, double y1) = round.Turned ? (a.Z, b.Z) : (a.Y, b.Y);
            return up > 0 ? Clear(x0, x1, y0, y1) : Clear(x0, x1, -y1, -y0);
        }

        // Whether this box of the section's plane is clear of every stretch
        bool Clear(double x0, double x1, double y0, double y1)
        {
            for (int k = 0; k < steps; k++)
            {
                Point2D p = other[k], q = other[k + 1], m = own[k], n = own[k + 1];
                bool clear = Math.Min(Math.Min(p.X, q.X), Math.Min(m.X, n.X)) - beside > x1 || Math.Max(Math.Max(p.X, q.X), Math.Max(m.X, n.X)) + beside < x0
                    || Math.Min(Math.Min(p.Y, q.Y), Math.Min(m.Y, n.Y)) - beside > y1 || Math.Max(Math.Max(p.Y, q.Y), Math.Max(m.Y, n.Y)) + beside < y0;
                if (!clear)
                {
                    return false;
                }
            }
            return true;
        }
    }

    // A face of revolution about the round's axis as boxes, in the section's plane, that hold its surface's outline over the face's own range, its tolerances and what lies
    // between the places tried allowed for; none for any other face. About the axis the box of a ring holds the hole in it too
    private static (double X0, double X1, double Y0, double Y1)[]? RingOutline(CurvatureRound round, Face face)
    {
        var surface = new FaceSurfaceAdaptor(face, false);
        CoordinateSystem? about = surface.GetType() switch
        {
            SurfaceKind.Cylinder => surface.Cylinder().CoordinateSystem,
            SurfaceKind.Cone => surface.Cone().CoordinateSystem,
            SurfaceKind.Sphere => surface.Sphere().CoordinateSystem,
            SurfaceKind.Torus => surface.Torus().CoordinateSystem,
            _ => null,
        };
        Axis3D axis = default;
        if (about is { } frame)
        {
            axis = new Axis3D(frame.Origin, frame.ZDirection);
        }
        else if (surface.GetType() == SurfaceKind.SurfaceOfRevolution)
        {
            axis = surface.AxeOfRevolution();
        }
        else
        {
            return null;
        }
        if (Held(face) is not { } box)
        {
            return null;
        }
        // How far the face's axis is from the round's, as far as the face goes
        Vector3D from = new(Point3D.Origin, axis.Origin);
        double drift = from.Cross(round.Run).Magnitude + new Vector3D(axis.Direction).Cross(round.Run).Magnitude * (box.Size.Magnitude + axis.Origin.DistanceTo(box.Center));
        Kerf.Engine.Topology.Tools.BrepTools.UVBounds(face, out _, out _, out double v0, out double v1);
        if (!(drift < Tolerance) || !(v1 > v0) || !double.IsFinite(v1 - v0) || !(v1 - v0 < 1e50))
        {
            return null;
        }
        double wide = 1e-6 * (v1 - v0);
        (v0, v1) = surface.GetType() == SurfaceKind.SurfaceOfRevolution ? (Math.Max(v0 - wide, surface.FirstVParameter()), Math.Min(v1 + wide, surface.LastVParameter())) : (v0 - wide, v1 + wide);
        const int steps = 128;
        double[] x = new double[steps + 1], y = new double[steps + 1];
        for (int k = 0; k <= steps; k++)
        {
            Vector3D at = new(Point3D.Origin, surface.Value(0, v0 + (v1 - v0) * k / steps));
            y[k] = at.Dot(round.Y);
            x[k] = (at - round.Y * y[k]).Magnitude;
        }
        double loose = face.AllEdges().Select(static e => Tool.Tolerance(e)).Concat(face.AllVertices().Select(static v => Tool.Tolerance(v))).Append(Tool.Tolerance(face)).Max();
        double beside = loose + drift + Math.Max(Between(x), Between(y));
        return [.. Enumerable.Range(0, steps).Select(k => (Math.Min(x[k], x[k + 1]) - beside, Math.Max(x[k], x[k + 1]) + beside, Math.Min(y[k], y[k + 1]) - beside, Math.Max(y[k], y[k + 1]) + beside))];
    }

    // Whether two shapes come within the tolerance of each other, or can't be shown not to: a distance is only as good as its proof, and near a thin space a vertex
    // may be inside it and not told so. Their boxes first: they hold the shapes whole, and most pairs lie well apart
    private static bool Reaches(Shape one, Shape other)
    {
        if (Held(one) is { } first && Held(other) is { } second && !first.Enlarged(2 * Tolerance).Intersects(second))
        {
            return false;
        }
        Result<DistanceResult> distance = one.Distance(other);
        if (!distance.TryGetValue(out DistanceResult? found) || found.IsInside)
        {
            return true;
        }
        double least = found.Value;
        foreach (Diagnostic warning in distance.Diagnostics.Where(static d => d.Severity != Severity.Info))
        {
            // A distance not proved the least carries the bound that is proved, 0 where one may be inside the other; anything else said counts against it
            if (warning.Code != MeasurementDiagnostics.DistanceUnproven || !warning.TryGetValue("lower", out double lower) || !(lower <= found.Value))
            {
                return true;
            }
            least = Math.Min(least, lower);
        }
        return !(least - found.Uncertainty > Tolerance);
    }

    // An inside edge's round fills the space between it and the two faces. Another solid of a compound that stands in it, wholly or partly, would lie within this one
    // from then on, with nothing in either solid to show it. The space is bounded by the section and the sides themselves, and its ends drawn in by six times the tolerance,
    // so that a solid that only touches the part where the round ends isn't in it; where the end isn't square to the edge the space is taken to the furthest of the end
    private static void ClearFill(Shape result, CurvatureRound round, Face now, Edge edge)
    {
        if (round.Convex)
        {
            return;
        }
        Shape[] others = [.. result.AllSolids().Select(static s => (Shape)s).Where(s => !s.AllFaces().Any(f => f.IsSame(now)))];
        if (others.Length == 0)
        {
            return;
        }
        var curve = new EdgeCurveAdaptor(edge);
        Point2D corner = round.Place(curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2)).P;
        Point2D[][] outline = [Side(0), [.. Enumerable.Range(0, 65).Select(k => round.Section.At(k / 64.0).At)], Side(1)];
        (double low, double high) = Furthest(round, outline);
        double inset = round.Ends.Length == 0 ? 0 : 6 * Tolerance / (round.Turned ? outline.Min(static c => c.Min(static p => p.X)) : 1);
        if (!double.IsFinite(low) || !double.IsFinite(high) || !double.IsFinite(inset) || !(high - low > 2 * inset))
        {
            throw new NotBuiltException("the space the round fills couldn't be told, and the part has other solids");
        }
        (low, high) = (low + inset, high - inset);
        Edge section = new Kerf.Engine.Construction.Api.MakeEdge(Profile(round, low)).Edge();
        Vertex at = new Kerf.Engine.Construction.Api.MakeVertex(round.Near(corner, low)).Vertex();
        var wire = new Kerf.Engine.Construction.Api.MakeWire();
        wire.Add(EdgeOf(0, Exploration.FirstVertex(section)));
        wire.Add(section);
        wire.Add(EdgeOf(1, Exploration.LastVertex(section)));
        // The area, or its moment about the axis, swept from the corner round the outline: nothing by a straight side
        double area = Passed(0) + Over(t => (round.Section.At(t).At, round.Section.At(t).First)) - Passed(1);
        Shape space = Sound(round, Swept(round, wire.Wire(), low, high), Math.Abs(area) * (high - low));
        Func<Shape, bool> apart = Stretches(round, low, high, inset, [.. Side(0, 128).Reverse()], Side(1, 128));
        foreach (Shape other in others)
        {
            Cancellation.ThrowIfRequested();
            if (!apart(other.Moved(round.Home)) && Reaches(space, other.Moved(round.Home)))
            {
                throw new NotBuiltException($"another solid, at {LocalFrame.Said(Tool.Pnt(other.AllVertices() is [var v, ..] ? v : now.AllVertices()[0]), "G6")}, stands in or near the space the round would fill, or touches the round");
            }
        }

        // From the edge to a contact, along a side
        Point2D[] Side(int which, int steps = 32)
        {
            CurvatureSection.Side side = round.Section.SideOf(which);
            Point2D contact = round.Section.Contact(which);
            Vector2D to = new(corner, contact);
            return [.. Enumerable.Range(0, steps + 1).Select(k => side.IsArc ? Turned(side, contact, (double)k / steps) : new Point2D(corner.X + to.X * k / steps, corner.Y + to.Y * k / steps))];
        }

        Point2D Turned(CurvatureSection.Side side, Point2D contact, double part)
        {
            Vector2D a = new(side.Centre, corner), b = new(side.Centre, contact);
            double sweep = Math.Atan2(a.X * b.Y - a.Y * b.X, a.Dot(b)), cos = Math.Cos(sweep * part), sin = Math.Sin(sweep * part);
            return new Point2D(side.Centre.X + a.X * cos - a.Y * sin, side.Centre.Y + a.X * sin + a.Y * cos);
        }

        // The same as an edge of the outline
        Edge EdgeOf(int which, Vertex contact)
        {
            CurvatureSection.Side side = round.Section.SideOf(which);
            if (!side.IsArc)
            {
                return new Kerf.Engine.Construction.Api.MakeEdge(at, contact).Edge();
            }
            Point3D centre = round.Near(side.Centre, low);
            Vector3D from = new(centre, round.Near(corner, low)), to = new(centre, round.Near(round.Section.Contact(which), low));
            return new Kerf.Engine.Construction.Api.MakeEdge(new Circle3D(new Frame3D(centre, new Direction3D(from.Cross(to)), new Direction3D(from)), side.Radius), at, contact).Edge();
        }

        double Over(Func<double, (Point2D At, Vector2D First)> curve) => CurvatureSection.Quadrature.Over(0, 1, 24, t =>
        {
            (Point2D p, Vector2D along) = curve(t);
            Vector2D q = new(corner, p);
            return (q.X * along.Y - q.Y * along.X) * (round.Turned ? corner.X + 2 * q.X / 3 : 1) / 2;
        });

        // Along a side from the corner to its contact
        double Passed(int which)
        {
            CurvatureSection.Side side = round.Section.SideOf(which);
            if (!side.IsArc)
            {
                return 0;
            }
            Vector2D a = new(side.Centre, corner), b = new(side.Centre, round.Section.Contact(which));
            double sweep = Math.Atan2(a.X * b.Y - a.Y * b.X, a.Dot(b));
            return Over(t =>
            {
                Point2D p = Turned(side, round.Section.Contact(which), t);
                return (p, new Vector2D(-(p.Y - side.Centre.Y) * sweep, (p.X - side.Centre.X) * sweep));
            });
        }
    }

    // The space between the arc and the section, swept along the edge: a solid for each stretch between two places where the two meet (at the contacts, and where they
    // cross on the way), bounded by the arc and the section themselves, about the round's own origin (CurvatureRound.Home). Where an end isn't square to the edge it is taken to the furthest of the end
    private static Shape[] Lens(CurvatureRound round)
    {
        CurvatureSection section = round.Section;
        Point2D c = section.Centre;
        double Off(double t) => c.DistanceTo(section.At(t).At) - section.Radius;
        const int steps = 512;
        List<double> meets = [0];
        double last = 0, still = 1e-9 * section.Radius;
        for (int k = 1; k < steps; k++)
        {
            double t = (double)k / steps, off = Off(t);
            if (Math.Abs(off) < still)
            {
                continue;
            }
            if (last != 0 && Math.Sign(off) != Math.Sign(Off(last)))
            {
                double a = last, b = t;
                for (int i = 0; i < 60; i++)
                {
                    double m = (a + b) / 2;
                    (a, b) = Math.Sign(Off(m)) == Math.Sign(off) ? (a, m) : (m, b);
                }
                meets.Add((a + b) / 2);
            }
            last = t;
        }
        meets.Add(1);

        (double low, double high) = Furthest(round, [.. Enumerable.Range(0, 65).Select(k => section.At(k / 64.0).At)], [.. Enumerable.Range(0, 65).Select(k => ArcAt(section, k / 64.0).At)]);
        if (!double.IsFinite(low) || !double.IsFinite(high) || !(high > low))
        {
            throw new NotBuiltException("the space between the circular round and this one couldn't be told");
        }
        BSplineCurve3D profile = Profile(round, low);
        Point3D centre = round.Near(c, low);
        Vector3D from = new(centre, round.Near(section.Contact(0), low)), to = new(centre, round.Near(section.Contact(1), low));
        var ball = new Circle3D(new Frame3D(centre, new Direction3D(from.Cross(to)), new Direction3D(from)), section.Radius);
        return [.. meets.Skip(1).Select((t, i) =>
        {
            var wire = new Kerf.Engine.Construction.Api.MakeWire();
            var one = new Kerf.Engine.Construction.Api.MakeEdge(profile, meets[i], t).Edge();
            wire.Add(one);
            wire.Add(new Kerf.Engine.Construction.Api.MakeEdge(ball, Exploration.FirstVertex(one), Exploration.LastVertex(one)).Edge());
            return Sound(round, Swept(round, wire.Wire(), low, high), Math.Abs(Between(meets[i], t)) * (high - low));
        })];

        // The area between the arc and the section over a stretch, or its moment about the axis: each is swept from the ball's centre
        double Between(double t0, double t1)
        {
            double Weight(double x) => round.Turned ? c.X + 2 * x / 3 : 1;
            double swept = CurvatureSection.Quadrature.Over(t0, t1, 24, t =>
            {
                (Point2D at, Vector2D along, _) = section.At(t);
                Vector2D q = new(c, at);
                return (q.X * along.Y - q.Y * along.X) * Weight(q.X) / 2;
            });
            Vector2D a = new(c, section.At(t0).At), b = new(c, section.At(t1).At);
            double from = Math.Atan2(a.Y, a.X), sweep = Math.Atan2(a.X * b.Y - a.Y * b.X, a.Dot(b)), r = section.Radius;
            return swept - r * r / 2 * (round.Turned ? c.X * sweep + 2 * r * (Math.Sin(from + sweep) - Math.Sin(from)) / 3 : sweep);
        }
    }

    // How far along the round these curves of its section's plane are ended at the furthest. Beside the furthest of the places tried a smooth curve passes it by no more
    // than an eighth of the second difference there: the whole of it is allowed
    private static (double Low, double High) Furthest(CurvatureRound round, params Point2D[][] curves)
    {
        if (round.Ends.Length == 0)
        {
            return (0, 2 * Math.PI);
        }
        double low = double.PositiveInfinity, high = double.NegativeInfinity;
        foreach (Point2D[] curve in curves)
        {
            double[] lows = [.. curve.Select(p => round.Extent(p).Low)], highs = [.. curve.Select(p => round.Extent(p).High)];
            (low, high) = (Math.Min(low, lows.Min() - Beside(lows, lows.Min())), Math.Max(high, highs.Max() + Beside(highs, highs.Max())));
        }
        return (low, high);

        static double Beside(double[] values, double furthest) =>
            Enumerable.Range(0, values.Length).Where(k => values[k] == furthest).Select(k => Second(values, Math.Clamp(k, 1, values.Length - 2))).DefaultIfEmpty(double.NaN).Max();
    }

    private static double Second(double[] values, int k) => Math.Abs(values[k - 1] - 2 * values[k] + values[k + 1]);

    // The largest second difference of values taken evenly
    private static double Between(double[] values)
    {
        double largest = 0;
        for (int k = 1; k < values.Length - 1; k++)
        {
            largest = Math.Max(largest, Second(values, k));
        }
        return largest;
    }

    // A space to measure against is a valid solid of the volume it should have, its inside within
    private static Shape Sound(CurvatureRound round, Shape space, double volume)
    {
        double size = LensScale(round);
        if (space.AllSolids().Length == 1)
        {
            double held = Kerf.Engine.Measurement.MassPropertiesBuilder.VolumeAbout(space, Tool.Pnt(space.AllVertices()[0]), 1e-10, out double reached);
            // The error is a share of a face's own contribution, which may be next to nothing: it need only be one, the volume says the rest
            if (reached >= 0 && double.IsFinite(reached) && Math.Abs(held - volume) <= 1e-6 * size && held > 0 && new Kerf.Engine.Healing.Checks.Analyzer(space).IsValid())
            {
                return space;
            }
        }
        throw new NotBuiltException("the space between the circular round and this one, or what it fills, couldn't be made to measure against");
    }

    // The section itself, that far along, about the round's own origin
    private static BSplineCurve3D Profile(CurvatureRound round, double along)
    {
        CurvatureSection section = round.Section;
        return new BSplineCurve3D([.. section.Poles().Select(p => round.Near(p, along))], [0, 1], [section.Degree + 1, section.Degree + 1], section.Degree, false, section.Weights);
    }

    // The solid this outline in the section's plane sweeps along the round, or about it, about the round's own origin
    private static Shape Swept(CurvatureRound round, Wire outline, double low, double high)
    {
        Vector3D normal = round.Turned ? round.Direction(new Vector2D(1, 0), low).Cross(round.Run) : round.Run;
        Face section = new Kerf.Engine.Construction.Api.MakeFace(new Plane3D(round.Near(round.Section.Contact(0), low), new Direction3D(normal)), outline).Face();
        return !round.Turned ? new Kerf.Engine.Construction.Api.ApiMakePrism(section, round.Run * (high - low)).Shape()
            : high - low >= 2 * Math.PI ? new Kerf.Engine.Construction.Api.ApiMakeRevol(section, new Axis3D(Point3D.Origin, new Direction3D(round.Run))).Shape()
            : new Kerf.Engine.Construction.Api.ApiMakeRevol(section, new Axis3D(Point3D.Origin, new Direction3D(round.Run)), high - low).Shape();
    }

    private static (Surface, Placement) Lying(Face face) => (Tool.Surface(face, out Placement at)!, at);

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
    // both, and is left out. Each face's part is integrated to a share of itself, so the error is that share of the parts' sizes: a small round's volume, between the
    // ends of a large face, comes from two large figures
    private static (double Change, Func<double> Error) VolumeApart(Shape one, Shape other, List<CurvatureRound> rounds)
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
        const double share = 1e-10;
        return (Kerf.Engine.Measurement.MassPropertiesBuilder.VolumeAbout(all, about, share),
            () => apart.Sum(f =>
            {
                double part = Math.Abs(Kerf.Engine.Measurement.MassPropertiesBuilder.VolumeAbout(f, about, share, out double reached));
                return reached is >= 0 and <= 100 * share ? Math.Max(share, reached) * part : double.NaN;
            }));
    }

    // The round's face as built, against its section by its definition: how far off, its edges among it, and how far its curvature across the joins is from the
    // faces' own
    private static (double Off, double Bend) MeasuredRound(Neighbours neighbours, CurvatureRound round, Face now)
    {
        double off = 0, bend = 0;
        var joined = new HashSet<int>();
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
            joined.Add(side);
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
        if (joined.Count != 2)
        {
            throw new NotBuiltException("a line where it meets a face beside the edge couldn't be found, to measure its curvature there", offRound: true);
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
