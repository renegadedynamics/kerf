// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Construction;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Bounds.Computation;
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
                    throw new NotBuiltException("the edge's line meets the cylinder that the round ends on again, on the face or past it, too close to the round to be told apart");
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
        throw new NotBuiltException(end.OffTangent != 0 ? NearlyTangent(end.OffTangent) : string.Create(CultureInfo.InvariantCulture, $"its end on the cylinder it runs into couldn't be fitted closely enough (it came within {off:G3})"));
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
    // Gives the faces of the round's solid that are neither it, nor beside it, nor at its ends
    private static List<Face> ClearLens(Shape given, Face[] gone, Shape result, Neighbours neighbours, CurvatureRound round, Face now, Edge asked)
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
        Func<Shape, bool> apart = Stretches(round, from, to, 0, steps => [[.. Enumerable.Range(0, steps + 1).Select(k => ArcBy(round.Section, (double)k / steps))]]);
        BoundingBox? around = lens.Append(round.Old.Moved(home)).Select(static s => Held(s)).Aggregate(Held(made), static (a, b) => b is { } one ? a?.Union(one) : null);

        // Whether any of a shape is in the lens or on it, or touches the new face. The boxes only pass over what they part; what they don't is measured, whatever its
        // kind: a face may lie in the lens whole, as a void's or a pocket's floor does, run through it from end to end, or come in by an end
        bool InTheWay(Shape shape)
        {
            Shape there = shape.Moved(home);
            return !(Held(there) is { } box && around is { } all && !box.Intersects(all.Enlarged(2 * Tolerance))) && !apart(there) && (lens.Any(l => Reaches(l, there)) || Reaches(made, there));
        }

        var rest = new List<Face>();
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
            rest.Add(face);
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

        return rest;

        string NearBy(Face face) => $"something else of the part, {Kind(face)} at {LocalFrame.Said(Tool.Pnt(face.AllVertices() is [var v, ..] ? v : now.AllVertices()[0]), "G6")}, is in or near the space between the circular round and this one, or touches this one{Unread(face)}";

        static string Kind(Face face) => new FaceSurfaceAdaptor(face, false).GetType() switch
        {
            SurfaceKind.Plane => "a flat face",
            SurfaceKind.Cylinder => "a cylinder's face",
            SurfaceKind.Cone => "a cone's face",
            SurfaceKind.Sphere => "a ball's face",
            SurfaceKind.Torus => "a ring's face",
            _ => "a face",
        };
    }

    // Whether a shape, about the round's own origin, is apart from the space between the section and other curves from the one contact to the other (the arc; or the sides by
    // way of the edge), and from the section's own surface, told without a search: the space is cut along the section into short stretches, each the straight lines between
    // the two at one share of their ways, boxed in the section's plane with what lies between the places tried allowed for, and the shape's own box
    // is taken along the section's axes, or about the round's axis by how near and how far from it the box is; past an end it is taken by the end's own plane, the space
    // ending that far, drawn in by so much from what stands there. About the axis every line of a turned space is as near as every
    // other, and the search for the nearest point can't be shown to have ended
    private static Func<Shape, bool> Stretches(CurvatureRound round, double low, double high, double drawn, Func<int, Point2D[][]> outline)
    {
        Point2D[][] others = outline(256);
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
        (double X0, double X1, double Y0, double Y1)[]? fine = null;
        double up = Math.Sign(round.Y.Dot(round.Turned ? round.Run : round.Run.Cross(round.X)));
        Point3D within = round.Near(own[steps / 2], (low + high) / 2);
        return Apart;

        // Where the shape's own box doesn't tell: a face of revolution about the round's axis by its outline in the section's plane, and a solid by its faces, one place of the
        // space being outside it
        bool Apart(Shape shape) => ByBox(shape) || (shape.Type is ShapeKind.Face or ShapeKind.Edge && PiecesClear(shape.Moved(laid), Beyond, Seen)) || shape.Type switch
        {
            ShapeKind.Face => round.Turned && RingClear(ShapeCasts.Face(shape.Moved(laid)), Level),
            ShapeKind.Solid => shape.AllFaces().All(f => Apart(f)) && Outside(shape),
            _ => false,
        };

        // Whether the space isn't whole inside a solid none of whose faces comes near it. All of it is then on one side, so one place of it does: one past the box proved to hold the
        // solid, or else one the kernel tells, which beside a narrow finger of a face it may not
        bool Outside(Shape solid) =>
            (Held(solid) is { } box && own.Concat(other).Where(static (_, k) => k % 32 == 0).SelectMany(p => new[] { round.Near(p, low), round.Near(p, (low + high) / 2), round.Near(p, high) })
                .Any(p => p.X < box.Minimum.X || p.X > box.Maximum.X || p.Y < box.Minimum.Y || p.Y > box.Maximum.Y || p.Z < box.Minimum.Z || p.Z > box.Maximum.Z))
            || (Bare(solid).ClassifyPoint(within) is { Diagnostics.Length: 0 } at && at.TryGetValue(out Containment where) && where == Containment.Out);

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
            (double x0, double x1) = round.Turned
                ? (double.Hypot(Nearest(a.X, b.X), Nearest(a.Y, b.Y)), double.Hypot(Math.Max(-a.X, b.X), Math.Max(-a.Y, b.Y)))
                : (a.X, b.X);
            (double y0, double y1) = round.Turned ? (a.Z, b.Z) : (a.Y, b.Y);
            return Level(x0, x1, y0, y1);
        }

        // How far apart two places are as the space sees them: in the section's plane, and much less along the edge
        double Seen(Point3D p, Point3D q) => Math.Max(
            round.Turned ? double.Hypot(double.Hypot(p.X, p.Y) - double.Hypot(q.X, q.Y), p.Z - q.Z) : double.Hypot(p.X - q.X, p.Y - q.Y),
            p.DistanceTo(q) / 16);

        // Whether a box, about the round's own axes, is clear of the space
        bool Beyond(Box box)
        {
            box.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
            if (!round.Turned)
            {
                return z1 < low - 2 * Tolerance || z0 > high + 2 * Tolerance || Finely(x0, x1, y0, y1);
            }
            double cx = (x0 + x1) / 2, cy = (y0 + y1) / 2, half = double.Hypot(x1 - x0, y1 - y0) / 2, far = double.Hypot(cx, cy);
            if (round.Ends.Length > 0 && half < far)
            {
                // The angles it takes up about the axis, against those from end to end
                double wide = Math.Asin(half / far) + 2 * Tolerance / (far - half), past = Math.IEEERemainder(Math.Atan2(cy, cx) - wide - high, 2 * Math.PI);
                past += past < 0 ? 2 * Math.PI : 0;
                if (past > 0 && past + 2 * wide + (high - low) < 2 * Math.PI)
                {
                    return true;
                }
            }
            return Finely(double.Hypot(Nearest(x0, x1), Nearest(y0, y1)), double.Hypot(Math.Max(-x0, x1), Math.Max(-y0, y1)), z0, z1);
        }

        bool Finely(double x0, double x1, double y0, double y1)
        {
            if (Level(x0, x1, y0, y1))
            {
                return true;
            }
            fine ??= Fine();
            (y0, y1) = up > 0 ? (y0, y1) : (-y1, -y0);
            return !Meets(1);

            bool Meets(int at)
            {
                (double a0, double a1, double b0, double b1) = fine[at];
                return a0 <= x1 && a1 >= x0 && b0 <= y1 && b1 >= y0 && (2 * at >= fine.Length || Meets(2 * at) || Meets(2 * at + 1));
            }
        }

        // The same stretches made some 0.002 long, each held by the box of its four corners and what lies between two places, and by twos the box of both: the first holds them all
        (double X0, double X1, double Y0, double Y1)[] Fine()
        {
            double length = Enumerable.Range(0, steps).Sum(k => own[k].DistanceTo(own[k + 1]));
            int many = (int)System.Numerics.BitOperations.RoundUpToPowerOf2((uint)Math.Clamp(length / LeastPiece, 256, 1 << 14));
            Point2D[][] parts = outline(many);
            Point2D[] there = [.. parts[0], .. parts.Skip(1).SelectMany(static c => c.Skip(1))], here = [.. Enumerable.Range(0, many + 1).Select(k => round.Section.At((double)k / many).At)];
            double more = 2 * Tolerance + parts.Append(here).Max(static c => Math.Max(Between([.. c.Select(static p => p.X)]), Between([.. c.Select(static p => p.Y)])));
            var tree = new (double X0, double X1, double Y0, double Y1)[2 * many];
            for (int k = 0; k < many; k++)
            {
                Point2D p = there[k], q = there[k + 1], m = here[k], n = here[k + 1];
                tree[many + k] = (Math.Min(Math.Min(p.X, q.X), Math.Min(m.X, n.X)) - more, Math.Max(Math.Max(p.X, q.X), Math.Max(m.X, n.X)) + more,
                    Math.Min(Math.Min(p.Y, q.Y), Math.Min(m.Y, n.Y)) - more, Math.Max(Math.Max(p.Y, q.Y), Math.Max(m.Y, n.Y)) + more);
            }
            for (int at = many - 1; at > 0; at--)
            {
                var (a, b) = (tree[2 * at], tree[2 * at + 1]);
                tree[at] = (Math.Min(a.X0, b.X0), Math.Max(a.X1, b.X1), Math.Min(a.Y0, b.Y0), Math.Max(a.Y1, b.Y1));
            }
            return tree;
        }

        bool Level(double x0, double x1, double y0, double y1) => up > 0 ? Clear(x0, x1, y0, y1) : Clear(x0, x1, -y1, -y0);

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

    // Whether a face of revolution about the axis of z (the round's) is clear in the section's plane, there distance from the axis by height: its outline is halved until every
    // piece's own box is, and each such box is proved to hold its piece: a line's by its ends, an arc's by its ends and its rise, a spline's by its poles. Nothing is told from places
    // tried along it, which a thin ridge would fall between. False too for a face of any other kind, or where a box can't be proved
    private static bool RingClear(Face face, Func<double, double, double, double, bool> clear)
    {
        var surface = new FaceSurfaceAdaptor(face, false);
        SurfaceKind kind = surface.GetType();
        CoordinateSystem? about = kind switch
        {
            SurfaceKind.Cylinder => surface.Cylinder().CoordinateSystem,
            SurfaceKind.Cone => surface.Cone().CoordinateSystem,
            SurfaceKind.Sphere => surface.Sphere().CoordinateSystem,
            SurfaceKind.Torus => surface.Torus().CoordinateSystem,
            SurfaceKind.Plane => surface.Plane().CoordinateSystem,
            _ => null,
        };
        if ((about is null && kind != SurfaceKind.SurfaceOfRevolution) || Held(face) is not { } box)
        {
            return false;
        }
        Axis3D axis = about is { } frame ? new Axis3D(frame.Origin, frame.ZDirection) : surface.AxeOfRevolution();
        // How far the face's axis is from the round's, as far as the face goes. A ball is the same about any axis through its centre, but its face's own range is about its own
        Vector3D z = Vector3D.UnitZ, off = new Vector3D(Point3D.Origin, axis.Origin).Cross(z);
        double lean = new Vector3D(axis.Direction).Cross(z).Magnitude * (box.Size.Magnitude + axis.Origin.DistanceTo(box.Center));
        double drift = off.Magnitude + (kind == SurfaceKind.Sphere ? 0 : lean);
        // By a little more than nothing it is still held: all of it is that near to where it would be about the round's own axis. A flat face's edges are told only about that
        if (!(drift < (kind == SurfaceKind.Plane ? Tolerance : 0.01)))
        {
            return false;
        }
        double beside = 2 * drift + Tolerance + face.AllEdges().Select(static e => Tool.Tolerance(e)).Concat(face.AllVertices().Select(static v => Tool.Tolerance(v))).Append(Tool.Tolerance(face)).Max();
        // How far from the axis and how high three coordinates' ranges lie; of a piece past the face's own heights there is nothing
        bool Aside(double x0, double x1, double y0, double y1, double z0, double z1) =>
            z0 - beside > box.Maximum.Z || z1 + beside < box.Minimum.Z
            || clear(double.Hypot(Nearest(x0, x1), Nearest(y0, y1)) - beside, double.Hypot(Math.Max(-x0, x1), Math.Max(-y0, y1)) + beside, z0 - beside, z1 + beside);
        bool Between(Point3D p, Point3D q, double more) =>
            Aside(Math.Min(p.X, q.X) - more, Math.Max(p.X, q.X) + more, Math.Min(p.Y, q.Y) - more, Math.Max(p.Y, q.Y) + more, Math.Min(p.Z, q.Z) - more, Math.Max(p.Z, q.Z) + more);
        bool Halved(double from, double to, int depth, Func<double, double, bool> aside) =>
            aside(from, to) || (depth > 0 && Halved(from, (from + to) / 2, depth - 1, aside) && Halved((from + to) / 2, to, depth - 1, aside));
        const int halvings = 12;
        switch (kind)
        {
            case SurfaceKind.Plane:
                return FlatNearest(face, surface.Plane()) is { } nearest
                    && clear(nearest - beside, double.Hypot(Math.Max(-box.Minimum.X, box.Maximum.X), Math.Max(-box.Minimum.Y, box.Maximum.Y)), axis.Origin.Z - beside, axis.Origin.Z + beside);
            case SurfaceKind.Cylinder:
                double radius = surface.Cylinder().Radius;
                return clear(radius - beside, radius + beside, box.Minimum.Z, box.Maximum.Z);
            case SurfaceKind.Cone:
                return Across(face, surface) is var (c0, c1) && Halved(c0, c1, halvings, (from, to) => Between(surface.Value(0, from), surface.Value(0, to), 0));
            case SurfaceKind.Sphere when !(drift + lean < Tolerance):
                // All of it, about the round's axis; only the face's own heights cut it
                double ball = surface.Sphere().Radius;
                Point3D Out(double angle) => axis.Origin + new Vector3D(Math.Cos(angle), 0, Math.Sin(angle)) * ball;
                return Halved(-Math.PI / 2, Math.PI / 2, halvings, (from, to) => Between(Out(from), Out(to), ball * (1 - Math.Cos((to - from) / 2))));
            case SurfaceKind.Sphere or SurfaceKind.Torus:
                double round = kind == SurfaceKind.Sphere ? surface.Sphere().Radius : surface.Torus().MinorRadius;
                (double a0, double a1) = Across(face, surface) ?? (kind == SurfaceKind.Sphere ? (-Math.PI / 2, Math.PI / 2) : (0, 2 * Math.PI));
                return Halved(a0, a1, halvings, (from, to) => to - from <= Math.PI && Between(surface.Value(0, from), surface.Value(0, to), round * (1 - Math.Cos((to - from) / 2))));
        }
        CurveAdaptorBase outline = surface.BasisCurve();
        if (outline.GetType() == CurveKind.Line)
        {
            return Across(face, surface) is var (l0, l1) && Halved(l0, l1, halvings, (from, to) => Between(outline.Value(from), outline.Value(to), 0));
        }
        if (outline.GetType() != CurveKind.BSplineCurve || outline.BSpline() is not { IsPeriodic: false } spline)
        {
            return false;
        }
        // Turned about the axis into the plane of x and z, where its distance from the axis is a coordinate
        Point3D far = spline.ControlPoints.MaxBy(static p => double.Hypot(p.X, p.Y));
        var flat = (BSplineCurve3D)spline.Transformed(Transform3D.Rotation(new Axis3D(Point3D.Origin, Direction3D.UnitZ), -Math.Atan2(far.Y, far.X)));
        // A face may go on past the outline's own ends, where the outline's poles don't hold it: that is left to the pieces (PiecesClear)
        double over = 1e-9 * (flat.LastParameter - flat.FirstParameter);
        if (Across(face, surface) is not var (s0, s1) || s0 < flat.FirstParameter - over || s1 > flat.LastParameter + over)
        {
            return false;
        }
        (s0, s1) = (Math.Max(s0, flat.FirstParameter), Math.Min(s1, flat.LastParameter));
        var budget = new ProvedBudget(MaxPieces: 64);
        return s1 > s0 && Halved(s0, s1, halvings, (from, to) => ProvedBounds.Curve(flat, from, to, budget) is { Outer: var o } && Aside(o[0], o[3], o[1], o[4], o[2], o[5]));
    }

    // How near nought a range comes
    private static double Nearest(double from, double to) => Math.Max(0, Math.Max(from, -to));

    // The range of a face's second parameter, proved: the curves of all its edges are straight in its parameters, or splines held by their poles, and past them, all the way round, the face
    // has nothing, which one place on either side tells since no edge comes there. None where that can't be told
    private static (double From, double To)? Across(Face face, FaceSurfaceAdaptor surface)
    {
        double from = double.PositiveInfinity, to = double.NegativeInfinity;
        foreach (Edge edge in face.AllEdges())
        {
            foreach (Edge way in new[] { edge, ShapeCasts.Edge(edge.Reversed()) })
            {
                switch (Tool.CurveOnSurface(way, face, out double first, out double last))
                {
                    case LineCurve2D line when double.IsFinite(first) && double.IsFinite(last) && Math.Abs(first) < 1e50 && Math.Abs(last) < 1e50:
                        double one = line.Value(first).Y, other = line.Value(last).Y;
                        (from, to) = (Math.Min(from, Math.Min(one, other)), Math.Max(to, Math.Max(one, other)));
                        break;
                    case BSplineCurve2D spline when ProvedBounds.Curve(spline, first, last) is { Outer: var o }:
                        (from, to) = (Math.Min(from, o[1]), Math.Max(to, o[3]));
                        break;
                    default:
                        return null;
                }
            }
        }
        if (!(to > from) || !double.IsFinite(to - from))
        {
            return null;
        }
        double wide = 1e-9 * (to - from);
        (from, to) = (from - wide, to + wide);
        SurfaceKind kind = surface.GetType();
        double least = kind == SurfaceKind.Sphere ? -Math.PI / 2 : kind == SurfaceKind.SurfaceOfRevolution ? Math.Max(surface.FirstVParameter(), from - 2 * (to - from)) : from - 2 * (to - from);
        double most = kind == SurfaceKind.Sphere ? Math.PI / 2 : kind == SurfaceKind.SurfaceOfRevolution ? Math.Min(surface.LastVParameter(), to + 2 * (to - from)) : to + 2 * (to - from);
        // Beneath the range and above it; on a ring's surface the two are one
        double[] beyond = kind == SurfaceKind.Torus ? [(from + to) / 2 + Math.PI] : [(least + from) / 2, (to + most) / 2];
        foreach (double v in beyond)
        {
            bool room = kind == SurfaceKind.Torus ? to - from < 2 * Math.PI - 1e-6 : v < from - 1e-6 * (to - from) || v > to + 1e-6 * (to - from);
            if (room && !Without(face, (surface.FirstUParameter() + surface.LastUParameter()) / 2, v))
            {
                return null;
            }
        }
        return (from, to);
    }

    // Whether a place of a face's surface is proved outside the face: by clean crossings of its outline, not by places along that
    private static bool Without(Face face, double u, double v) => Tool.Surface(face, out _) is { } surface
        && Kerf.Engine.Measurement.TrimPoints.Of(face, surface.IsUPeriodic ? surface.UPeriod : 0, surface.IsVPeriodic ? surface.VPeriod : 0) is { } trim
        && trim.Classify(u, v) == Kerf.Engine.Geometry.Bounds.Computation.RegionAnswer.Out;

    // How near the axis of z a flat face square to it comes, where the axis passes outside it or through a hole in it: no nearer than its edges, all of them lines or circles about it
    private static double? FlatNearest(Face face, Plane3D plane)
    {
        double nearest = double.PositiveInfinity;
        foreach (Edge edge in face.AllEdges())
        {
            if (Tool.Degenerated(edge))
            {
                return null;
            }
            var curve = new EdgeCurveAdaptor(edge);
            switch (curve.GetType())
            {
                case CurveKind.Circle when double.Hypot(curve.Circle().Origin.X, curve.Circle().Origin.Y) < Tolerance:
                    nearest = Math.Min(nearest, curve.Circle().Radius - Tolerance);
                    break;
                case CurveKind.Line:
                    Vector3D across = Vector3D.UnitZ.Cross(new Vector3D(curve.Line().Direction)), from = new(Point3D.Origin, curve.Line().Origin);
                    nearest = Math.Min(nearest, across.Magnitude > 0.5 ? Math.Abs(from.Dot(across)) / across.Magnitude : 0);
                    break;
                default:
                    return null;
            }
        }
        CoordinateSystem frame = plane.CoordinateSystem;
        Vector3D axis = new(frame.Origin, Point3D.Origin);
        var foot = new Point2D(axis.Dot(new Vector3D(frame.XDirection)), axis.Dot(new Vector3D(frame.YDirection)));
        return double.IsFinite(nearest) && Without(face, foot.X, foot.Y) ? nearest : null;
    }

    // Whether two shapes come within the tolerance of each other, or can't be shown not to: a distance is only as good as its proof, and near a thin space a vertex
    // may be inside it and not told so. Their boxes first: they hold the shapes whole, and most pairs lie well apart
    private static bool Reaches(Shape one, Shape other)
    {
        if (Held(one) is { } first && Held(other) is { } second && !first.Enlarged(2 * Tolerance).Intersects(second))
        {
            return false;
        }
        // Of a spline, or a face trimmed by one, the search isn't believed: it can take a narrow finger's foot not to be in the face, and be a little too large with nothing said
        if (!Plain(other))
        {
            return true;
        }
        // The search passes over what its own boxes part: by so much more may the two be nearer than it finds
        double missed = Short(one) + Short(other);
        if (!double.IsFinite(missed))
        {
            return true;
        }
        Result<DistanceResult> distance = Bare(one).Distance(Bare(other));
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
        return !(least - found.Uncertainty - missed > Tolerance);
    }

    // An inside edge's round fills the space between it and the two faces. Another solid of a compound that stands in it, wholly or partly, would lie within this one
    // from then on, with nothing in either solid to show it. The space is bounded by the section and the sides themselves, and its ends drawn in by six times the tolerance (and by what the other solids' own tolerances are more),
    // so that a solid that only touches the part where the round ends isn't in it; where the end isn't square to the edge the space is taken to the furthest of the end.
    // An outside edge's round takes that same space off, and a face of the part still in it, as a slot's shut in between the walls the edge ends at, would be left standing outside the solid
    private static void ClearFill(Shape result, CurvatureRound round, Face now, Edge edge, List<Face> rest)
    {
        Shape[] others = round.Convex ? [.. rest] : [.. result.AllSolids().Select(static s => (Shape)s).Where(s => !s.AllFaces().Any(f => f.IsSame(now)))];
        if (others.Length == 0)
        {
            return;
        }
        var curve = new EdgeCurveAdaptor(edge);
        Point2D corner = round.Place(curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2)).P;
        Point2D[][] outline = [Side(0), [.. Enumerable.Range(0, 65).Select(k => round.Section.At(k / 64.0).At)], Side(1)];
        (double low, double high) = Furthest(round, outline);
        // A Boolean's own solids may carry a tolerance of some 6e-7 at the very corner where they touch the part: the ends are drawn in by what theirs is above the least
        double loose = Math.Min(100 * Tolerance, others.Max(static s => s.AllFaces().Select(static f => Tool.Tolerance(f)).Concat(s.AllEdges().Select(static e => Tool.Tolerance(e)))
            .Concat(s.AllVertices().Select(static v => Tool.Tolerance(v))).Append(Tolerance).Max()));
        double inset = round.Ends.Length == 0 ? 0 : (5 * Tolerance + loose) / (round.Turned ? outline.Min(static c => c.Min(static p => p.X)) : 1);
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
        Shape? space = null;
        Func<Shape, bool> apart = Stretches(round, low, high, inset, steps => [[.. Side(0, steps / 2).Reverse()], Side(1, steps / 2)]);
        foreach (Shape other in others)
        {
            Cancellation.ThrowIfRequested();
            if (!apart(other.Moved(round.Home)) && Reaches(space ??= Sound(round, Swept(round, wire.Wire(), low, high), Math.Abs(area) * (high - low)), other.Moved(round.Home)))
            {
                if (round.Convex)
                {
                    throw new NotBuiltException($"a void or a slot of the part, or another face of it, at {LocalFrame.Said(Tool.Pnt(other.AllVertices() is [var u, ..] ? u : now.AllVertices()[0]), "G6")}, lies in or near the corner the round would take off{Unread(other)}");
                }
                throw new NotBuiltException($"another solid, at {LocalFrame.Said(Tool.Pnt(other.AllVertices() is [var v, ..] ? v : now.AllVertices()[0]), "G6")}, stands in or near the space the round would fill, or touches the round{Unread(other)}");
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

    // The arc's place in the direction of the section's from the ball's centre: the lines between the two sweep the space between the curves, as they do at any pairing that
    // runs on from contact to contact, and are no longer than that space is thick
    private static Point2D ArcBy(CurvatureSection section, double t)
    {
        Point2D at = section.At(t).At, centre = section.Centre;
        return centre + new Vector2D(at.X - centre.X, at.Y - centre.Y).Normalized() * section.Radius;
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
