// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Construction.Filling;

/// <summary>Kerf (decision 83201): circles turned about their own axes so that a sweep's sections pair without a twist.</summary>
internal sealed partial class CompatibleWires
{
    // A section that is one whole circle, in one arc or several
    private readonly record struct CircleSection(Point3D Center, Direction3D X, Direction3D Y, Direction3D Normal, double Radius,
                                                 double[] Corners, (double From, double Turn)[] Arcs);

    /// <summary>
    /// The sections <paramref name="sections"/>, with each whole circle beside another turned about its own axis where
    /// the polar pairing (<see cref="SameNumberByPolarMethod"/>) would otherwise take the other's vertex as the circle's own
    /// though they are apart: it does within <paramref name="percent"/> of the edge, up to 36° on a circle of one edge, and
    /// joins the two by lines that cut inside the round. Where a circle's edges start says nothing of its shape, so turning
    /// it changes nothing but the pairing. The sequence itself where no circle needs it; a last section that is the first
    /// stays so. Beside a section that isn't a circle, a circle pairs as it did: there no pairing is the right one.
    /// </summary>
    internal static NCollection_Sequence<Shape> WithCirclesTurned(NCollection_Sequence<Shape> sections, double percent)
    {
        int count = sections.Length();
        var circles = new CircleSection?[count + 1];
        for (int i = 1; i <= count; i++)
        {
            circles[i] = CircleOf(ShapeCasts.Wire(sections[i]));
        }

        if (count < 2 || !Enumerable.Range(2, count - 1).Any(i => circles[i] is not null && circles[i - 1] is not null))
        {
            return sections;
        }

        var corners = new List<Point3D>?[count + 1];
        var planes = new (Point3D Origin, Vector3D Axis)[count + 1];
        for (int i = 1; i <= count; i++)
        {
            if (circles[i] is null)
            {
                continue;
            }

            Wire wire = ShapeCasts.Wire(sections[i]);
            if (!PlaneOfWire(wire, out Plane3D plane))
            {
                return sections;
            }

            planes[i] = (plane.Origin, new Vector3D(plane.Axis.Direction));
            NCollection_Sequence<Shape> vertices = new();
            SeqOfVertices(wire, vertices);
            corners[i] = [];
            for (int k = 1; k <= vertices.Length(); k++)
            {
                corners[i]!.Add(Tool.Pnt(ShapeCasts.Vertex(vertices[k])));
            }
        }

        // In each run of circles the one beside a section that isn't one stays as it is, the first where both ends are or
        // neither is, and the rest follow it. On a closed path the last section is the first, and both stay
        bool closes = sections[1].IsSame(sections[count]);
        int last = closes ? count - 1 : count;
        var turned = new Wire?[count + 1];
        var at = (List<Point3D>?[])corners.Clone();
        for (int from = 1, to; from <= last; from = to + 1)
        {
            to = from;
            if (circles[from] is null)
            {
                continue;
            }

            while (to < last && circles[to + 1] is not null)
            {
                to++;
            }

            // Two circles further apart are each cut where the other starts, and pair rightly; of three or more, each cut goes
            // on to the next, and can come near another's seam there, so all are turned however far apart
            bool all = to - from >= 2 || (closes && to - from >= 1);
            if (closes && from > 1 && to == last && circles[count] is not null)
            {
                Backwards(from, to, all);
            }
            else if ((from == 1 ? !closes : Punctual(from - 1)) && to < count && !Punctual(to + 1))
            {
                Backwards(from, to - 1, all);
            }
            else
            {
                for (int i = from + 1; i <= to; i++)
                {
                    Turn(i, i - 1, all);
                }
            }
        }

        if (turned.All(static w => w is null))
        {
            return sections;
        }

        var result = new NCollection_Sequence<Shape>(sections);
        for (int i = 1; i <= last; i++)
        {
            if (turned[i] is { } wire)
            {
                result[i] = wire;
            }
        }

        return result;

        void Backwards(int from, int to, bool all)
        {
            for (int i = to; i >= from; i--)
            {
                Turn(i, i + 1, all);
            }
        }

        // A tip, all of whose edges are degenerate, pairs with anything
        bool Punctual(int i)
        {
            for (Iterator it = new(sections[i]); it.More(); it.Next())
            {
                if (!Tool.Degenerated(ShapeCasts.Edge(it.Value())))
                {
                    return false;
                }
            }

            return true;
        }

        void Turn(int i, int neighbor, bool all)
        {
            // Judged as the sections were given, so that they pair as they did, and as the neighbor now stands
            if (circles[i] is not { } circle
                || (Pair(circle, neighbor, corners[neighbor]!, i, all) ?? Pair(circle, neighbor, at[neighbor]!, i, all)) is not { } pair)
            {
                return;
            }

            if (Angle(circle, neighbor, at[neighbor]![pair.Corner], i) is not { } target)
            {
                return;
            }

            double angle = Math.IEEERemainder(target - circle.Corners[pair.Own], 2 * Math.PI);
            if (Math.Abs(angle) * circle.Radius <= global::Kerf.Engine.Foundation.Precision.Confusion())
            {
                return;
            }

            var rotation = Transform3D.Rotation(new Axis3D(circle.Center, circle.Normal), angle);
            turned[i] = ShapeCasts.Wire(new Transform(sections[i], rotation, true).InternalShape());
            at[i] = [.. corners[i]!.Select(p => p.Transformed(rotation))];
        }

        // The nearest of the neighbor's corners to one of the circle's own that the pairing would take for it, or null
        (int Corner, int Own)? Pair(CircleSection circle, int neighbor, List<Point3D> from, int i, bool all)
        {
            (int, int)? best = null;
            double nearest = double.PositiveInfinity;
            for (int k = 0; k < from.Count; k++)
            {
                if (Angle(circle, neighbor, from[k], i) is not { } angle)
                {
                    continue;
                }

                foreach (var (start, turn) in circle.Arcs)
                {
                    double along = angle - start;
                    along -= 2 * Math.PI * Math.Floor(along / (2 * Math.PI));
                    double off = Math.Min(along, Math.Abs(turn - along));
                    if (along > turn || (!all && off >= percent * turn) || off >= nearest)
                    {
                        continue;
                    }

                    nearest = off;
                    double own = along <= turn - along ? start : start + turn;
                    best = (k, Closest(circle.Corners, own));
                }
            }

            return best;
        }

        // Where the pairing's ray through the neighbor's point leaves the circle, from its x axis; null at its center
        double? Angle(CircleSection circle, int neighbor, Point3D p, int i)
        {
            Transform(false, p, planes[neighbor].Origin, planes[neighbor].Axis, planes[i].Origin, planes[i].Axis, out Point3D moved);
            Vector3D ray = new(circle.Center, moved);
            double x = ray.Dot(new Vector3D(circle.X)), y = ray.Dot(new Vector3D(circle.Y));
            return Math.Sqrt(x * x + y * y) > global::Kerf.Engine.Foundation.Precision.Confusion() ? Math.Atan2(y, x) : null;
        }
    }

    private static int Closest(double[] angles, double angle)
    {
        int best = 0;
        for (int k = 1; k < angles.Length; k++)
        {
            if (Math.Abs(Math.IEEERemainder(angles[k] - angle, 2 * Math.PI)) < Math.Abs(Math.IEEERemainder(angles[best] - angle, 2 * Math.PI)))
            {
                best = k;
            }
        }

        return best;
    }

    // The wire as one whole circle: every edge an arc of the same circle, and together one turn of it; null otherwise
    private static CircleSection? CircleOf(in Wire wire)
    {
        CircleSection? found = null;
        var arcs = new List<(double, double)>();
        double total = 0;
        for (Iterator it = new(wire); it.More(); it.Next())
        {
            Edge edge = ShapeCasts.Edge(it.Value());
            if (Tool.Degenerated(edge))
            {
                return null;
            }

            EdgeCurveAdaptor curve = new(edge);
            if (curve.GetType() != CurveKind.Circle)
            {
                return null;
            }

            Circle3D circle = curve.Circle();
            Point3D start = curve.Value(curve.FirstParameter());
            double turn = curve.LastParameter() - curve.FirstParameter();
            if (found is not { } known)
            {
                known = new CircleSection(circle.Origin, circle.XAxis.Direction, circle.YAxis.Direction, circle.Axis.Direction, circle.Radius, [], []);
                found = known;
            }
            else
            {
                double near = global::Kerf.Engine.Foundation.Precision.Confusion();
                if (circle.Origin.DistanceTo(known.Center) > near || Math.Abs(circle.Radius - known.Radius) > near
                    || new Vector3D(circle.Axis.Direction).Cross(new Vector3D(known.Normal)).Magnitude * known.Radius > near)
                {
                    return null;
                }
            }

            Vector3D from = new(known.Center, start);
            double angle = Math.Atan2(from.Dot(new Vector3D(known.Y)), from.Dot(new Vector3D(known.X)));
            // An arc of a circle facing the other way runs backwards about the first one's axis
            if (new Vector3D(circle.Axis.Direction).Dot(new Vector3D(known.Normal)) < 0)
            {
                angle -= turn;
            }

            arcs.Add((angle, turn));
            total += turn;
        }

        if (found is not { } whole || Math.Abs(total - 2 * Math.PI) * whole.Radius > global::Kerf.Engine.Foundation.Precision.Confusion() * (arcs.Count + 1))
        {
            return null;
        }

        // Each arc's start is a corner; the corners as angles, one per arc
        return whole with { Corners = [.. arcs.Select(static a => a.Item1)], Arcs = [.. arcs] };
    }
}
