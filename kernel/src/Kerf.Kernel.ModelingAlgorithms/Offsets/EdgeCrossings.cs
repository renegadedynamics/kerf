// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans.Tools;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// The faces of solids that go through each other along an edge lying inside one of them, dividing it into nothing (decision 88201): a
/// Boolean that lost part of a crossing leaves both faces whole there (issues 207 and 236), and the validity check passes them.
/// </summary>
/// <remarks>
/// <para>Such an edge is right where bodies only touch: a cylinder lying on a plane, a void's edge and a boss's on one line of a
/// face. What tells them apart is the order of the faces about the edge. Seen along it, each face leaves it one way, a face
/// the edge lies inside two ways, and going round, each is passed either out of the solid's matter or into it. Round an edge of a
/// proper solid the two take turns, however many bodies meet there; where two passes the same way follow each other, there is matter
/// within matter, or none within none, and so faces that go through each other.</para>
/// <para>Faces that leave the edge too near one direction to tell their order count as one, as many out as in cancelling. Faces that
/// take turns still do however those next to each other are counted together, so a doubtful order never makes a right solid wrong.
/// Asked at three places along the edge: wrong at all of them it is proved, if at one of them each face goes further past the other than ten times the
/// looseness of their loosest edge; at only some, or by less, it is said to be likely.</para>
/// <para>Only faces that bound a solid are asked: a sheet cut partly into a solid rightly ends in it. Each solid at an edge is asked
/// by itself, and then each two together, as the faults this is for left each whole beside the other: two that were divided against each other share the
/// edge, and two beside each other, whose shared face is passed out of one and into the next, take turns as one does. Not two that have a face leaving
/// the edge the same way with the matter on the same side: they lie over each other there, as a body and what was made from it do, kept side by side
/// on purpose.</para>
/// </remarks>
internal static class EdgeCrossings
{
    // The least angle between two faces at an edge that tells which comes first, and the most there may be in doubt
    private const double LeastAngle = 1e-2, MostAngle = 0.3;

    // Where along an edge it is asked: nowhere special
    private static readonly double[] Places = [0.23, 0.43, 0.71];

    // No more are wanted: one is enough to refuse for, and the rest only tell whether an input had them
    private const int Most = 1000;

    /// <summary>An edge along which faces go through each other: one it lies inside, one that goes through that, the edge, a place on it,
    /// how the two faces lie there, and whether it is proved.</summary>
    internal readonly record struct Fault(Shape Face, Shape Through, Edge Edge, Point3D At, Vector3D FaceNormal, Vector3D ThroughNormal, bool Proved);

    // One way a face leaves an edge: its angle about it, and whether passing it goes out of the matter (1) or into it (-1)
    private readonly record struct Ray(double Angle, int Way, Face Face, Vector3D Normal);

    // A use of an edge by a face, and which solid's
    private readonly record struct Use(Face Face, Edge Edge, int Solid);

    /// <summary>Every such edge of the solids of <paramref name="shape"/>.</summary>
    internal static List<Fault> Of(Shape shape)
    {
        // Each edge that lies inside a face, with every use of it by the solids' faces
        var uses = new Dictionary<Shape, List<Use>>(ShapeComparer.Same);
        foreach (bool lying in new[] { true, false })
        {
            var solidsSeen = new HashSet<Shape>(ShapeComparer.Same);
            int solid = 0;
            for (var solids = new Explorer(shape, ShapeKind.Solid); solids.More(); solids.Next())
            {
                if (!solidsSeen.Add(solids.Current()))
                {
                    continue;
                }
                solid++;
                for (var faces = new Explorer(solids.Current().Oriented(Orientation.Forward), ShapeKind.Face); faces.More(); faces.Next())
                {
                    Shape face = faces.Current();
                    if (!Bounds(face))
                    {
                        continue;
                    }
                    var within = new HashSet<Shape>(ShapeComparer.Same);
                    for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
                    {
                        Shape edge = edges.Current();
                        if (Bounds(edge) == lying || Tool.Degenerated((Edge)edge) || lying && !within.Add(edge))
                        {
                            continue;
                        }
                        if (lying)
                        {
                            uses.TryAdd(edge, []);
                        }
                        if (uses.TryGetValue(edge, out List<Use>? its))
                        {
                            its.Add(new Use((Face)face, (Edge)edge, solid));
                        }
                    }
                }
            }
            if (uses.Count == 0)
            {
                return [];
            }
        }
        var faults = new List<Fault>();
        foreach (List<Use> its in uses.Values)
        {
            // By itself each, then each two
            Use[][] solids = [.. its.GroupBy(static u => u.Solid).Select(static g => g.ToArray())];
            Fault? fault = null;
            for (int i = 0; i < solids.Length && fault is not { Proved: true }; i++)
            {
                for (int j = i; j < solids.Length && fault is not { Proved: true }; j++)
                {
                    fault = At(i == j ? solids[i] : [.. solids[i], .. solids[j]]) ?? fault;
                }
            }
            if (fault is { } found && faults.Count < Most)
            {
                faults.Add(found);
            }
        }
        return faults;
    }

    private static bool Bounds(Shape shape) => shape.Orientation is Orientation.Forward or Orientation.Reversed;

    private static Fault? At(Use[] its)
    {
        // A face with no edge but its own two ways always takes turns
        if (its.Length < 2 || !its.Any(static u => !Bounds(u.Edge)))
        {
            return null;
        }
        Fault? first = null;
        int wrong = 0;
        bool deep = false;
        try
        {
            var curve = new EdgeCurveAdaptor((Edge)its[0].Edge.Oriented(Orientation.Forward));
            (double from, double to) = (curve.FirstParameter(), curve.LastParameter());
            if (!(Math.Max(Math.Abs(from), Math.Abs(to)) < 1e50))
            {
                return null;
            }
            foreach (double place in Places)
            {
                double t = from + place * (to - from);
                curve.D1(t, out Point3D at, out Vector3D along);
                if (along.Magnitude > 0 && Order(its, t, 1 / along.Magnitude * along) is { } two)
                {
                    wrong++;
                    deep = deep || IsDeep(its, t, along, two.Lying, two.Other);
                    first ??= new Fault(two.Lying.Face, two.Other.Face, its[0].Edge, at, two.Lying.Normal, two.Other.Normal, false);
                }
            }
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e))
        {
            // No direction there to tell by
        }
        return first is { } fault ? fault with { Proved = deep && wrong == Places.Length } : null;
    }

    // Whether every face at a place on the edge goes well past the one of the two that it isn't parallel to: one sunk by about as much as the edges are loose
    // leaves a sliver on one side, and may rightly have been left whole
    private static bool IsDeep(Use[] its, double t, in Vector3D along, in Ray lying, in Ray through)
    {
        double distance = CrossingFaces.Past * its.Max(static u => CrossingFaces.Loosest(u.Face));
        var sides = new Dictionary<Shape, CrossingFaces.Side>(ShapeComparer.Same);
        foreach ((Face face, Edge edge, int _) in its)
        {
            double doubt = 0;
            Vector3D outward = Outward(face, edge, t, ref doubt);
            Ray other = outward.Cross(lying.Normal).Magnitude > LeastAngle ? lying : through;
            Use another = its.First(u => u.Face.IsSame(other.Face));
            if (outward.Cross(other.Normal).Magnitude <= LeastAngle)
            {
                continue;
            }
            (CrossingFaces.Side side, CrossingFaces.Side past) = (Of(face), Of(other.Face));
            Point2D at = On(edge, face), under = On(another.Edge, another.Face);
            if (side.Normal(at) is not { } normal)
            {
                return false;
            }
            // Out of the edge into the face: to its left as the face runs along it, seen from outside
            int left = outward.Cross(along).Dot(along.Cross(normal)) > 0 ? 1 : -1;
            if (edge.Orientation != Orientation.Reversed && !CrossingFaces.GoesPast(side, past, at, under, along, left, distance)
                || edge.Orientation != Orientation.Forward && !CrossingFaces.GoesPast(side, past, at, under, along, -left, distance))
            {
                return false;
            }
        }
        return true;

        CrossingFaces.Side Of(Face face) => sides.TryGetValue(face, out CrossingFaces.Side? had) ? had : sides[face] = new CrossingFaces.Side(face);

        Point2D On(Edge edge, Face face)
        {
            AlgoTools2D.CurveOnSurface(edge, face, out Curve2D? on, out _);
            on!.D0(t, out Point2D p);
            return p;
        }
    }

    // Two of the faces that go through each other at a place on the edge; null where they take turns, or it can't be told
    private static (Ray Lying, Ray Other)? Order(Use[] its, double t, in Vector3D along)
    {
        Vector3D x = Math.Abs(along.X) < 0.6 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
        x -= x.Dot(along) * along;
        x = 1 / x.Magnitude * x;
        Vector3D y = along.Cross(x);
        var rays = new List<Ray>();
        var of = new List<(double Angle, int Way, int Solid)>();
        double doubt = 0;
        int sum = 0;
        foreach ((Face face, Edge edge, int solid) in its)
        {
            Vector3D normal = Outward(face, edge, t, ref doubt);
            // To the left of the edge as the face runs along it, seen from outside
            Vector3D left = normal.Cross(along);
            double angle = Math.Atan2(left.Dot(y), left.Dot(x));
            if (edge.Orientation != Orientation.Reversed)
            {
                Add(angle, 1);
            }
            if (edge.Orientation != Orientation.Forward)
            {
                Add(angle > 0 ? angle - Math.PI : angle + Math.PI, -1);
            }

            void Add(double angle, int way)
            {
                rays.Add(new Ray(angle, way, face, normal));
                of.Add((angle, way, solid));
                sum += way;
            }
        }
        double gap = LeastAngle + 2 * doubt;
        // A shell that isn't closed at the edge has another fault
        if (sum != 0 || !(gap < MostAngle))
        {
            return null;
        }
        // Two solids with matter on the same side of one face lie over each other
        for (int i = 0; i < of.Count; i++)
        {
            for (int j = i + 1; j < of.Count; j++)
            {
                if (of[i].Solid != of[j].Solid && of[i].Way == of[j].Way && Math.Abs(Math.IEEERemainder(of[i].Angle - of[j].Angle, 2 * Math.PI)) <= gap)
                {
                    return null;
                }
            }
        }
        rays.Sort(static (a, b) => a.Angle.CompareTo(b.Angle));
        int n = rays.Count, start = -1;
        for (int i = 0; i < n && start < 0; i++)
        {
            double before = i == 0 ? rays[n - 1].Angle - 2 * Math.PI : rays[i - 1].Angle;
            start = rays[i].Angle - before > gap ? i : -1;
        }
        if (start < 0)
        {
            return null;
        }
        // Those too near to tell apart as one, going round from a clear gap
        var groups = new List<(int Net, List<Ray> Rays)>();
        for (int k = 0; k < n; k++)
        {
            Ray ray = rays[(start + k) % n];
            double turned = k == 0 ? double.PositiveInfinity : ray.Angle - rays[(start + k - 1) % n].Angle;
            if (turned < 0)
            {
                turned += 2 * Math.PI;
            }
            if (turned > gap)
            {
                groups.Add((0, []));
            }
            groups[^1].Rays.Add(ray);
            groups[^1] = (groups[^1].Net + ray.Way, groups[^1].Rays);
        }
        List<(int Net, List<Ray> Rays)> passes = [.. groups.Where(static g => g.Net != 0)];
        for (int i = 0; i < passes.Count; i++)
        {
            (int net, List<Ray> own) = passes[i];
            (int next, List<Ray> after) = passes[(i + 1) % passes.Count];
            if (Math.Abs(net) > 1 || net == next)
            {
                return Named([.. own, .. after], its, rays);
            }
        }
        return null;
    }

    // A face the edge lies inside, and another that isn't parallel to it there, of those out of turn if one of them is
    private static (Ray Lying, Ray Other)? Named(List<Ray> outOfTurn, Use[] its, List<Ray> rays)
    {
        List<Face> lying = [.. its.Where(static u => !Bounds(u.Edge)).Select(static u => u.Face)];
        foreach (List<Ray> among in new[] { outOfTurn, rays })
        {
            foreach (Ray a in among.Where(r => lying.Any(f => f.IsSame(r.Face))))
            {
                foreach (Ray b in outOfTurn.Concat(rays))
                {
                    if (!b.Face.IsSame(a.Face) && a.Normal.Cross(b.Normal).Magnitude > LeastAngle)
                    {
                        return (a, b);
                    }
                }
            }
        }
        return null;
    }

    // The direction out of the solid's matter at a place on an edge of a face, and how far it could be off, as the edge is only
    // near the face
    private static Vector3D Outward(Face face, Edge edge, double t, ref double doubt)
    {
        AlgoTools2D.CurveOnSurface(edge, face, out Curve2D? on, out _);
        on!.D0(t, out Point2D p);
        Surface surface = Tool.Surface(face)!;
        Vector3D normal = Normal(p.X, p.Y, out double u, out double v);
        double loose = Tool.Tolerance(edge);
        doubt = Math.Max(doubt, 1 - normal.Magnitude);
        foreach ((double x, double y) in new[] { (u, 0.0), (-u, 0.0), (0.0, v), (0.0, -v) })
        {
            Vector3D beside = Normal(p.X + loose * x, p.Y + loose * y, out _, out _);
            doubt = Math.Max(doubt, new Vector3D(beside.X - normal.X, beside.Y - normal.Y, beside.Z - normal.Z).Magnitude);
        }
        return face.Orientation == Orientation.Reversed ? -normal : normal;

        // And how far each parameter goes for a unit of length
        Vector3D Normal(double u, double v, out double alongU, out double alongV)
        {
            surface.D1(u, v, out _, out Vector3D du, out Vector3D dv);
            Vector3D across = du.Cross(dv);
            (alongU, alongV) = (1 / du.Magnitude, 1 / dv.Magnitude);
            // None where the parameters run together, which leaves all in doubt
            return across.Magnitude > 1e-12 * du.Magnitude * dv.Magnitude ? 1 / across.Magnitude * across : new Vector3D(0, 0, 0);
        }
    }
}
