// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Geometry;
using Kerf.Topology;
using EngineCommon = Kerf.Engine.Booleans.Api.Common;

namespace Kerf.Fillets;

/// <summary>
/// Two fillets or chamfers that meet at a corner, the corner's third edge left sharp, where their edges' faces meet at different
/// angles (unit 18D; decision 2554's finding). On a hexagonal prism, an upright edge (its faces at 120°) and a top edge (at 90°) at
/// one corner, ChFi3d's result is right to 4.3 and from about 4.33, where the line the two meet along leaves the corner by another
/// face, it's valid and wrong: 436.03 at a chamfer of 4.4 after 418.53 at 4.3, which no longer chamfer can do, and a fillet of 4.4 too.
/// Below that it's what each edge's own result has in common, to a part in ten million: on a convex solid each single edge's fillet or
/// chamfer is what it takes along that edge alone, and the two together take both. So where such a corner is, ChFi3d's answer is held
/// against the common part of each edge's own, and if they differ, a chamfer is built from its planes where unit 18C's construction
/// applies, and otherwise it's a failure that says so, rather than an answer that's wrong.
/// </summary>
internal static partial class FilletLimits
{
    // ChFi3d's mitre between two fillets is an approximation, within a part in ten million of the common part here; a wrong corner is
    // off by a part in a hundred or more
    private const double MitreAgreement = 1e-5;

    /// <summary>The error for a result of these straight edges between planes that's wrong at a corner where two of them meet at different
    /// angles, the third edge sharp; null where there's no such corner, or the result is each edge's own in common.</summary>
    /// <param name="shape">The shape filleted or chamfered.</param>
    /// <param name="edges">Its edges, one size on each.</param>
    /// <param name="made">What ChFi3d made of them.</param>
    /// <param name="alone">ChFi3d on one edge alone, or null if it fails.</param>
    /// <param name="what">"fillet" or "chamfer", for the message.</param>
    /// <param name="size">"radius" or "length".</param>
    /// <param name="value">The size asked.</param>
    /// <param name="onFaces">How far in from each edge its contact lies on its faces: the radius by the contact per radius, or the longer of
    /// a chamfer's lengths.</param>
    public static Diagnostic? WrongAtMixedMitre(Shape shape, IReadOnlyList<Edge> edges, Shape made, Func<Edge, Shape?> alone, string what, string size, double value,
                                                Func<Edge, double> onFaces)
    {
        if (edges.Count < 2 || edges.Count > 12)
        {
            return null;
        }

        // Cheap first: a vertex two of the edges share, and none three share
        var counts = new Dictionary<Shape, int>(ShapeHasher.Instance);
        foreach (Edge edge in edges)
        {
            foreach (Vertex vertex in edge.AllVertices())
            {
                counts[vertex] = counts.TryGetValue(vertex, out int n) ? n + 1 : 1;
            }
        }
        if (!counts.Values.Any(static n => n == 2) || counts.Values.Any(static n => n > 2))
        {
            return null;
        }
        try
        {
            var neighbours = new Neighbours(shape);
            var corners = new List<Corner>();
            double Contact(Corner c) => onFaces(c.Edge) * (what == "fillet" ? c.ContactPerRadius : 1);
            foreach (Edge edge in edges)
            {
                if (Read(neighbours, edge) is not { } corner || !corner.IsConvex)
                {
                    return null;
                }
                corners.Add(corner);
            }
            bool mixed = false;
            for (int i = 0; i < corners.Count && !mixed; i++)
            {
                for (int j = i + 1; j < corners.Count && !mixed; j++)
                {
                    mixed = corners[i].Edge.AllVertices().Any(v => corners[j].Edge.AllVertices().Any(w => w.IsSame(v)))
                            && Math.Abs(corners[i].Angle - corners[j].Angle) > 1e-9;
                }
            }
            if (!mixed)
            {
                return null;
            }

            // Where it goes wrong, a contact line on a face at the corner has reached past the face's next vertex beyond its edge (the
            // hexagon's top edge's contact on the top, at 4.33, reaching the far end of the top's next edge, 5 long at 120 degrees, at
            // 5 sin 60). Short of that on every face, the corner is as below, and this costs nothing more
            if (!corners.Any(c => ReachesAVertex(neighbours, c, c.One, Contact(c)) || ReachesAVertex(neighbours, c, c.Two, Contact(c))))
            {
                return null;
            }

            // Each edge alone, and what they have in common
            var singles = new List<Shape>();
            foreach (Edge edge in edges)
            {
                Cancellation.ThrowIfRequested();
                if (alone(edge) is not { } single || single.AllSolids().Length != 1)
                {
                    return null;
                }
                singles.Add(single.AllSolids()[0]);
            }
            if (Boolean(new EngineCommon(), singles[0], singles.Skip(1), out _) is not { } common || common.AllSolids().Length != 1)
            {
                return null;
            }
            double expected = Integral.Volume(common), actual = Integral.Volume(made);
            if (Math.Abs(actual - expected) <= MitreAgreement * Math.Max(Math.Abs(expected), 1))
            {
                return null;
            }
            string asked = value.ToString("G6", CultureInfo.CurrentCulture);
            return Diagnostic.Error(FilletOperations.Failed,
                $"The {what} with a {size} of {asked} on these {edges.Count} edges is wrong where two of them meet at a corner at different angles: "
                + $"its volume is {actual.ToString("G9", CultureInfo.CurrentCulture)}, where each edge's own has {expected.ToString("G9", CultureInfo.CurrentCulture)} in common, "
                + $"and this case can't be built yet: try a smaller {size}.").WithShapes(edges.Select(static e => (Shape)e));
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return null;
        }
    }

    /// <summary>The chamfer of one length from its planes (unit 18C's <see cref="ConvexChamfer(Shape, Edge[], double, bool)"/>), in the place
    /// of ChFi3d's where its corner of two angles is wrong; null where it isn't a convex polyhedron's, or isn't proved.</summary>
    public static EngineOutcome? ConvexChamferInstead(Shape shape, Edge[] edges, double length) =>
        Safely(() => ConvexChamfer(shape, edges, length, meeting: true));

    // Whether the contact line on this side, so far in from the edge, reaches a vertex of the face that isn't on the edge
    private static bool ReachesAVertex(Neighbours neighbours, in Corner corner, in Side side, double contact)
    {
        Edge edge = corner.Edge;
        Point3D start = corner.Start;
        Vector3D inward = new(side.Inward);
        foreach (Edge other in neighbours.Edges(side.Face))
        {
            foreach (Vertex vertex in other.AllVertices())
            {
                if (edge.AllVertices().Any(v => v.IsSame(vertex)))
                {
                    continue;
                }
                double depth = new Vector3D(start, Kerf.Engine.Topology.Brep.Tool.Pnt(vertex)).Dot(inward);
                if (depth > Tolerance && contact >= depth - Math.Max(Tolerance, side.Tolerance))
                {
                    return true;
                }
            }
        }
        return false;
    }
}
