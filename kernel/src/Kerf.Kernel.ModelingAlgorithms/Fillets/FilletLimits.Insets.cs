// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// The limit a planar face of straight edges sets on a chamfer of one length on several of its edges (unit 18C): on the face, each
/// chamfered edge's contact line is the edge stepped in by the length, and the face left is the polygon those lines and the other edges
/// bound. As the length grows, each edge of that polygon shortens or lengthens at a rate its corners give; where a chamfered edge's
/// line is the first to shrink to nothing, it no longer meets the face, and past that length the chamfer isn't the one asked. A
/// square's four edges close to its centre at half its side, a regular hexagon's at its apothem, a triangle's at its inradius.
/// </summary>
internal static partial class FilletLimits
{
    /// <summary>
    /// How one length stands against the faces beside these edges, from their insets: null where no face gives a limit. A face counts
    /// only while it's convex, planar and of straight edges, and only where a chamfered edge's line is first to close up; where an edge
    /// that isn't chamfered closes first, the face changes shape there, and nothing is known past it.
    /// </summary>
    /// <remarks>A fillet's contact on a face is its radius times the corner's own rate (unit 18E), so <paramref name="perSize"/> gives
    /// each edge's contact for each unit of size, or null where it isn't known, and the face is then left out; a chamfer's is 1.
    /// <c>judged</c>, where given, collects the faces an inset gave a limit for, which unit 18D's polygons then leave alone.</remarks>
    private static Fit? Insets(Neighbours neighbours, IReadOnlyCollection<Edge> chamfered, double size, Func<Edge, double?>? perSize = null, HashSet<Shape>? judged = null)
    {
        var edges = new HashSet<Shape>(ShapeHasher.Instance);
        var seen = new HashSet<Shape>(ShapeHasher.Instance);
        var faces = new List<Face>();
        foreach (Edge edge in chamfered)
        {
            edges.Add(edge);
            foreach (Face face in neighbours.Faces(edge))
            {
                if (seen.Add(face))
                {
                    faces.Add(face);
                }
            }
        }

        double? largest = null;
        double band = 0;
        bool atLimit = false;
        var over = new List<Edge>();
        var at = new List<Edge>();
        foreach (Face face in faces)
        {
            Cancellation.ThrowIfRequested();
            if (Inset(neighbours, face, edges, perSize) is not { } inset)
            {
                continue;
            }
            judged?.Add(face);
            if (inset.Limit < (largest ?? double.MaxValue))
            {
                largest = inset.Limit;
                band = inset.Band;
            }
            foreach ((Edge edge, double limit, double edgeBand) in inset.Closing)
            {
                double past = size - limit;
                if (past > edgeBand && !over.Any(e => e.IsSame(edge)))
                {
                    over.Add(edge);
                }
                if (Math.Abs(past) <= edgeBand)
                {
                    atLimit = true;
                    if (!at.Any(e => e.IsSame(edge)))
                    {
                        at.Add(edge);
                    }
                }
            }
        }
        if (largest is not { } most)
        {
            return null;
        }
        double rounded = Math.Round(most, 9);
        return new Fit(rounded > 0 ? rounded : most, over.Count > 0, atLimit && over.Count == 0, over, band, Inset: true, At: at);
    }

    /// <summary>One face's inset limit: the least length at which a chamfered edge's line closes up, its band, and each chamfered
    /// edge that closes then with its own.</summary>
    private sealed record FaceInset(double Limit, double Band, List<(Edge Edge, double Limit, double Band)> Closing);

    private static FaceInset? Inset(Neighbours neighbours, Face face, HashSet<Shape> chamfered, Func<Edge, double?>? perSize)
    {
        if (neighbours.Normal(face) is not { } normal)
        {
            return null;
        }
        IReadOnlyCollection<Edge> own = neighbours.Edges(face);
        if (own.Count < 3 || !own.Any(e => chamfered.Contains(e)))
        {
            return null;
        }

        // A fillet's four-sided face has its width, the same limit, which names the edges as it always has (unit 18E)
        if (perSize is not null && own.Count == 4)
        {
            return null;
        }

        // Each edge as a segment, its ends, and the face's tolerance with its edges' and vertices'
        var segments = new List<(Edge Edge, Vertex A, Vertex B, Point3D PA, Point3D PB, Vector3D Inward, bool Chamfered, double Rate)>(own.Count);
        double tolerance = Math.Max(Tolerance, Tool.Tolerance(face));
        foreach (Edge edge in own)
        {
            if (Tool.Degenerated(edge))
            {
                return null;
            }
            var curve = new EdgeCurveAdaptor(edge);
            if (curve.GetType() != CurveKind.Line)
            {
                return null;
            }
            Vertex[] ends = [.. edge.AllVertices().Where(static v => !v.IsDefault)];
            if (ends.Length != 2 || ends[0].IsSame(ends[1]))
            {
                return null;
            }
            tolerance = Math.Max(tolerance, Math.Max(Tool.Tolerance(edge), Math.Max(Tool.Tolerance(ends[0]), Tool.Tolerance(ends[1]))));

            // The face lies to the left of its oriented edge, seen from outside, as in ReadSide
            Vector3D tangent = new(curve.Value(curve.FirstParameter()), curve.Value(curve.LastParameter()));
            if (neighbours.Oriented(face, edge).Orientation == Orientation.Reversed)
            {
                tangent *= -1;
            }
            Vector3D inward = new Vector3D(normal).Cross(tangent);
            bool asked = chamfered.Contains(edge);
            double rate = 0;
            if (asked)
            {
                if ((perSize is null ? 1 : perSize(edge)) is not { } known)
                {
                    return null;
                }
                rate = known;
            }
            segments.Add((edge, ends[0], ends[1], Tool.Pnt(ends[0]), Tool.Pnt(ends[1]), inward * (1 / inward.Magnitude), asked, rate));
        }

        // At each end, the one other edge of the face there: its direction away from the vertex gives the corner's angle. Convex
        // corners only: the other edge runs to the inner side of this one
        int n = segments.Count;
        var rates = new double[n];
        for (int i = 0; i < n; i++)
        {
            var s = segments[i];
            double length = s.PA.DistanceTo(s.PB);
            if (length <= tolerance)
            {
                return null;
            }
            foreach ((Vertex at, Point3D from, Point3D to) in new[] { (s.A, s.PA, s.PB), (s.B, s.PB, s.PA) })
            {
                int j = -1;
                for (int k = 0; k < n; k++)
                {
                    if (k != i && (segments[k].A.IsSame(at) || segments[k].B.IsSame(at)))
                    {
                        if (j >= 0)
                        {
                            return null;
                        }
                        j = k;
                    }
                }
                if (j < 0)
                {
                    return null;
                }
                var t = segments[j];
                Point3D other = t.A.IsSame(at) ? t.PB : t.PA;
                Vector3D u = new Vector3D(from, to) * (1 / length);
                Vector3D w = new(from, other);
                if (w.Magnitude <= tolerance)
                {
                    return null;
                }
                w *= 1 / w.Magnitude;
                double cos = u.Dot(w);
                double sin = w.Dot(s.Inward);
                if (sin <= 1e-9)
                {
                    return null; // a reflex or straight corner: the face isn't convex there
                }

                // How fast this end moves in along the edge for each unit of length: the corner's point is where this edge's line,
                // stepped in by c_i, meets the other's, stepped in by c_j
                double ci = s.Rate, cj = t.Rate;
                rates[i] += (cj + ci * cos) / sin;
            }
        }

        // The first length at which any edge closes; a chamfered edge's counts if it's first, within its band
        double first = double.MaxValue;
        for (int i = 0; i < n; i++)
        {
            if (rates[i] > 1e-12)
            {
                first = Math.Min(first, segments[i].PA.DistanceTo(segments[i].PB) / rates[i]);
            }
        }
        var closing = new List<(Edge Edge, double Limit, double Band)>();
        double limit = double.MaxValue, limitBand = 0;
        for (int i = 0; i < n; i++)
        {
            if (!segments[i].Chamfered || rates[i] <= 1e-12)
            {
                continue;
            }
            double at = segments[i].PA.DistanceTo(segments[i].PB) / rates[i];
            double edgeBand = tolerance / rates[i];
            if (at <= first + edgeBand)
            {
                closing.Add((segments[i].Edge, at, edgeBand));
                if (at < limit)
                {
                    limit = at;
                    limitBand = edgeBand;
                }
            }
        }
        if (closing.Count == 0)
        {
            return null;
        }

        // A fillet's limit is where the face closes up whole, to a point or a line, every edge of it then of no length: where a short edge
        // closes first and the rest of the face stays, as at a box's chamfered corner, its neighbours' fillets carry on past it and meet,
        // which ChFi3d builds, so a fillet has no limit there (unit 18E)
        if (perSize is not null)
        {
            for (int i = 0; i < n; i++)
            {
                if (segments[i].PA.DistanceTo(segments[i].PB) - rates[i] * limit > tolerance + limitBand * Math.Abs(rates[i]))
                {
                    return null;
                }
            }
        }
        return new FaceInset(limit, limitBand, closing);
    }

    /// <summary>The two judgements together: the less limit, above if past either, at the limit if within the less one's band and
    /// past neither.</summary>
    private static Fit? Merged(Fit? one, Fit? two)
    {
        if (one is not { } a)
        {
            return two;
        }
        if (two is not { } b)
        {
            return a;
        }
        // A width that's the same limit as an inset says so, as it did before the insets were judged
        Fit less = a.Limit <= b.Limit ? a : b;
        Edge[] over = [.. a.Over, .. b.Over.Where(e => !a.Over.Any(o => o.IsSame(e)))];
        IReadOnlyList<Edge> aAt = a.At ?? [], bAt = b.At ?? [];
        Edge[] at = [.. aAt, .. bAt.Where(e => !aAt.Any(o => o.IsSame(e)))];
        bool above = a.Above || b.Above;
        return new Fit(less.Limit, above, !above && less.AtLimit, over, less.Band, less.Inset, less.Strip, at);
    }
}
