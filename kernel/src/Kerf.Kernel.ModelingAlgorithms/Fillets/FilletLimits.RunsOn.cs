// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

internal static partial class FilletLimits
{
    // The turn at a join from which it is said to be sharp, in radians: below it a chain is one smooth edge drawn in pieces, and runs on in silence
    private const double SharpJoin = 0.01;

    /// <summary>
    /// A blend with a warning where it ran on over a sharp join into edges that weren't asked for (decision 95006): ChFi3d takes a chain on
    /// wherever the faces go on within 0.1 radians. One that an inner blend of the same call gave is dropped, as that wasn't told of all the edges.
    /// </summary>
    public static Result<ShapeWithHistory<Shape>> SaysRunsOn(Shape shape, Edge[] asked, Result<ShapeWithHistory<Shape>> made, string what)
    {
        if (!made.TryGetValue(out ShapeWithHistory<Shape>? value))
        {
            return made;
        }
        Diagnostic[] said = [.. RunsOn(shape, asked, value.Shape, what)];
        return said.Length == 0 && !made.Diagnostics.Any(static d => d.Code == FilletDiagnostics.RunsOn) ? made
            : Result<ShapeWithHistory<Shape>>.Success(value, [.. made.Diagnostics.Where(static d => d.Code != FilletDiagnostics.RunsOn), .. said]);
    }

    private static IEnumerable<Diagnostic> RunsOn(Shape shape, Edge[] asked, Shape made, string what)
    {
        // The chains alone, which don't depend on the size
        var chains = new MakeFillet(shape);
        foreach (Edge edge in asked)
        {
            Cancellation.ThrowIfRequested();
            if (!chains.InternalBuilder().IsSmooth(edge, global::Kerf.Engine.Fillets.ChFi3d.SmoothAngle) && chains.Contour(edge) == 0)
            {
                chains.Add(1, edge);
            }
        }
        var picked = new HashSet<Shape>(asked.Select(static e => (Shape)e), ShapeHasher.Instance);
        HashSet<Shape>? left = null;
        for (int c = 1; c <= chains.ContourCount; c++)
        {
            Edge[] chain = [.. Enumerable.Range(1, chains.NbEdges(c)).Select(j => chains.Edge(c, j))];
            if (chain.All(e => picked.Contains(e)))
            {
                continue;
            }
            (double Angle, Point3D At)[] joins = [.. Enumerable.Range(0, chain.Length).Select(i => Join(chain[i], chain[(i + 1) % chain.Length]))];
            var over = new List<(Edge Edge, (double Angle, Point3D At) Join)>();
            for (int i = 0; i < chain.Length; i++)
            {
                if (!picked.Contains(chain[i]) && SharpestJoin(i, 1) is { Angle: >= SharpJoin } on && SharpestJoin(i, -1) is { Angle: >= SharpJoin } back)
                {
                    over.Add((chain[i], double.IsPositiveInfinity(on.Angle) || back.Angle < on.Angle ? back : on));
                }
            }
            // One the blend left as it was isn't run into, as where only the asked edge's own region was cut
            left ??= new HashSet<Shape>(made.AllEdges().Select(static e => (Shape)e), ShapeHasher.Instance);
            over.RemoveAll(o => left.Contains(o.Edge));
            foreach (var lot in over.GroupBy(static o => o.Join))
            {
                Edge[] edges = [.. lot.Select(static o => o.Edge)];
                var curve = new EdgeCurveAdaptor(edges[0]);
                Point3D middle = curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2);
                string into = edges.Length == 1 ? $"an edge that wasn't asked for, at {At(middle)}" : FormattableString.Invariant($"{edges.Length} edges that weren't asked for, the first at ") + At(middle);
                yield return Diagnostic.Warning(FilletDiagnostics.RunsOn,
                    $"The {what} runs on over a join of {FormattableString.Invariant($"{lot.Key.Angle * 180 / Math.PI:G3}")} degrees at {At(lot.Key.At)} into {into}. "
                    + $"Ask for {(edges.Length == 1 ? "it" : "them")} too if that is meant.")
                    .WithShapes(edges.Select(static e => (Shape)e));
            }

            // The sharpest join on the way from an edge of the chain to the nearest one asked for that way; infinitely sharp where there is none
            (double Angle, Point3D At) SharpestJoin(int from, int way)
            {
                (double Angle, Point3D At) sharpest = (0, default);
                for (int step = 0; step < chain.Length; step++)
                {
                    int here = ((from + way * step) % chain.Length + chain.Length) % chain.Length, next = ((here + way) % chain.Length + chain.Length) % chain.Length;
                    (double Angle, Point3D At) join = joins[way > 0 ? here : next];
                    if (join.Angle > sharpest.Angle)
                    {
                        sharpest = join;
                    }
                    if (picked.Contains(chain[next]))
                    {
                        break;
                    }
                }
                return sharpest;
            }
        }
    }

    // How much a chain turns from one edge to the next, and where; infinite where the one doesn't end where the other starts, as at an open chain's ends
    private static (double Angle, Point3D At) Join(Edge from, Edge to)
    {
        (Point3D end, Vector3D along) = End(from, true);
        (Point3D start, Vector3D on) = End(to, false);
        return end.DistanceTo(start) > 2 * Math.Max(Tool.Tolerance(from), Tool.Tolerance(to)) + Tolerances.Linear ? (double.PositiveInfinity, end)
            : along.Magnitude < 1e-12 || on.Magnitude < 1e-12 ? (0, end) : (along.AngleRadiansTo(on), end);

        static (Point3D, Vector3D) End(Edge edge, bool last)
        {
            var curve = new EdgeCurveAdaptor(edge);
            bool reversed = edge.Orientation == Orientation.Reversed;
            curve.D1(last != reversed ? curve.LastParameter() : curve.FirstParameter(), out Point3D at, out Vector3D way);
            return (at, reversed ? -way : way);
        }
    }
}
