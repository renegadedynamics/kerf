// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Fillets.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing.Tools;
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

    // The most joins a warning gives the places of, one by one; of more it gives the number and the nearest
    private const int Listed = 4;

    /// <summary>
    /// A blend with a warning where it ran on over a sharp join into edges that weren't asked for (decision 95006): ChFi3d takes a chain on
    /// wherever the faces go on within 0.1 radians. One that an inner blend of the same call gave is dropped, as that wasn't told of all the edges.
    /// It only says: the blend is as it was where the chains can't be found, and a fit kept past its tolerance in finding them isn't in the result.
    /// </summary>
    public static Result<ShapeWithHistory<Shape>> SaysRunsOn(Shape shape, Edge[] asked, Result<ShapeWithHistory<Shape>> made, string what)
    {
        if (!made.TryGetValue(out ShapeWithHistory<Shape>? value))
        {
            return made;
        }
        using InexactFits.Scope fits = InexactFits.WatchIsolated();
        Diagnostic[] said;
        try
        {
            said = [.. RunsOn(shape, asked, value.Shape, what)];
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return made;
        }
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
            if (over.Count == 0)
            {
                continue;
            }

            // One warning for the chain, however many joins and edges it runs on over: those nearest to what was asked for first
            Edge[] edges = [.. over.OrderBy(o => Away(Array.IndexOf(chain, o.Edge))).Select(static o => o.Edge)];
            (double Angle, Point3D At)[] crossed = [.. Enumerable.Range(0, chain.Length)
                .Where(i => joins[i].Angle >= SharpJoin && !double.IsPositiveInfinity(joins[i].Angle) && (edges.Contains(chain[i]) || edges.Contains(chain[(i + 1) % chain.Length])))
                .OrderBy(i => Math.Min(Away(i), Away((i + 1) % chain.Length))).Select(i => joins[i])];
            // None where an edge that stayed as it was lies between
            crossed = crossed.Length == 0 ? [.. over.Select(static o => o.Join).Distinct()] : crossed;
            string places = crossed.Length switch
            {
                1 => "a join of " + Place(crossed[0]),
                <= Listed => "joins of " + string.Join(", ", crossed[..^1].Select(Place)) + " and " + Place(crossed[^1]),
                _ => $"{crossed.Length} joins of up to {Degrees(crossed.Max(static j => j.Angle))} degrees, the nearest at {At(crossed[0].At)},",
            };
            var curve = new EdgeCurveAdaptor(edges[0]);
            Point3D middle = curve.Value((curve.FirstParameter() + curve.LastParameter()) / 2);
            string into = edges.Length == 1 ? $"an edge that wasn't asked for, at {At(middle)}" : $"{edges.Length} edges that weren't asked for, the nearest at {At(middle)}";
            yield return Diagnostic.Warning(FilletDiagnostics.RunsOn, $"The {what} runs on over {places} into {into}. Ask for {(edges.Length == 1 ? "it" : "them")} too if that is meant.")
                .WithShapes(edges.Select(static e => (Shape)e));

            // How many edges along the chain, round it where it is closed, to the nearest one asked for
            int Away(int from) => Enumerable.Range(0, chain.Length).Where(i => picked.Contains(chain[i]))
                .Select(i => Math.Abs(i - from)).Select(d => double.IsPositiveInfinity(joins[^1].Angle) ? d : Math.Min(d, chain.Length - d)).DefaultIfEmpty(0).Min();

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

    private static string Place((double Angle, Point3D At) join) => $"{Degrees(join.Angle)} degrees at {At(join.At)}";

    private static string Degrees(double angle) => FormattableString.Invariant($"{angle * 180 / Math.PI:G3}");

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
