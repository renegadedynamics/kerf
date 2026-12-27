// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// The corners where rounds of varying radii meet whose filling doesn't reach the rounds and the faces beside it (lane VRF; decision 81123).
/// OCCT fills such a corner with a plate that is only near its borders, and gives the edges a tolerance that covers the gap: up to seven
/// hundredths of the radius at an ordinary corner, which every release has built and which is now said. Where a corner came apart, an edge is
/// off its faces by 0.15 of it or more, in a part that passes as valid and breaks the next Boolean: refused.
/// </summary>
internal static class LooseCorners
{
    // The gap that is said, and the one that is a corner come apart, as shares of the largest radius there. Ordinary corners of 292 fillets: up to
    // 0.07; corners that came apart: 0.15 and more
    private const double Said = 0.01;
    private const double Torn = 0.1;

    // The points looked at along an edge
    private const int Samples = 32;

    /// <summary>A corner whose edges are off their faces: the part's corner, how far, the largest radius there and the edges asked that end at it.</summary>
    private readonly record struct Loose(Vertex Corner, double Off, double Radius, Edge[] Edges);

    /// <summary>A warning for each corner looser than a hundredth of its radius that holds together.</summary>
    public static IEnumerable<Diagnostic> Warnings(Shape solid, Shape made, EdgeFillet[] specs, Func<IReadOnlyList<(Edge Edge, double Reach)>> reaches) =>
        Find(solid, made, specs, reaches).Where(static c => c.Off <= Torn * c.Radius).Select(c => Told(c, Diagnostic.Warning(FilletDiagnostics.CornerPatched,
            $"The fillet's corner at {At(c)}, where rounds meet of which one or more changes its radius, is filled with a smooth patch that isn't held to them: "
            + $"its edges are up to {Number(c.Off)} ({Number(c.Off / c.Radius)} of the radius) off the faces beside them. "
            + "Its volume and distances are out by about as much there; the rounds along the edges are right.")));

    /// <summary>A failure where a corner came apart, or where how far apart it is can't be measured; else null.</summary>
    public static Diagnostic? Problem(Shape solid, Shape made, EdgeFillet[] specs, Func<IReadOnlyList<(Edge Edge, double Reach)>> reaches)
    {
        try
        {
            return Find(solid, made, specs, reaches).Where(static c => c.Off > Torn * c.Radius).Select(static c => (Diagnostic?)Told(c, Diagnostic.Error(DiagnosticCode.InvalidResult,
                $"The fillet's result isn't reliable: the patch that fills its corner at {At(c)}, where rounds meet of which one or more changes its radius, came apart: "
                + $"an edge of it is {Number(c.Off)} ({Number(c.Off / c.Radius)} of the radius) off the faces beside it. Radii nearer to each other at the corner, or smaller ones, may build."))).FirstOrDefault();
        }
        catch (Exception e) when (ExpectedFailures.Is(e))
        {
            return ExpectedFailures.DiagnosticOf(e);
        }
    }

    private static List<Loose> Find(Shape solid, Shape made, EdgeFillet[] specs, Func<IReadOnlyList<(Edge Edge, double Reach)>> reaches)
    {
        List<Loose> found = [];
        if (made.IsDefault || !specs.Any(static s => s.Varies) || !(Validity.LargestTolerance(made) > Said * specs.Min(static s => s.Largest)))
        {
            return found;
        }
        double largest = specs.Max(static s => s.Largest);
        var before = new HashSet<Shape>(solid.AllEdges().Select(static e => (Shape)e), ShapeHasher.Instance);
        (Vertex Vertex, double Radius)[]? corners = null;
        foreach (Edge edge in made.AllEdges())
        {
            if (Tool.Degenerated(edge) || before.Contains(edge) || !(Tool.Tolerance(edge) > Said * specs.Min(static s => s.Largest)))
            {
                continue;
            }
            (double off, Point3D at) = Gap(made, edge);

            // The nearest of the corners where rounds end. A reach is 1 / sin(half the angle) + 1 radii, so half of it is the radius or more
            corners ??= [.. reaches().SelectMany(r => r.Edge.AllVertices().Select(v => (Vertex: v, Radius: Math.Min(largest, r.Reach / 2))))
                                     .GroupBy(static c => (Shape)c.Vertex, ShapeHasher.Instance).Select(static g => (g.First().Vertex, g.Max(static c => c.Radius)))];
            if (corners.Length == 0)
            {
                return found;
            }
            (Vertex corner, double radius) = corners.MinBy(c => c.Vertex.Point.DistanceTo(at));
            if (!(off > Said * radius))
            {
                continue;
            }
            int known = found.FindIndex(c => c.Corner.IsSame(corner));
            if (known < 0)
            {
                found.Add(new Loose(corner, off, radius, [.. specs.Select(static s => s.Edge).Where(e => e.AllVertices().Any(v => v.IsSame(corner)))]));
            }
            else if (off > found[known].Off)
            {
                found[known] = found[known] with { Off = off };
            }
        }
        return found;
    }

    // The most an edge is off the faces it bounds, by its curves on them, and where
    private static (double Off, Point3D At) Gap(Shape made, Edge edge)
    {
        Tool.Range(edge, out double first, out double last);
        var curve = new EdgeCurveAdaptor(edge);
        (double Off, Point3D At) worst = (0, curve.Value((first + last) / 2));
        foreach (Face face in made.AllFaces().Where(f => f.AllEdges().Any(e => e.IsSame(edge))))
        {
            if (Tool.CurveOnSurface(edge, face, out _, out _) is not { } on)
            {
                continue;
            }
            var surface = new FaceSurfaceAdaptor(face);
            for (int i = 0; i <= Samples; i++)
            {
                double t = first + (last - first) * i / Samples;
                Point2D uv = on.Value(t);
                Point3D at = curve.Value(t);
                double off = at.DistanceTo(surface.Value(uv.X, uv.Y));
                worst = off > worst.Off ? (off, at) : worst;
            }
        }
        return worst;
    }

    private static Diagnostic Told(Loose corner, Diagnostic said) =>
        said.WithShapes([corner.Corner, .. corner.Edges.Select(static e => (Shape)e)]).WithValue("radius", corner.Radius).WithValue("off", corner.Off);

    private static string At(Loose corner)
    {
        Point3D p = corner.Corner.Point;
        return $"({Number(p.X, 6)}, {Number(p.Y, 6)}, {Number(p.Z, 6)})";
    }

    private static string Number(double value, int digits = 2) => value.ToString("G" + digits, CultureInfo.InvariantCulture);
}
