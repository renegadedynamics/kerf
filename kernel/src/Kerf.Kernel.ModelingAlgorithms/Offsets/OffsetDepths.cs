// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Construction;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// Whether the edges inside a wall made inwards from a solid with openings are the thickness from the faces it keeps (decision
/// 87904). At an opening the engine cuts the inner faces in the order the outer ones meet; where the inner ones meet in another
/// order it leaves the wall thin or thick in a strip beside their edges, which points across a face can miss.
/// </summary>
/// <remarks>
/// No point of the void is nearer a kept face than the thickness, whichever the join. With round joins, or where no edge is
/// concave (the joins then make the same void), every point of its boundary is the thickness away and no further, but where
/// the nearest point of the solid is on an opening's edge, past which the walls are carried on. An opening's round falls away
/// from it, and the walls beneath go straight in (decision 75003), nearer than the thickness, so none is measured to it.
/// </remarks>
internal static class OffsetDepths
{
    // Where along an edge it is measured: its ends (each shared by three edges or more) and its middle
    private static readonly double[] Along = [0, 0.5, 1];

    // How much of the thickness an edge may be off: a fault this finds is far larger, and finer ones are for the points across the faces
    private const double Share = 1e-3;

    internal static Diagnostic? Check(Shape input, IReadOnlyCollection<Face> openings, double distance, JoinKind join, Shape result, string what)
    {
        if (distance >= 0 || openings.Count == 0)
        {
            return null;
        }
        double asked = -distance;
        var left = new HashSet<Shape>(openings.Select(static o => (Shape)o), ShapeComparer.Same);
        foreach (Face opening in openings)
        {
            left.UnionWith(OffsetPlugs.Rounds(input, opening, distance));
        }
        Face[] faces = [.. input.AllFaces()], kept = [.. faces.Where(f => !left.Contains(f))];
        if (kept.Length == 0)
        {
            return null;
        }
        var skin = new FaceDistances(faces);
        var from = new FaceDistances(kept);
        // A round left out can be the nearest, so only too near can be told
        bool exact = left.Count == openings.Count && (join == JoinKind.Arc || !OffsetReach.AnyConcave(input));
        HashSet<Shape>? rims = null;
        var tried = new HashSet<Shape>(ShapeComparer.Same);
        foreach (Edge edge in result.AllEdges())
        {
            if (edge.IsDegenerate || !tried.Add(edge) || Tool.Curve(edge, out double first, out double last) is not { } curve)
            {
                continue;
            }
            double allowed = Math.Max(Share * asked, 10 * edge.AllVertices().Select(static v => Tool.Tolerance(v)).Append(Tool.Tolerance(edge)).Max());
            foreach (double part in Along)
            {
                Point3D p = curve.Value(first + part * (last - first));
                if (from.To(p) is not { } away || Math.Abs(away - asked) <= allowed || !(away < asked || exact)
                    || !(skin.To(p) > allowed) || (away > asked && ByAnOpening(p)))
                {
                    continue;
                }
                return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                    $"{what} is wrong: its wall is {away:G4} thick at ({p.X:G6}, {p.Y:G6}, {p.Z:G6}), where {asked:G4} was asked."));
            }
        }
        return null;

        // Whether the nearest point of the kept faces is on an opening's edge or can't be told
        bool ByAnOpening(Point3D p)
        {
            rims ??= new HashSet<Shape>(openings.SelectMany(static o => o.AllEdges().Select(static e => (Shape)e).Concat(o.AllVertices().Select(static v => (Shape)v))), ShapeComparer.Same);
            Vertex at = ShapeFactory.VertexAt(p);
            double nearest = double.PositiveInfinity;
            bool rim = true;
            foreach (Face face in kept)
            {
                if (!face.Distance(at).TryGetValue(out DistanceResult? found) || found.Solutions.IsDefaultOrEmpty)
                {
                    return true;
                }
                if (found.Value < nearest + 1e-7)
                {
                    bool here = found.Solutions.Any(s => rims.Contains(s.FeatureA));
                    rim = found.Value < nearest - 1e-7 ? here : rim || here;
                    nearest = Math.Min(nearest, found.Value);
                }
            }
            return rim;
        }
    }
}
