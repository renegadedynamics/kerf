// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Library;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Healing;

// The marks of HealingOperations.MarkSmoothEdges (decision 86406): an edge is smooth where its two faces' normals agree all along it,
// its ends included, proved by SmoothProof. A few places are looked at first, to be done with a real corner quickly. OCCT's own test
// (BRepLib::ContinuityOfFaces) only says how smooth. Alone it won't do: it looks at places, and a crease may lie between them; it
// compares the surfaces' derivatives square to the edge in their parameters, which aren't square to it in space where a surface is
// sheared, so it passes over a tapered loft's corners, tangent to rounding; and it leaves out the edge's ends.
internal static class SmoothEdges
{
    private const int Samples = 5;

    /// <summary>Marks the shape's smooth edges, in place: for a working overlay.</summary>
    internal static void Mark(in Shape shape, double within)
    {
        var builder = new BrepBuilder();
        var facesOf = new Dictionary<Shape, List<Face>>(ShapeHasher.Instance);
        foreach (Face face in shape.AllFaces())
        {
            foreach (Edge edge in face.AllEdges())
            {
                if (!facesOf.TryGetValue(edge, out List<Face>? of))
                {
                    facesOf.Add(edge, of = []);
                }
                if (!of.Any(f => f.IsSame(face)))
                {
                    of.Add(face);
                }
            }
        }
        foreach ((Shape key, List<Face> faces) in facesOf)
        {
            Edge edge = ShapeCasts.Edge(key);
            // One face: its seam, where it has the edge twice
            if (faces.Count > 2 || Tool.Degenerated(edge) || (faces.Count == 1 && !Tool.IsClosed(edge, faces[0])))
            {
                continue;
            }
            (Face one, Face other) = (faces[0], faces[^1]);
            if (Tool.Continuity(edge, one, other) <= Continuity.C0 && Meet(edge, one, other, within))
            {
                Continuity level = BrepLibrary.ContinuityOfFaces(edge, one, other, within);
                builder.Continuity(edge, one, other, level > Continuity.C0 ? level : Continuity.G1);
            }
        }
    }

    // Whether the faces' normals, each out of its face's own side, agree all along the edge
    private static bool Meet(Edge edge, Face one, Face other, double within)
    {
        // A seam's other side is the edge reversed
        Edge back = one.IsSame(other) ? ShapeCasts.Edge(edge.Reversed()) : edge;
        double apart = 2 * Math.Max(Precision.Confusion(), Tool.Tolerance(edge));
        for (int i = 0; i < Samples; i++)
        {
            double at = (double)i / (Samples - 1);
            (Point3D Point, Vector3D? Normal) a = On(edge, one, at), b = On(back, other, at);
            if (!(a.Point.DistanceTo(b.Point) <= apart))
            {
                return false;
            }
            if (a.Normal is not { } an || b.Normal is not { } bn)
            {
                // A tip, where a surface has no normal: judged by the edge up to it
                if (i is 0 or Samples - 1)
                {
                    continue;
                }
                return false;
            }
            if (!(an.AngleTo(bn).Radians <= within))
            {
                return false;
            }
        }
        return SmoothProof.Agree(edge, one, back, other, within, apart);
    }

    private static (Point3D Point, Vector3D? Normal) On(Edge edge, Face face, double at)
    {
        if (Tool.CurveOnSurface(edge, face, out double first, out double last) is not { } pcurve || Tool.Surface(face) is not { } surface)
        {
            return (new Point3D(double.NaN, double.NaN, double.NaN), null);
        }
        Point2D uv = pcurve.Value(first + (last - first) * at);
        surface.D1(uv.X, uv.Y, out Point3D point, out Vector3D du, out Vector3D dv);
        Vector3D normal = du.Cross(dv);
        if (!(normal.Magnitude > 1e-9 * du.Magnitude * dv.Magnitude))
        {
            return (point, null);
        }
        return (point, face.Orientation == Orientation.Reversed ? normal.Reversed() : normal);
    }
}
