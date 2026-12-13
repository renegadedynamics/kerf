// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Foundation;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Topology;

namespace Kerf.Booleans;

/// <summary>
/// Whether a split's pieces of each solid it was given are all of that solid, and no more than it (decision 90301,
/// placeholder). A split only divides: the pieces of a solid fill it, so their volumes sum to its, and none is inside out; and a
/// piece a plane face of the tools passes through is two pieces left as one. A plane through a
/// torus's axis within a few tolerances of its seam broke both, valid and a success: the pieces of a whole torus came back as
/// one of 0.49998 of it (the sliver between the seam and the plane, narrower than a tolerance, lost, and the solid with it), and
/// a half torus came back whole, with the plane's two half discs inside it as internal faces.
/// </summary>
internal static class SplitPieces
{
    // What a solid's pieces' volumes may differ from its by, of its volume: a split moves no face, so the sum is the solid's
    // to the volumes' integration (to 1e-6 of each), as Kerf.Modeling's split by a face measures its pieces (decision 82002)
    internal const double Whole = 1e-5;

    // How far below zero, of its solid's volume, a piece's measured volume may be from the measure's noise alone; past it the
    // piece is inside out (as BooleanVolumes, decision 81004)
    private const double NegativeNoise = 1e-9;

    /// <summary>The error if <paramref name="split"/>, a split of <paramref name="arguments"/>, has a solid's pieces that aren't
    /// all of it, or a piece across a plane face of the tools that covers it; null otherwise. Arguments that are meshes, and
    /// solids whose volume isn't positive, have no rule of volume.</summary>
    internal static Diagnostic? Check(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, ShapeWithHistory<Shape> split)
    {
        foreach (Shape argument in arguments)
        {
            if (argument.IsDefault || MeshParts.Of(argument).HasMesh)
            {
                continue;
            }
            var seen = new HashSet<Shape>(ShapeHasher.Instance);
            for (var solids = new Explorer(argument, ShapeKind.Solid); solids.More(); solids.Next())
            {
                Shape solid = solids.Current();
                if (!seen.Add(solid) || Lost(solid, split) is not { } lost)
                {
                    continue;
                }
                return lost;
            }
        }
        // A piece across a plane face of the tools, which reaches past it all round, lies on both sides of the plane there, so the
        // face passes through it: it is two pieces or more left as one
        if (Across(tools, split.Shape) is { } across)
        {
            return across;
        }
        return null;
    }

    // The error if the pieces the split made of the solid, or the solid itself where it wasn't divided, don't sum to its volume, or
    // one is inside out; null otherwise
    private static Diagnostic? Lost(Shape solid, ShapeWithHistory<Shape> split)
    {
        double whole = BooleanVolumes.VolumeOf(solid);
        if (!(whole > 0))
        {
            return null;
        }
        IReadOnlyList<Shape> images = split.History.Modified(solid);
        if (images.Count == 0 && !split.History.IsRemoved(solid))
        {
            images = [solid];
        }
        double sum = 0;
        int pieces = 0;
        foreach (Shape image in images)
        {
            if (image.Type != ShapeKind.Solid)
            {
                continue;
            }
            double volume = BooleanVolumes.VolumeOf(image);
            if (volume < -NegativeNoise * whole)
            {
                return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                    $"A piece of the split is inside out, its volume {volume:G9}, so the pieces aren't the solid split.")).WithShapes(solid, image);
            }
            sum += volume;
            pieces++;
        }
        return Math.Abs(sum - whole) <= Whole * whole
            ? null
            : Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                $"The split's {pieces} {(pieces == 1 ? "piece" : "pieces")} of a solid measure {sum:G9} together where it measures {whole:G9}, so they aren't all of it."))
                .WithShapes(solid);
    }

    // The error if a solid of the result lies on both sides of a tool's plane face, past ten times its own and the face's largest
    // tolerances, where the face covers all of the solid's box seen along the plane's normal (a plane with no bounds, or a convex
    // face of straight edges around the box's corners), so that it would have cut the solid wherever it lies on both sides; null
    // otherwise
    private static Diagnostic? Across(IReadOnlyList<Shape> tools, Shape result)
    {
        List<(Face Face, Point3D Origin, Vector3D Du, Vector3D Dv, Vector3D Normal, bool Unbounded)>? planes = null;
        foreach (Shape tool in tools)
        {
            for (var faces = new Explorer(tool, ShapeKind.Face); faces.More(); faces.Next())
            {
                Face face = ShapeCasts.Face(faces.Current());
                var surface = new FaceSurfaceAdaptor(face, false);
                if (surface.GetType() != SurfaceKind.Plane)
                {
                    continue;
                }
                surface.D1(0, 0, out Point3D origin, out Vector3D du, out Vector3D dv);
                Vector3D normal = du.Cross(dv);
                if (!(normal.Magnitude > 1e-12))
                {
                    continue;
                }
                var bounded = new FaceSurfaceAdaptor(face, true);
                bool unbounded = Math.Max(Math.Max(-bounded.FirstUParameter(), bounded.LastUParameter()),
                                          Math.Max(-bounded.FirstVParameter(), bounded.LastVParameter())) >= 0.5 * Kerf.Geometry.Tolerances.Infinite;
                if (unbounded || Convex(face, origin, du, dv))
                {
                    (planes ??= []).Add((face, origin, du, dv, normal / normal.Magnitude, unbounded));
                }
            }
        }
        if (planes is null)
        {
            return null;
        }
        IntersectionContext? context = null;
        for (var solids = new Explorer(result, ShapeKind.Solid); solids.More(); solids.Next())
        {
            Shape solid = solids.Current();
            BoundingBox box = solid.BoundsOrThrow(optimal: false);
            if (box.IsEmpty)
            {
                continue;
            }
            double own = Validity.LargestTolerance(solid);
            foreach (var plane in planes)
            {
                double margin = Tolerances * Math.Max(Math.Max(own, Tool.Tolerance(plane.Face)), Kerf.Geometry.Tolerances.Linear);
                context ??= new IntersectionContext();
                if ((plane.Unbounded || Covers(context, plane.Face, plane.Origin, plane.Du, plane.Dv, plane.Normal, box))
                    && BothSides(context, solid, plane.Origin, plane.Normal, margin))
                {
                    return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                        $"A piece of the split lies on both sides of a plane face of the tools, more than {margin:G3} past it, where the face covers it, so the face passes through it and it is two or more pieces left as one."))
                        .WithShapes(solid, plane.Face);
                }
            }
        }
        return null;
    }

    // How many of the largest tolerance past the plane a point must be to lie on a side of it
    private const double Tolerances = 10;

    // The points sampled along each edge, and in each direction of a face's parameters
    private const int EdgeSamples = 16;
    private const int FaceSamples = 6;

    // Whether a plane face of one wire is convex and bounded by straight edges: every vertex on one side of each edge's line
    private static bool Convex(Face face, Point3D origin, Vector3D du, Vector3D dv)
    {
        int wires = 0;
        for (var each = new Explorer(face, ShapeKind.Wire); each.More(); each.Next())
        {
            wires++;
        }
        if (wires != 1)
        {
            return false;
        }
        var corners = new List<(double U, double V)>();
        var lines = new List<((double U, double V) A, (double U, double V) B)>();
        (double, double) Uv(Point3D p) => ((p - origin).Dot(du) / du.Dot(du), (p - origin).Dot(dv) / dv.Dot(dv));
        for (var each = new Explorer(face, ShapeKind.Vertex); each.More(); each.Next())
        {
            corners.Add(Uv(Tool.Pnt(ShapeCasts.Vertex(each.Current()))));
        }
        for (var each = new Explorer(face, ShapeKind.Edge); each.More(); each.Next())
        {
            Edge edge = ShapeCasts.Edge(each.Current());
            var curve = new EdgeCurveAdaptor(edge);
            if (curve.GetType() != CurveKind.Line)
            {
                return false;
            }
            lines.Add((Uv(curve.Value(curve.FirstParameter())), Uv(curve.Value(curve.LastParameter()))));
        }
        foreach (var ((au, av), (bu, bv)) in lines)
        {
            int sign = 0;
            double length = Math.Sqrt((bu - au) * (bu - au) + (bv - av) * (bv - av));
            foreach (var (cu, cv) in corners)
            {
                double cross = (bu - au) * (cv - av) - (bv - av) * (cu - au);
                if (Math.Abs(cross) <= 1e-9 * length * length)
                {
                    continue;
                }
                int s = Math.Sign(cross);
                if (sign != 0 && s != sign)
                {
                    return false;
                }
                sign = s;
            }
        }
        return lines.Count >= 3;
    }

    // Whether the corners of the box, seen along the plane's normal, all lie inside the convex face
    private static bool Covers(IntersectionContext context, Face face, in Point3D origin, in Vector3D du, in Vector3D dv, in Vector3D normal, BoundingBox box)
    {
        for (int i = 0; i < 8; i++)
        {
            var corner = new Point3D((i & 1) == 0 ? box.Minimum.X : box.Maximum.X, (i & 2) == 0 ? box.Minimum.Y : box.Maximum.Y,
                                     (i & 4) == 0 ? box.Minimum.Z : box.Maximum.Z);
            Vector3D offset = corner - origin;
            if (!context.IsPointInFace(face, new Point2D(offset.Dot(du) / du.Dot(du), offset.Dot(dv) / dv.Dot(dv))))
            {
                return false;
            }
        }
        return true;
    }

    // Whether the solid has points of its boundary more than the margin above the plane and more than it below: its vertices,
    // points along its edges, and points of its faces' surfaces in their parameters' box that lie inside the face
    private static bool BothSides(IntersectionContext context, Shape solid, Point3D origin, Vector3D normal, double margin)
    {
        bool above = false, below = false;
        bool Seen(in Point3D p)
        {
            double height = (p - origin).Dot(normal);
            above |= height > margin;
            below |= height < -margin;
            return above && below;
        }
        for (var each = new Explorer(solid, ShapeKind.Vertex); each.More(); each.Next())
        {
            if (Seen(Tool.Pnt(ShapeCasts.Vertex(each.Current()))))
            {
                return true;
            }
        }
        var edges = new HashSet<Shape>(ShapeHasher.Instance);
        for (var each = new Explorer(solid, ShapeKind.Edge); each.More(); each.Next())
        {
            Edge edge = ShapeCasts.Edge(each.Current());
            if (!edges.Add(edge) || Tool.Degenerated(edge))
            {
                continue;
            }
            var curve = new EdgeCurveAdaptor(edge);
            double first = curve.FirstParameter(), last = curve.LastParameter();
            for (int i = 1; i < EdgeSamples; i++)
            {
                if (Seen(curve.Value(first + (last - first) * i / EdgeSamples)))
                {
                    return true;
                }
            }
        }
        var faces = new HashSet<Shape>(ShapeHasher.Instance);
        for (var each = new Explorer(solid, ShapeKind.Face); each.More(); each.Next())
        {
            Face face = ShapeCasts.Face(each.Current());
            if (!faces.Add(face))
            {
                continue;
            }
            var surface = new FaceSurfaceAdaptor(face, true);
            double u0 = surface.FirstUParameter(), u1 = surface.LastUParameter(), v0 = surface.FirstVParameter(), v1 = surface.LastVParameter();
            if (!(u1 - u0 < Kerf.Geometry.Tolerances.Infinite && v1 - v0 < Kerf.Geometry.Tolerances.Infinite))
            {
                continue;
            }
            for (int i = 0; i < FaceSamples; i++)
            {
                for (int j = 0; j < FaceSamples; j++)
                {
                    double u = u0 + (u1 - u0) * (i + 0.5) / FaceSamples, v = v0 + (v1 - v0) * (j + 0.5) / FaceSamples;
                    Point3D p = surface.Value(u, v);
                    double height = (p - origin).Dot(normal);
                    // Only a point on a side not yet seen is asked whether it's in the face: the face's box of parameters reaches past it
                    if ((height > margin && !above) || (height < -margin && !below))
                    {
                        if (context.IsPointInFace(face, new Point2D(u, v)) && Seen(p))
                        {
                            return true;
                        }
                    }
                }
            }
        }
        return false;
    }
}
