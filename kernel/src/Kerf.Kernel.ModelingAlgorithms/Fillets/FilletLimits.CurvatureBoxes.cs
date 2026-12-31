// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Geometry.Bounds.Computation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

// The boxes by which a curvature-continuous round passes over what is far from it (lane FSH, decision 195404). A shape's own box may be read from places tried along a spline,
// and be short of a thin ridge between two of them, and still be said to be known; so may the boxes the search for the nearest points goes by
internal static partial class FilletLimits
{
    // A box proved to hold the shape, its tolerances included: closed forms for lines, conics and the surfaces of straight lines and circles, the poles for splines, and for an
    // offset its basis's box and the offset's own distance. None where any part of it is of another kind. What has none is never passed over
    private static BoundingBox? Held(Shape shape)
    {
        var all = new Box();
        foreach (Face face in shape.AllFaces())
        {
            if (HeldFace(face, out _) is not { } box)
            {
                return null;
            }
            all.Add(box);
        }
        for (var others = new Explorer(shape, ShapeKind.Edge, ShapeKind.Face); others.More(); others.Next())
        {
            if (HeldEdge(ShapeCasts.Edge(others.Current()), out _) is not { } box)
            {
                return null;
            }
            all.Add(box);
        }
        foreach (Vertex vertex in shape.AllVertices())
        {
            all.Add(Around(vertex));
        }
        if (all.IsVoid || all.IsOpen)
        {
            return null;
        }
        all.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
        return double.IsFinite(x0 + y0 + z0 + x1 + y1 + z1) ? new BoundingBox(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)) : null;
    }

    private static Box Around(Vertex vertex)
    {
        var box = new Box();
        box.Add(Tool.Pnt(vertex));
        box.Enlarge(Tool.Tolerance(vertex));
        return box;
    }

    // An edge's box and whether it is as close as the curve's own (an offset's isn't)
    private static Box? HeldEdge(Edge edge, out bool close)
    {
        close = true;
        if (Tool.Degenerated(edge))
        {
            return new Box();
        }
        if (Tool.Curve(edge, out Placement at, out double first, out double last) is not { } curve || at.Transform.ScaleFactor != 1
            || HeldCurve((Curve3D)curve.Transformed(at.Transform), first, last, out close) is not { } box)
        {
            return null;
        }
        box.Enlarge(box.GetGap() + Tool.Tolerance(edge));
        return box;
    }

    private static Box? HeldCurve(Curve3D curve, double first, double last, out bool close, ProvedBudget? budget = null)
    {
        double more = 0;
        while (curve is TrimmedCurve3D or OffsetCurve3D)
        {
            more += curve is OffsetCurve3D offset ? Math.Abs(offset.Offset) : 0;
            curve = curve is TrimmedCurve3D trimmed ? trimmed.BasisCurve : ((OffsetCurve3D)curve).BasisCurve;
        }
        close = more == 0;
        if (!double.IsFinite(first) || !double.IsFinite(last) || !(Math.Abs(first) < 1e50) || !(Math.Abs(last) < 1e50))
        {
            return null;
        }
        Box? box = curve switch
        {
            LineCurve3D or CircleCurve3D or EllipseCurve3D => new CurveBounds(curve).Box(first, last, 0),
            BSplineCurve3D spline => Of(ProvedBounds.Curve(spline, first, last, budget)),
            BezierCurve3D bezier => Of(ProvedBounds.Curve(bezier, first, last, budget)),
            _ => null,
        };
        if (box is not { } known || known.IsVoid || known.IsOpen)
        {
            return null;
        }
        known.Enlarge(known.GetGap() + more);
        return known;
    }

    private static Box? Of(ProvedBox? proved)
    {
        if (proved is not { Outer: var o })
        {
            return null;
        }
        var box = new Box();
        box.Add(new Point3D(o[0], o[1], o[2]));
        box.Add(new Point3D(o[3], o[4], o[5]));
        return box;
    }

    private static Box? HeldFace(Face face, out bool close)
    {
        close = true;
        if (Tool.Surface(face, out Placement at) is not { } given || at.Transform.ScaleFactor != 1)
        {
            return null;
        }
        var surface = (Surface)given.Transformed(at.Transform);
        double more = 0;
        while (surface is TrimmedSurface or OffsetSurface)
        {
            more += surface is OffsetSurface offset ? Math.Abs(offset.Offset) : 0;
            surface = surface is TrimmedSurface trimmed ? trimmed.BasisSurface : ((OffsetSurface)surface).BasisSurface;
        }
        close = more == 0;
        Box? found;
        if (more == 0 && Kerf.Engine.Measurement.Bounds.EdgesBound(face))
        {
            // Ruled by straight lines, so no further out anywhere than on its boundary
            var edges = new Box();
            foreach (Edge edge in face.AllEdges())
            {
                if (HeldEdge(edge, out bool near) is not { } one)
                {
                    return null;
                }
                close &= near;
                edges.Add(one);
            }
            foreach (Vertex vertex in face.AllVertices())
            {
                edges.Add(Around(vertex));
            }
            found = edges;
        }
        else if (!Kerf.Engine.Measurement.Bounds.ProvedReach(face, out double u1, out double u2, out double v1, out double v2))
        {
            return null;
        }
        else
        {
            found = surface switch
            {
                PlaneSurface or CylindricalSurface or ConicalSurface or SphericalSurface or ToroidalSurface or BSplineSurface or BezierSurface =>
                    new SurfaceBounds(surface).Box(u1, u2, v1, v2, 0),
                ExtrusionSurface swept => Along(swept, u1, u2, v1, v2),
                RevolutionSurface turned => Round(turned, v1, v2),
                _ => null,
            };
        }
        if (found is not { } box || box.IsVoid || box.IsOpen)
        {
            return null;
        }
        box.Enlarge(Math.Max(box.GetGap(), Tool.Tolerance(face)) + more);
        return box;
    }

    private static Box? Along(ExtrusionSurface surface, double u1, double u2, double v1, double v2, ProvedBudget? budget = null)
    {
        if (HeldCurve(surface.BasisCurve, u1, u2, out _, budget) is not { } section)
        {
            return null;
        }
        section.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
        var box = new Box();
        foreach (double v in new[] { v1, v2 })
        {
            Vector3D by = new Vector3D(surface.Direction) * v;
            box.Add(new Point3D(x0, y0, z0) + by);
            box.Add(new Point3D(x1, y1, z1) + by);
        }
        return box;
    }

    // All the way round: no point of the outline's box is further from the axis, or higher or lower along it, than one of its corners
    private static Box? Round(RevolutionSurface surface, double v1, double v2)
    {
        if (HeldCurve(surface.BasisCurve, v1, v2, out _) is not { } outline)
        {
            return null;
        }
        outline.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
        Vector3D along = new(surface.Axis.Direction);
        double low = double.PositiveInfinity, high = double.NegativeInfinity, radius = 0;
        foreach (double x in new[] { x0, x1 })
        {
            foreach (double y in new[] { y0, y1 })
            {
                foreach (double z in new[] { z0, z1 })
                {
                    Vector3D from = new(surface.Axis.Origin, new Point3D(x, y, z));
                    (low, high, radius) = (Math.Min(low, from.Dot(along)), Math.Max(high, from.Dot(along)), Math.Max(radius, from.Cross(along).Magnitude));
                }
            }
        }
        static double Wide(double n) => Math.Sqrt(Math.Max(0, 1 - n * n));
        Vector3D outward = new Vector3D(Wide(along.X), Wide(along.Y), Wide(along.Z)) * radius;
        var box = new Box();
        foreach (double h in new[] { low, high })
        {
            Point3D centre = surface.Axis.Origin + along * h;
            box.Add(centre + outward);
            box.Add(centre - outward);
        }
        return box;
    }

    // How far any face's or edge's box, as the search for the nearest points reads them, may be short of the face or edge: such a search passes over what its boxes part, so its
    // distance is only as good as they are. Endless where that can't be told, as for an offset
    private static double Short(Shape shape)
    {
        double most = 0;
        foreach (Face face in shape.AllFaces())
        {
            if (HeldFace(face, out bool close) is not { } held || !close || !RangeRead(face))
            {
                return double.PositiveInfinity;
            }
            // Those are read in closed form or by their poles in both
            Surface surface = Tool.Surface(face, out Placement at)!;
            while (surface is TrimmedSurface trimmed)
            {
                surface = trimmed.BasisSurface;
            }
            if (surface is RevolutionSurface turned && !Kerf.Engine.Measurement.Bounds.EdgesBound(face))
            {
                // Read by its outline's box, as it lies or in the surface's own axes, turned as far as the face goes, where the proved one is taken all the way round
                most = Math.Max(most, Math.Max(OfOutline(face, turned), OfOutline(face, (RevolutionSurface)turned.Transformed(at.Transform))));
            }
            else if (surface is not (SphericalSurface or ToroidalSurface or BSplineSurface or BezierSurface))
            {
                most = Math.Max(most, Read((Shape)face, held));
            }
        }
        foreach (Edge edge in shape.AllEdges())
        {
            if (HeldEdge(edge, out bool close) is not { } held || !close)
            {
                return double.PositiveInfinity;
            }
            if (!held.IsVoid)
            {
                most = Math.Max(most, Read((Shape)edge, held));
            }
        }
        return most;

        static double Read(Shape part, Box held)
        {
            var read = new Box();
            Kerf.Engine.Measurement.Bounds.Add(part, ref read, useTriangulation: false);
            return Missed(read, held);
        }

        // A box short by so much along each of its axes is short by up to the diagonal of that when turned
        static double OfOutline(Face face, RevolutionSurface surface)
        {
            Curve3D outline = surface.BasisCurve;
            while (outline is TrimmedCurve3D trimmed)
            {
                outline = trimmed.BasisCurve;
            }
            return Kerf.Engine.Measurement.Bounds.ProvedReach(face, out _, out _, out double v1, out double v2) && HeldCurve(outline, v1, v2, out bool close) is { } held && close
                ? 2 * Math.Max(0, Missed(new CurveBounds(outline).Box(v1, v2, 0), held)) : double.PositiveInfinity;
        }

        static double Missed(Box read, Box held)
        {
            if (read.IsVoid)
            {
                return double.PositiveInfinity;
            }
            held.Get(out double x0, out double y0, out double z0, out double x1, out double y1, out double z1);
            read.Get(out double a0, out double b0, out double c0, out double a1, out double b1, out double c1);
            double missed = Math.Max(Math.Max(Math.Max(a0 - x0, b0 - y0), c0 - z0), Math.Max(Math.Max(x1 - a1, y1 - b1), z1 - c1));
            return double.IsNaN(missed) ? double.PositiveInfinity : missed;
        }
    }

    // Whether the search takes a face over all of its own range: it goes by the box of its edges' curves in the surface's parameters, which holds them where each is a line, a conic or a
    // spline there (closed forms and the poles), cut to the surface's own bounds, past which a face may still go
    private static bool RangeRead(Face face)
    {
        if (!Kerf.Engine.Measurement.Bounds.ProvedReach(face, out _, out _, out _, out _))
        {
            return false;
        }
        Kerf.Engine.Topology.Tools.BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        Kerf.Engine.Topology.Tools.BrepTools.ReachedUVBounds(face, out double a0, out double a1, out double b0, out double b1);
        double slack = 1e-9 * (1 + Math.Max(Math.Abs(u1 - u0), Math.Abs(v1 - v0)));
        return u0 - a0 <= slack && a1 - u1 <= slack && v0 - b0 <= slack && b1 - v1 <= slack;
    }

    // What a refusal says of a shape that no search can clear, or nothing
    private static string Unread(Shape shape)
    {
        if (!Plain(shape) && double.IsFinite(Short(shape)))
        {
            return ": it is a spline or is bounded by one, and isn't shown to be clear by some 0.01 mm";
        }
        if (double.IsFinite(Short(shape)))
        {
            return "";
        }
        bool offset = shape.AllFaces().Any(static f => Tool.Surface(f, out _) is OffsetSurface or TrimmedSurface { BasisSurface: OffsetSurface })
            || shape.AllEdges().Any(static e => Tool.Curve(e, out _, out _, out _) is OffsetCurve3D or TrimmedCurve3D { BasisCurve: OffsetCurve3D });
        if (!offset && shape.AllFaces().Any(static f => !RangeRead(f)))
        {
            return ": how far it goes on its own surface can't be told surely";
        }
        return offset ? ": it is, or is bounded by, an offset of another surface or curve, which can't be checked so close by for a thin ridge or fin"
            : ": it is of a kind that can't be checked so close by for a thin ridge or fin";
    }

    // The shape without its meshes, whose boxes the search would read in place of the surfaces'
    private static Shape Bare(Shape shape) =>
        shape.AllFaces().Any(static f => Tool.Triangulation(f, out _) is not null) || shape.AllEdges().Any(static e => Tool.Polygon3D(e, out _) is not null)
            ? new Kerf.Engine.Construction.Api.Copy(shape, copyGeom: false, copyMesh: false).Shape() : shape;
}
