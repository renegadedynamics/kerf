// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Library;
using Kerf.Engine.Healing.Custom;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// The faces round some edges that are flat but not planes, such as the splines a loft makes of flat walls, given their planes, and the straight
/// splines between flat faces their lines: the same shape, to the tolerance, in the form the constructions between planes read (lane CRN;
/// decision 189603). Nothing else of the shape changes.
/// </summary>
internal sealed class FlatSplines : CustomModification
{
    private readonly Dictionary<Shape, Plane3D> _planes = new(ShapeHasher.Instance);
    private readonly Dictionary<Shape, Line3D> _lines = new(ShapeHasher.Instance);
    private readonly HashSet<Shape> _copied = new(ShapeHasher.Instance);

    private FlatSplines()
    {
    }

    /// <summary>The shape so read, and what became of its faces, edges and vertices; null where there's nothing to read.</summary>
    public static (Shape Shape, History History, Func<Shape, Shape> Of)? Read(Shape shape, IEnumerable<Edge> edges)
    {
        var flat = new FlatSplines();
        var neighbours = new FilletLimits.Neighbours(shape);
        var near = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (Vertex vertex in edges.SelectMany(static e => e.AllVertices()))
        {
            near.UnionWith(neighbours.Faces(vertex).Select(static f => (Shape)f));
        }
        var isPlane = new Dictionary<Shape, bool>(ShapeHasher.Instance);
        foreach (Shape each in near)
        {
            Cancellation.ThrowIfRequested();
            Face face = ShapeCasts.Face(each);
            if (PlaneOf(face) is { } plane)
            {
                flat._planes[face] = plane;
            }
        }
        foreach (Edge edge in near.SelectMany(static f => ShapeCasts.Face(f).AllEdges()))
        {
            if (!flat._lines.ContainsKey(edge) && neighbours.Faces(edge).All(f => flat._planes.ContainsKey(f) || IsPlane(f)) && LineOf(edge) is { } line)
            {
                flat._lines[edge] = line;
            }
        }
        if (flat._planes.Count == 0 && flat._lines.Count == 0)
        {
            return null;
        }
        flat._copied.UnionWith(flat._planes.Keys.SelectMany(static f => ShapeCasts.Face(f).AllEdges()).Select(static e => (Shape)e));
        flat._copied.UnionWith(flat._lines.Keys);
        var modifier = new Modifier(shape);
        modifier.Perform(flat);
        if (!modifier.IsDone)
        {
            return null;
        }
        var history = new History();
        foreach (Shape old in shape.AllFaces().Select(static f => (Shape)f).Concat(shape.AllEdges().Select(static e => (Shape)e)).Concat(shape.AllVertices().Select(static v => (Shape)v)))
        {
            Shape now = modifier.InternalModifiedShape(old);
            if (!now.IsSame(old))
            {
                history.AddModified(old, now);
            }
        }
        return (modifier.InternalModifiedShape(shape), history, s => modifier.InternalModifiedShape(s));

        bool IsPlane(Face face)
        {
            if (!isPlane.TryGetValue(face, out bool known))
            {
                isPlane[face] = known = Tool.Surface(face, out _) is PlaneSurface;
            }
            return known;
        }
    }

    // The plane of a face that is flat within the tolerance but not on a plane surface, facing as its surface does
    private static Plane3D? PlaneOf(Face face)
    {
        if (Tool.Surface(face) is not { } surface || surface is PlaneSurface or ElementarySurface)
        {
            return null;
        }
        while (surface is TrimmedSurface trimmed)
        {
            surface = trimmed.BasisSurface;
        }
        Direction3D normal;
        if (((surface as BSplineSurface)?.InternalPoles() ?? (surface as BezierSurface)?.InternalPoles()) is { } poles)
        {
            // By its poles, which hold it: IsPlanarSurface takes the root of an inertia, and a wall 60 long that is flat to the last bit fails it by round-off
            var points = new List<Point3D>();
            for (int i = poles.LowerRow(); i <= poles.UpperRow(); i++)
            {
                for (int j = poles.LowerCol(); j <= poles.UpperCol(); j++)
                {
                    points.Add(poles[i, j]);
                }
            }
            Point3D a = points[0], b = points.MaxBy(p => p.DistanceTo(a));
            Vector3D across = points.Select(p => new Vector3D(a, b).Cross(new Vector3D(a, p))).MaxBy(static v => v.Magnitude);
            if (a.DistanceTo(b) <= Precision.Confusion() || across.Magnitude <= Precision.Confusion() * a.DistanceTo(b))
            {
                return null;
            }
            normal = new Direction3D(across);
            if (points.Any(p => Math.Abs(new Vector3D(a, p).Dot(new Vector3D(normal))) > Precision.Confusion()))
            {
                return null;
            }
        }
        else if (new IsPlanarSurface(surface, Precision.Confusion()) is { IsPlanar: true } flat)
        {
            normal = flat.Plan().Axis.Direction;
        }
        else
        {
            return null;
        }
        BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
        surface.D1((u1 + u2) / 2, (v1 + v2) / 2, out Point3D at, out Vector3D alongU, out Vector3D alongV);
        Vector3D out1 = alongU.Cross(alongV);
        if (out1.Magnitude <= 1e-12 * Math.Max(1, alongU.Magnitude * alongV.Magnitude))
        {
            return null;
        }
        return new Plane3D(at, new Vector3D(normal).Dot(out1) < 0 ? normal.Reversed() : normal);
    }

    // The line of an edge that is straight within the tolerance and runs one way along it, but isn't on a line: read from its spline's poles
    private static Line3D? LineOf(Edge edge)
    {
        if (Tool.Degenerated(edge) || Tool.Curve(edge, out double first, out double last) is not { } curve)
        {
            return null;
        }
        while (curve is TrimmedCurve3D trimmed)
        {
            curve = trimmed.BasisCurve;
        }
        Point3D[] poles;
        switch (curve)
        {
            case BSplineCurve3D spline:
                poles = [.. spline.ControlPoints];
                break;
            case BezierCurve3D bezier:
                poles = [.. bezier.ControlPoints];
                break;
            default:
                return null;
        }
        Point3D start = curve.Value(first), end = curve.Value(last);
        if (start.DistanceTo(end) <= Precision.Confusion())
        {
            return null;
        }
        var line = new Line3D(start, new Direction3D(new Vector3D(start, end)));
        var along = new Vector3D(line.Direction);
        for (int i = 0; i < poles.Length; i++)
        {
            if (line.DistanceTo(poles[i]) > Precision.Confusion() || (i > 0 && new Vector3D(poles[i - 1], poles[i]).Dot(along) < 0))
            {
                return null;
            }
        }
        return line;
    }

    /// <inheritdoc/>
    public override bool NewSurface(in Face f, out Surface? s, out Placement l, out double tol, out bool revWires, out bool revFace)
    {
        (s, l, tol, revWires, revFace) = (null, new Placement(), 0, false, false);
        if (!_planes.TryGetValue(f, out Plane3D plane))
        {
            return false;
        }
        s = new PlaneSurface(plane);
        tol = Tool.Tolerance(f);
        return true;
    }

    /// <inheritdoc/>
    public override bool NewCurve(in Edge e, out Curve3D? c, out Placement l, out double tol)
    {
        (c, l, tol) = (null, new Placement(), 0);
        if (!_copied.Contains(e))
        {
            return false;
        }
        c = _lines.TryGetValue(e, out Line3D line) ? new LineCurve3D(line) : (Curve3D?)Tool.Curve(e, out l, out _, out _)?.Copy();
        tol = Tool.Tolerance(e);
        return true;
    }

    /// <inheritdoc/>
    public override bool NewPoint(in Vertex v, out Point3D p, out double tol)
    {
        (p, tol) = (default, 0);
        return false;
    }

    /// <inheritdoc/>
    public override bool NewCurve2d(in Edge e, in Face f, in Edge newE, in Face newF, out Curve2D? c, out double tol)
    {
        (c, tol) = (null, 0);
        if (!_copied.Contains(e))
        {
            return false;
        }
        tol = Tool.Tolerance(e);
        bool isLine = _lines.TryGetValue(e, out Line3D line);
        Plane3D? on = _planes.TryGetValue(f, out Plane3D plane) ? plane : isLine && Tool.Surface(f) is PlaneSurface own ? own.Plane : null;
        c = on is { } flat
            ? (isLine ? new LineCurve3D(line) : Tool.Curve(e, out _, out _)) is { } curve ? Kerf.Engine.Geometry.Api.Projections.To2d(curve, flat) : null
            : (Curve2D?)Tool.CurveOnSurface(e, f, out _, out _)?.Copy();
        return true;
    }

    /// <inheritdoc/>
    public override bool NewParameter(in Vertex v, in Edge e, ref double p, ref double tol)
    {
        if (!_lines.TryGetValue(e, out Line3D line) || Tool.Curve(e, out _, out _) is not { } curve)
        {
            return false;
        }
        p = new Vector3D(line.Origin, curve.Value(Tool.Parameter(v, e))).Dot(new Vector3D(line.Direction));
        tol = Tool.Tolerance(v);
        return true;
    }

    /// <inheritdoc/>
    public override Continuity Continuity(in Edge e, in Face f1, in Face f2, in Edge newE, in Face newF1, in Face newF2) => Tool.Continuity(e, f1, f2);
}
