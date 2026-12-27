// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Construction;

/// <summary>
/// A frame near an operation's inputs, for shapes drawn near the origin and placed far from it: the operation runs with
/// everything it was given moved by <see cref="Into"/>, and what it makes is taken out by <see cref="MovedBack(Shape)"/>. No
/// coordinate is rounded, and a sub-shape moved in and back is the same one (<see cref="Shape.IsSame"/>).
/// </summary>
/// <remarks>
/// <para>
/// The algorithms' tolerances are absolute, 1e-7 above all, and a coordinate 100 km from the origin is rounded to 1.5e-8. The
/// modeling layer's Booleans, splits, cleans, offsets, extrusions, revolutions, chamfers and fillets run in one of these where
/// <see cref="For"/> gives it; the kernel's own operations work where the shapes are, so a caller of theirs who wants one asks
/// for it here. Every place given with an operation (a point, a plane, an axis, a target) has to be moved with the shapes.
/// </para>
/// <para>
/// <see cref="For"/> gives one where the shapes together are further than 1,024 times their size from the origin, and each has
/// a placement that took it there. A shape whose own geometry was drawn far off is left where it is: its coordinates are
/// rounded already, and moving it by a placement makes the algorithms do no better.
/// </para>
/// <para>
/// Fillets, offsets and thickenings of the kernel have a frame of their own for shapes drawn far off, which moves a copy. It
/// doesn't act inside one of these, as everything is near there.
/// </para>
/// </remarks>
public sealed partial class LocalFrame
{
    // The frame messages are written in on this flow, by its way back; an ended scope is passed over to its parent
    private static readonly AsyncLocal<AmbientScope<LocalFrame>?> Innermost = new();

    private LocalFrame(Vector3D shift)
    {
        Into = new Placement(new ShiftDatum(Placement.Translation(shift).Transform));
        Back = Into.Inverted();
        _back = new Vector3D(-shift.X, -shift.Y, -shift.Z);
    }

    private readonly Vector3D _back;

    /// <summary>The placement that moves what the operation was given near the origin: a translation by whole numbers of a power
    /// of two at least the shapes' size, which adds to a coordinate and takes back without rounding.</summary>
    public Placement Into { get; }

    /// <summary><see cref="Into"/>'s own inverse, which cancels with it: for points, planes and axes met in the frame. Shapes are taken out by <see cref="MovedBack(Shape)"/>, which keeps it out of their placements.</summary>
    public Placement Back { get; }

    /// <summary>
    /// The frame for an operation on <paramref name="shapes"/>, all of them that take part; null where the operation should run
    /// where they are: near the origin, or drawn far from it rather than placed there, or already in a frame on this flow
    /// (<see cref="Use"/>), or with no bounds.
    /// </summary>
    /// <exception cref="ArgumentNullException"><paramref name="shapes"/> is null.</exception>
    public static LocalFrame? For(IEnumerable<Shape> shapes)
    {
        KernelArgumentNullException.ThrowIfNull(shapes);
        if (AmbientScope<LocalFrame>.Live(Innermost.Value) is not null)
        {
            return null;
        }
        var leaves = new List<Shape>();
        foreach (Shape shape in shapes)
        {
            AddLeaves(shape, leaves);
        }
        if (leaves.Count == 0 || CertainlyNear(leaves))
        {
            return null;
        }

        // Each shape's own box, as drawn, and all of them where they are placed
        var drawn = new BoundingBox[leaves.Count];
        BoundingBox all = BoundingBox.Empty;
        double reach;
        try
        {
            if (DrawnReach(leaves) is not { } found)
            {
                return null;
            }
            reach = found;
            for (int i = 0; i < drawn.Length; i++)
            {
                Shape leaf = leaves[i];
                drawn[i] = leaf.MovedAsPlacement(leaf.Placement.Inverted()).BoundsOrThrow(optimal: false);
                if (!drawn[i].IsEmpty)
                {
                    all = all.Union(drawn[i].Transformed(leaf.Placement.Transform));
                }
            }
        }
        catch (Exception e) when (e is not OutOfMemoryException and not OperationCanceledException)
        {
            return null;
        }
        if (ShiftOf(all) is not { } shift)
        {
            return null;
        }
        double near = FarFactor * all.Minimum.DistanceTo(all.Maximum);
        return reach <= near ? new LocalFrame(shift) : null;
    }

    /// <summary>Says that work on this flow runs in this frame, until disposed: messages written meanwhile give their points where
    /// the shapes are, and no second frame is opened inside it.</summary>
    public Scope Use() => new(AmbientScope<LocalFrame>.Open(Innermost, this));

    /// <summary>Where <paramref name="point"/>, met by the work running, is outside its frame: for a message. The point itself where
    /// no frame is in use.</summary>
    public static Point3D InWorld(Point3D point) =>
        AmbientScope<LocalFrame>.Live(Innermost.Value) is { } scope ? point + scope.Value._back : point;

    /// <summary>As the form above, a shape's placement.</summary>
    public static Placement InWorld(Placement placement) =>
        AmbientScope<LocalFrame>.Live(Innermost.Value) is { } scope ? scope.Value.Back * placement : placement;

    /// <summary>
    /// A point as a message gives it, "(10, 0, 0)", where it is outside the frame in use: every point in the messages of the
    /// operations that run in one is written by this or the form below.
    /// </summary>
    internal static string Said(Point3D point, string format) => Said(point, c => c.ToString(format, CultureInfo.InvariantCulture));

    /// <summary>As the form above, its components written by <paramref name="component"/>.</summary>
    internal static string Said(Point3D point, Func<double, string> component)
    {
        Point3D at = InWorld(point);
        return $"({component(at.X)}, {component(at.Y)}, {component(at.Z)})";
    }

    /// <summary>What <see cref="Use"/> returns: disposing it ends the scope.</summary>
    public readonly struct Scope : IDisposable
    {
        private readonly AmbientScope<LocalFrame>? _scope;

        internal Scope(AmbientScope<LocalFrame> scope) => _scope = scope;

        /// <summary>Ends the scope, wherever it is disposed.</summary>
        public void Dispose() => _scope?.End(Innermost);
    }

    // The shapes that are no compound, each with the whole of its placement
    private static void AddLeaves(Shape shape, List<Shape> leaves)
    {
        if (shape.IsDefault)
        {
            return;
        }
        if (shape.Type is not (ShapeKind.Compound or ShapeKind.CompositeSolid))
        {
            leaves.Add(shape);
            return;
        }
        for (var it = new Iterator(shape); it.More(); it.Next())
        {
            AddLeaves(it.Value(), leaves);
        }
    }

    // Most operations are near the origin, and this tells it from a few vertices, with no box: the shapes are at least as large
    // as their vertices are apart, and none of them reaches further than a vertex and that size
    private static bool CertainlyNear(List<Shape> leaves)
    {
        const int fromEach = 4;
        BoundingBox seen = BoundingBox.Empty;
        foreach (Shape leaf in leaves)
        {
            int n = 0;
            for (var it = new Explorer(leaf, ShapeKind.Vertex); it.More() && n < fromEach; it.Next(), n++)
            {
                Point3D point = ((Vertex)it.Current()).Point;
                if (!double.IsFinite(point.X) || !double.IsFinite(point.Y) || !double.IsFinite(point.Z))
                {
                    return true; // a damaged shape has no place to be taken from: no frame, and the operation says what is wrong
                }
                seen = seen.Including(point);
            }
            if (n == 0)
            {
                return false;
            }
        }
        double size = seen.Minimum.DistanceTo(seen.Maximum);
        return size > 0 && Reach(seen) <= (FarFactor - 1) * size;
    }

    // The largest coordinate any of the shapes was drawn with, before the placements that took it where it is: its own, those of
    // its sub-shapes, and that of a point within its vertex (what a frame made). Null where none was placed at all, so that all
    // were drawn where they are. A shape with no vertex is asked by its box, without its own placement
    private static double? DrawnReach(List<Shape> leaves)
    {
        double reach = 0;
        bool placed = false;
        var met = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
        foreach (Shape leaf in leaves)
        {
            bool any = false;
            for (var it = new Explorer(leaf, ShapeKind.Vertex); it.More(); it.Next())
            {
                any = true;
                Shape vertex = it.Current();
                var data = (BrepTVertex)vertex.TShape()!;
                placed |= !vertex.Placement.IsIdentity || !data.Location().IsIdentity;
                if (met.Add(data))
                {
                    Point3D p = data.Drawn();
                    reach = Math.Max(reach, Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z))));
                }
            }
            if (!any && leaf.Placement is { IsIdentity: false } at)
            {
                placed = true;
                BoundingBox box = leaf.MovedAsPlacement(at.Inverted()).BoundsOrThrow(optimal: false);
                if (!box.IsEmpty)
                {
                    reach = Math.Max(reach, Reach(box));
                }
            }
        }
        return placed ? reach : null;
    }

    // The largest coordinate of a box
    private static double Reach(in BoundingBox box)
    {
        Point3D lo = box.Minimum, hi = box.Maximum;
        return Math.Max(Math.Max(Math.Max(Math.Abs(lo.X), Math.Abs(hi.X)), Math.Max(Math.Abs(lo.Y), Math.Abs(hi.Y))),
                        Math.Max(Math.Abs(lo.Z), Math.Abs(hi.Z)));
    }
}
