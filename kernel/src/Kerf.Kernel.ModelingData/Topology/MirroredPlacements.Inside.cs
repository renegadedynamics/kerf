// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Meshing;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using System.Runtime.CompilerServices;

namespace Kerf.Engine.Topology;

internal static partial class MirroredPlacements
{
    // The mirror as a placement: composed on the left as itself and on the right as its inverse, so that a mirror met on the way
    // down cancels the one before it exactly, by its datum, and what neighbours share stays the same sub-shape
    private static readonly Placement FlipPlace = new(Flip);
    private static readonly Placement FlipBack = FlipPlace.Inverted();

    /// <summary>
    /// Whether the shape's data places something by a mirror that turns a face over: a shape that holds faces, at any depth, or
    /// a face's surface within it. <paramref name="inside"/> is set where one is inside a shell, a solid or a composite solid.
    /// Each sub-shape is visited once, however many places use it.
    /// </summary>
    internal static bool Holds(in Shape shape, out bool inside)
    {
        inside = false;
        if (shape.TShape() is not { } root || shape.Type > ShapeKind.Face)
        {
            return false;
        }

        // Each sub-shape met, and whether it holds a face. Children first, off the call stack, as every shape read is asked and
        // data may nest as deep as the reader takes
        var holds = new Dictionary<TShape, bool>(ReferenceEqualityComparer.Instance);
        var open = new Stack<(TShape Shape, bool Met)>();
        open.Push((root, false));
        bool any = false;
        while (open.TryPop(out var next))
        {
            TShape t = next.Shape;
            if (holds.ContainsKey(t))
            {
                continue;
            }

            Cancellation.ThrowIfRequested();
            if (t is BrepTFace face)
            {
                bool surface = face.Location().Transform.IsNegative;
                any |= surface;
                inside |= surface;
                holds[t] = true;
                continue;
            }

            if (!next.Met)
            {
                open.Push((t, true));
                foreach (Shape part in t._shapes)
                {
                    if (part.Type <= ShapeKind.Face && part.TShape() is { } child && !holds.ContainsKey(child))
                    {
                        open.Push((child, false));
                    }
                }

                continue;
            }

            bool faces = false;
            foreach (Shape part in t._shapes)
            {
                // A compound of edges under a mirror is left, as Moved leaves it
                if (part.TShape() is { } child && holds.TryGetValue(child, out bool held) && held)
                {
                    faces = true;
                    if (part.Placement.Transform.IsNegative)
                    {
                        any = true;
                        inside |= t.ShapeType() != ShapeKind.Compound;
                    }
                }
            }

            holds[t] = faces;
        }

        return any;
    }

    /// <summary>
    /// The shape with every mirror it holds, its own placement's too, made part of the geometry it places: no placement left in
    /// it mirrors, two mirrors one inside the other cancel, and every sub-shape two others share is shared still.
    /// <paramref name="unclear"/> is set where nothing tells which side of a shell's mirrored faces is outside: that shell, and
    /// no other, is left as it was held.
    /// </summary>
    /// <remarks>
    /// Each sub-shape is made at most twice, as it is and as its mirror image over the XY plane, with the curves, surfaces,
    /// points and meshes it holds: a mirrored surface keeps its parameters, so a curve on it is the same curve. Its image is
    /// placed by what is left of the mirror, a turn and a move. A mirror of a whole solid, or of a shell in no solid, reverses
    /// its faces, as <c>BRepBuilderAPI_Transform</c> does, since the image of a surface has its normal the other way; one of a
    /// face alone doesn't, as it doesn't there, and the face's mesh is turned instead.
    /// One within a solid may or may not have been allowed for by whoever made the data, so there the shell says
    /// (<see cref="Settling"/>): its faces agree along the edges they share, and it encloses a volume. A question that fails,
    /// whatever by, tells nothing (<see cref="Asked"/>), so the shells it was asked of are left as they were held.
    /// </remarks>
    /// <param name="shape">The shape.</param>
    /// <param name="volume">The volume a closed shell encloses, less than zero where its faces face inwards, and zero where it
    /// can't be told.</param>
    /// <param name="within">Whether the second shell is inside the first, both closed; null where it can't be told.</param>
    /// <param name="valid">Whether a solid is valid.</param>
    /// <param name="unclear">Whether a shell or face was left as it was held.</param>
    internal static Shape SettledInside(in Shape shape, Func<Shape, double> volume, Func<Shape, Shape, bool?> within, Func<Shape, bool> valid, out bool unclear)
    {
        var settling = new Settling(s => Asked<double>(() => volume(s)) ?? 0, (outer, inner) => Asked(() => within(outer, inner)), s => Asked<bool>(() => valid(s)));
        settling.FindTurned(shape);
        Shape made = settling.Child(null, 0, shape, false, false, null);
        unclear = settling.Unclear;
        made.TShape()?.FreezeGraph();
        return made;
    }

    /// <summary>
    /// Whether a solid the data places by a mirror, with none inside it, is read facing inwards though the data holds it facing
    /// out: its mirror was allowed for, as by reversing it, and a mirror over a whole solid reverses it again (decision 3659).
    /// <paramref name="volume"/> is the volume a solid encloses, as <see cref="SettledInside"/>'s.
    /// </summary>
    internal static bool TurnsASolidIn(in Shape shape, Func<Shape, double> volume)
    {
        var asked = new Dictionary<TShape, double>(ReferenceEqualityComparer.Instance);
        for (var solids = new Explorer(shape, ShapeKind.Solid); solids.More(); solids.Next())
        {
            Shape solid = solids.Current();
            if (!solid.Placement.Transform.IsNegative || solid.Orientation is not (Orientation.Forward or Orientation.Reversed))
            {
                continue;
            }

            if (!asked.TryGetValue(solid.TShape()!, out double encloses))
            {
                Shape bare = solid.LocatedAsPlacement(new Placement()).Oriented(Orientation.Forward);
                asked[solid.TShape()!] = encloses = Holds(bare, out _) ? 0 : Asked<double>(() => volume(bare)) ?? 0;
            }

            if (solid.Orientation == Orientation.Reversed ? encloses > 0 : encloses < 0)
            {
                return true;
            }
        }

        return false;
    }

    // What a check of a shape says, or null, not told, if it fails: no fault in one, Kerf's own too, may stop the data being read
    private static T? Asked<T>(Func<T?> check)
        where T : struct
    {
        try
        {
            return check();
        }
        catch (Exception e) when (e is not (OperationCanceledException or OutOfMemoryException))
        {
            Cancellation.ThrowIfRequested();
            return null;
        }
    }

    private sealed class Settling(Func<Shape, double> volume, Func<Shape, Shape, bool?> within, Func<Shape, bool?> valid)
    {
        private readonly Dictionary<(TShape, bool, bool, string), Shape> _shapes = [];
        private readonly Dictionary<TShape, (bool[]?[] Turns, bool Outward)> _solids = new(ReferenceEqualityComparer.Instance);
        private readonly Dictionary<TShape, (bool[]? Turns, bool Outward)> _shells = new(ReferenceEqualityComparer.Instance);
        private readonly Dictionary<Curve3D, Curve3D> _curves = new(ReferenceEqualityComparer.Instance);
        private readonly Dictionary<Surface, Surface> _surfaces = new(ReferenceEqualityComparer.Instance);
        private readonly Dictionary<Polygon3D, Polygon3D> _polygons = new(ReferenceEqualityComparer.Instance);
        private readonly Dictionary<(Triangulation, bool, bool), Triangulation> _meshes = [];

        // The meshes of faces alone that a mirror of their own places, which are turned, and of all others, which aren't: an edge
        // has a polygon for each its faces may have
        private readonly HashSet<Triangulation?> _turnedMeshes = new(ReferenceEqualityComparer.Instance);
        private readonly HashSet<Triangulation?> _keptMeshes = new(ReferenceEqualityComparer.Instance);

        internal bool Unclear { get; private set; }

        // The sub-shape as its parent (null for the root) places it, the parent as it is or its image, and reversed or not by all
        // above. Turned: which of a shell's faces are reversed, where the parent is the shell
        internal Shape Child(TShape? parent, int index, in Shape part, bool image, bool reversed, bool[]? turned)
        {
            bool mirrored = image ^ part.Placement.Transform.IsNegative;
            Orientation o = part.Orientation;
            bool within = reversed ^ (o == Orientation.Reversed);
            // What faces out by itself, by the volume it encloses, is held so whatever reverses it: that was to allow for the
            // mirror in it
            Orientation outward = o is Orientation.Forward or Orientation.Reversed ? reversed ? Orientation.Reversed : Orientation.Forward : o;
            switch (part.Type)
            {
                case ShapeKind.Solid:
                    return Placed(part, image, OfSolid(part.TShape()!).Outward ? outward : o, within, null);
                case ShapeKind.Shell:
                    // Within a solid the mirror over the solid reverses the faces; over a shell alone, its own does too
                    bool solid = parent?.ShapeType() == ShapeKind.Solid;
                    var (turns, alone) = solid ? (OfSolid(parent!).Turns[index], false) : OfShell(part);
                    return turns is null
                        ? Left(part, image)
                        : Placed(part, image, alone ? outward : o, within, Array.ConvertAll(turns, t => t ^ (solid ? image : mirrored)));
                case ShapeKind.Face when turned is null && OwnSurfaceMirrored(part):
                    // A face alone whose surface is mirrored within it: nothing says which side was meant
                    return Left(part, image);
                case ShapeKind.Face when turned is null:
                    // Its own mirror doesn't reverse it, as Moved's doesn't, but one over what holds it does
                    return Placed(part, image, image ? TopAbs.Reverse(o) : o, within, part.Placement.Transform.IsNegative ? AloneMirrored : null);
                case ShapeKind.Face:
                    return Placed(part, image, turned[index] ? TopAbs.Reverse(o) : o, within, null);
                default:
                    return Placed(part, image, o, within, null);
            }
        }

        // Before anything is made, as an edge may be made for a face that isn't alone first
        internal void FindTurned(in Shape shape)
        {
            var met = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
            var open = new Stack<TShape>();
            open.Push(shape.TShape()!);
            while (open.TryPop(out TShape? t))
            {
                foreach (Shape part in t._shapes)
                {
                    if (part.TShape() is BrepTFace face)
                    {
                        var meshes = part.Placement.Transform.IsNegative && t.ShapeType() != ShapeKind.Shell ? _turnedMeshes : _keptMeshes;
                        foreach (Triangulation mesh in face.Triangulations())
                        {
                            meshes.Add(mesh);
                        }
                    }
                    else if (part.Type < ShapeKind.Face && part.TShape() is { } below && met.Add(below))
                    {
                        open.Push(below);
                    }
                }
            }
        }

        // In place of a shell's faces: a face alone, whose mesh is turned as its own mirror doesn't reverse it
        private static readonly bool[] AloneMirrored = [true];

        private static bool OwnSurfaceMirrored(in Shape face) => face.TShape() is BrepTFace f && f.Location().Transform.IsNegative;

        // The sub-shape as it was held, whatever its parent has become
        private Shape Left(in Shape s, bool flip)
        {
            Unclear = true;
            return flip ? s.LocatedAsPlacement(FlipPlace * s.Placement) : s;
        }

        private Shape Placed(in Shape s, bool flip, Orientation o, bool reversed, bool[]? turned)
        {
            Placement at = Net(s.Placement, flip, out bool image);
            return Bare(s, image, reversed, turned).LocatedAsPlacement(at).Oriented(o);
        }

        // Where a thing placed so in the parent goes, and whether as its image. A thing at L in a parent that is its image is at
        // F L in the image's frame; where that mirrors, the thing's image is at F L F, which doesn't
        private static Placement Net(in Placement at, bool flip, out bool image)
        {
            image = flip ^ at.Transform.IsNegative;
            Placement net = flip ? FlipPlace * at : at;
            return image ? net * FlipBack : net;
        }

        private Shape Bare(in Shape s, bool image, bool reversed, bool[]? turned)
        {
            // Only what holds solids or shells is asked which way it is held
            reversed &= s.Type is ShapeKind.Compound or ShapeKind.CompositeSolid;
            var key = (s.TShape()!, image, reversed, turned is null || Array.TrueForAll(turned, t => !t) ? "" : string.Concat(turned.Select(t => t ? '1' : '0')));
            if (!_shapes.TryGetValue(key, out Shape made))
            {
                Cancellation.ThrowIfRequested();
                // Data nested too deep is refused, as the reader refuses it, not a fault of the process
                RuntimeHelpers.EnsureSufficientExecutionStack();
                _shapes[key] = made = Made(s.LocatedAsPlacement(new Placement()).Oriented(Orientation.Forward), image, reversed, turned);
            }

            return made;
        }

        private Shape Made(in Shape s, bool image, bool reversed, bool[]? turned)
        {
            TShape t = s.TShape()!;
            bool changed = image || Changes(t) || (t is BrepTFace && turned is not null);
            var parts = new List<Shape>();
            foreach (Shape part in t._shapes)
            {
                Shape made = Child(t, parts.Count, part, image, reversed, turned);
                changed |= !made.IsSameAndOriented(part);
                parts.Add(made);
            }

            if (!changed)
            {
                return s;
            }

            Shape copy = s.EmptyCopied();
            switch (copy.TShape())
            {
                case BrepTFace face:
                    Fill(face, (BrepTFace)t, image, turn: turned is not null);
                    break;
                case BrepTEdge edge:
                    Fill(edge, (BrepTEdge)t, image);
                    break;
                case BrepTVertex vertex:
                    Fill(vertex, (BrepTVertex)t, image);
                    break;
            }

            var builder = new BrepBuilder();
            foreach (Shape part in parts)
            {
                builder.Add(copy, part);
            }

            copy.Closed(s.ClosedFlag);
            copy.Infinite(s.InfiniteFlag);
            copy.Orientable(s.OrientableFlag);
            return copy;
        }

        // Whether what a face, an edge or a vertex holds beside its sub-shapes is placed by a mirror, or goes with a mesh that turns
        private bool Changes(TShape t)
        {
            switch (t)
            {
                case BrepTFace face:
                    return face.Location().Transform.IsNegative;
                case BrepTEdge edge:
                    foreach (CurveRepresentation r in edge.Curves())
                    {
                        if (r.Location().Transform.IsNegative || (r is CurveOn2Surfaces && r.Location2().Transform.IsNegative) ||
                            (r is PolygonOnTriangulationRepresentation p && _turnedMeshes.Contains(p.Triangulation())))
                        {
                            return true;
                        }
                    }

                    return false;
                case BrepTVertex vertex:
                    foreach (PointRepresentation r in vertex.Points())
                    {
                        if (r.Location().Transform.IsNegative)
                        {
                            return true;
                        }
                    }

                    return false;
                default:
                    return false;
            }
        }

        private void Fill(BrepTFace made, BrepTFace face, bool image, bool turn)
        {
            made.Location(Net(face.Location(), image, out bool mirrored));
            made.Surface(Of(face.Surface(), mirrored));
            made.NaturalRestriction(face.NaturalRestriction());
            // A mesh is placed by its face alone, not by the surface's own placement
            var meshes = new NCollection_List<Triangulation>();
            foreach (Triangulation mesh in face.Triangulations())
            {
                meshes.Append(Of(mesh, image, turn)!);
            }

            if (!meshes.IsEmpty())
            {
                made.Triangulations(meshes, Of(face.ActiveTriangulation(), image, turn));
            }
        }

        private void Fill(BrepTEdge made, BrepTEdge edge, bool image)
        {
            NCollection_List<CurveRepresentation> into = made.ChangeCurves();
            into.Clear();
            foreach (CurveRepresentation r in edge.Curves())
            {
                Placement at = Net(r.Location(), image, out bool m);
                CurveRepresentation copy;
                switch (r)
                {
                    case Curve3DRepresentation c:
                        copy = new Curve3DRepresentation(Of(c.Curve3D(), m), at);
                        break;
                    case CurveOnClosedSurface c:
                        copy = new CurveOnClosedSurface(c.PCurve()!, c.PCurve2(), Of(c.Surface(), m), at, c.Continuity());
                        break;
                    case CurveOnSurfaceRepresentation c:
                        copy = new CurveOnSurfaceRepresentation(c.PCurve()!, Of(c.Surface(), m), at);
                        break;
                    case CurveOn2Surfaces c:
                        Placement at2 = Net(c.Location2(), image, out bool m2);
                        copy = new CurveOn2Surfaces(Of(c.Surface(), m), Of(c.Surface2(), m2), at, at2, c.Continuity());
                        break;
                    case Polygon3DRepresentation c:
                        copy = new Polygon3DRepresentation(Of(c.Polygon3D(), m), at);
                        break;
                    case PolygonOnClosedSurface c:
                        copy = new PolygonOnClosedSurface(c.Polygon(), c.Polygon2(), Of(c.Surface(), m), at);
                        break;
                    case PolygonOnSurface c:
                        copy = new PolygonOnSurface(c.Polygon(), Of(c.Surface(), m), at);
                        break;
                    case PolygonOnTriangulationRepresentation c:
                        bool turned = _turnedMeshes.Contains(c.Triangulation());
                        if (turned && _keptMeshes.Contains(c.Triangulation()))
                        {
                            into.Append(On(c, Of(c.Triangulation(), m, false), at));
                        }

                        copy = On(c, Of(c.Triangulation(), m, turned), at);
                        break;
                    default:
                        throw new NotImplementedException("A curve representation with no image: " + r.GetType().Name);
                }

                if (r is GCurve from && copy is GCurve to)
                {
                    to.SetRange(from.First(), from.Last());
                }

                into.Append(copy);
            }

            static CurveRepresentation On(PolygonOnTriangulationRepresentation r, Triangulation? mesh, Placement at) =>
                r is PolygonOnClosedTriangulation c
                    ? new PolygonOnClosedTriangulation(c.PolygonOnTriangulation(), c.PolygonOnTriangulation2(), mesh, at)
                    : new PolygonOnTriangulationRepresentation(r.PolygonOnTriangulation(), mesh, at);
        }

        private void Fill(BrepTVertex made, BrepTVertex vertex, bool image)
        {
            if (image)
            {
                made.Pnt(vertex.Pnt().Transformed(Flip));
            }

            NCollection_List<PointRepresentation> into = made.ChangePoints();
            foreach (PointRepresentation r in vertex.Points())
            {
                Placement at = Net(r.Location(), image, out bool m);
                into.Append(r switch
                {
                    PointOnCurve p => new PointOnCurve(p.Parameter(), Of(p.Curve(), m), at),
                    PointOnCurveOnSurface p => new PointOnCurveOnSurface(p.Parameter(), p.PCurve(), Of(p.Surface(), m), at),
                    PointOnSurface p => new PointOnSurface(p.Parameter(), p.Parameter2(), Of(p.Surface(), m), at),
                    _ => throw new NotImplementedException("A point representation with no image: " + r.GetType().Name),
                });
            }
        }

        private Curve3D? Of(Curve3D? c, bool image) =>
            c is null || !image ? c : _curves.TryGetValue(c, out Curve3D? made) ? made : _curves[c] = (Curve3D)c.Transformed(Flip);

        private Surface? Of(Surface? s, bool image) =>
            s is null || !image ? s : _surfaces.TryGetValue(s, out Surface? made) ? made : _surfaces[s] = (Surface)s.Transformed(Flip);

        private Polygon3D? Of(Polygon3D? p, bool image)
        {
            if (p is null || !image)
            {
                return p;
            }

            if (!_polygons.TryGetValue(p, out Polygon3D? made))
            {
                _polygons[p] = made = p.Copy();
                NCollection_Array1<Point3D> nodes = made.ChangeNodes();
                for (int i = nodes.Lower(); i <= nodes.Upper(); i++)
                {
                    nodes[i] = nodes[i].Transformed(Flip);
                }
            }

            return made;
        }

        // The mesh's image. Its triangles keep the order of their corners, so they turn over as the surface's normal does, and the
        // face, reversed or not, says which side is outside for both; but where the face alone is mirrored, they are turned
        private Triangulation? Of(Triangulation? t, bool image, bool turn)
        {
            if (t is null || !(image || turn))
            {
                return t;
            }

            if (!_meshes.TryGetValue((t, image, turn), out Triangulation? made))
            {
                _meshes[(t, image, turn)] = made = TrsfModification.Transformed(t, image ? Flip : Transform3D.Identity, turn);
            }

            return made;
        }

        // Which faces of a shell in no solid are reversed beside how they are held, its own placement aside, null if unclear; and
        // whether it then faces out by the volume it encloses, whatever its own orientation
        private (bool[]? Turns, bool Outward) OfShell(in Shape shell)
        {
            TShape t = shell.TShape()!;
            if (!_shells.TryGetValue(t, out var found))
            {
                Shape bare = shell.LocatedAsPlacement(new Placement()).Oriented(Orientation.Forward);
                bool[]? turns = Agreed(bare, false, out bool closed, out bool touched, out _);
                bool outward = turns is not null && touched && closed && Bounds(bare);
                if (outward)
                {
                    double encloses = volume(Placed(bare, false, Orientation.Forward, false, turns));
                    turns = encloses == 0 ? null : encloses < 0 ? Array.ConvertAll(turns!, x => !x) : turns;
                }

                _shells[t] = found = (turns, outward);
            }

            return found;
        }

        // The same of each shell of a solid, in the solid's own frame. A closed shell that a mirror has a part in is turned to
        // face out if it is the solid's outside and into the hollow if it is a void in it. Outward: whether the outside is such.
        // Only where every shell is closed and none is within another but the outside: else what is outside can't be told by
        // the volumes, and those a mirror is left over are left
        private (bool[]?[] Turns, bool Outward) OfSolid(TShape solid)
        {
            if (_solids.TryGetValue(solid, out var found))
            {
                return found;
            }

            Shape[] shells = [.. solid._shapes];
            var all = new bool[]?[shells.Length];
            bool outward = false;
            var closed = new bool[shells.Length];
            var touched = new bool[shells.Length];
            var mirrored = new bool[shells.Length];
            for (int i = 0; i < shells.Length; i++)
            {
                if (shells[i].Type == ShapeKind.Shell)
                {
                    all[i] = Agreed(shells[i], shells[i].Placement.Transform.IsNegative, out closed[i], out touched[i], out mirrored[i]);
                }
            }

            // A shell that bounds nothing, within the material, has no side to tell and tells none
            int[] own = [.. Enumerable.Range(0, shells.Length).Where(i => shells[i].Type == ShapeKind.Shell && Bounds(shells[i]))];
            for (int i = 0; i < shells.Length; i++)
            {
                if (shells[i].Type == ShapeKind.Shell && !Bounds(shells[i]))
                {
                    all[i] ??= new bool[shells[i].TShape()!._shapes.Count()];
                }
            }

            if (Array.Exists(own, i => touched[i]))
            {
                double[] encloses = new double[shells.Length];
                // Each void is asked of every other, so past a few thousand the solid is left, and said, as one not told
                bool told = own.Length <= 4000 && Array.TrueForAll(own, i => closed[i] && all[i] is not null);
                int outer = -1;
                if (told)
                {
                    var made = new Shape[shells.Length];
                    foreach (int i in own)
                    {
                        made[i] = Placed(shells[i], false, shells[i].Orientation, false, all[i]);
                        encloses[i] = volume(made[i]);
                        told &= encloses[i] != 0;
                        outer = outer < 0 || Math.Abs(encloses[i]) > Math.Abs(encloses[outer]) ? i : outer;
                    }

                    // The outside is the shell that encloses most; one no mirror is in is taken to face as it was meant to
                    double side = touched[outer] ? 1 : Math.Sign(encloses[outer]);
                    foreach (int i in own)
                    {
                        if (!told)
                        {
                            break;
                        }

                        told = i == outer || !Array.Exists(own, j => j != outer && j != i && within(made[j], made[i]) != false);
                        double wanted = i == outer ? side : within(made[outer], made[i]) switch { true => -side, false => side, null => 0 };
                        told &= wanted != 0;
                        if (touched[i] && encloses[i] * wanted < 0)
                        {
                            all[i] = Array.ConvertAll(all[i]!, x => !x);
                        }

                        encloses[i] = wanted * Math.Abs(encloses[i]);
                    }

                    // The voids can't take more than the outside holds; and a solid valid as it was held, facing out, that isn't
                    // valid so turned was turned wrong. Where either check fails, nothing shows that it was turned right
                    told = told && side * encloses.Sum() > 0
                        && valid(Whole(solid, i => all[i])) is { } right && (right || valid(FacingOut(Whole(solid, null))) == false);
                }

                outward = told && touched[outer];
                foreach (int i in own)
                {
                    if (!told && touched[i] && (closed[i] || mirrored[i]))
                    {
                        all[i] = null;
                    }
                }
            }

            return _solids[solid] = (all, outward);
        }

        private Shape FacingOut(in Shape solid) => volume(solid) < 0 ? solid.Reversed() : solid;

        // The solid at home as it is held, or with the faces of its shells turned
        private Shape Whole(TShape solid, Func<int, bool[]?>? turns)
        {
            var builder = new BrepBuilder();
            Solid made = new();
            builder.MakeSolid(ref made);
            int i = 0;
            foreach (Shape part in solid._shapes)
            {
                builder.Add(made, turns?.Invoke(i) is { } turned ? Placed(part, false, part.Orientation, false, turned) : part);
                i++;
            }

            return made;
        }

        private static bool Bounds(in Shape shell)
        {
            if (IsSided(shell))
            {
                foreach (Shape face in shell.TShape()!._shapes)
                {
                    if (IsSided(face))
                    {
                        return true;
                    }
                }
            }

            return false;
        }

        // Not internal or external, which have the same on both sides
        private static bool IsSided(in Shape s) => s.Orientation is Orientation.Forward or Orientation.Reversed;

        // The faces of a shell to reverse for all to face one way, as the edges they share say: two faces that meet run their
        // edge in opposite directions. The faces no mirror of their own places are taken to agree with each other as they are,
        // and with none the first stands. Null where the edges say both ways, or don't join all the faces, or where the shell is
        // open, so that the way it faces as a whole can't be told, and mirrored. An internal face has no side, so isn't asked
        private static bool[]? Agreed(in Shape shell, bool mirrored, out bool closed, out bool touched, out bool net)
        {
            Shape[] faces = [.. shell.TShape()!._shapes];
            var own = Array.ConvertAll(faces, f => f.Type == ShapeKind.Face && (f.Placement.Transform.IsNegative || OwnSurfaceMirrored(f)));
            var turns = new bool[faces.Length];
            closed = net = false;
            touched = mirrored || own.Contains(true);
            if (!touched)
            {
                // Closed is asked only where the solid has another shell that is touched: as the shell says
                closed = Balanced(Uses(faces), turns);
                return turns;
            }

            // Each face's way to the one it was joined to, and whether the two are turned apart
            var to = Enumerable.Range(0, faces.Length).ToArray();
            var apart = new bool[faces.Length];
            int fixedFace = Array.FindIndex(faces, f => IsSided(f) && !(f.Placement.Transform.IsNegative || OwnSurfaceMirrored(f)));
            for (int i = 0; i < faces.Length; i++)
            {
                if (!own[i] && fixedFace >= 0 && IsSided(faces[i]))
                {
                    to[i] = fixedFace;
                }
            }

            var uses = Uses(faces);
            foreach (var list in uses.Values)
            {
                if (list.Count != 2 || list[0].Face == list[1].Face)
                {
                    continue;
                }

                var (a, turnedA) = Root(list[0].Face);
                var (b, turnedB) = Root(list[1].Face);
                bool differ = (list[0].Reversed == list[1].Reversed) ^ turnedA ^ turnedB;
                if (a == b)
                {
                    if (differ)
                    {
                        return null;
                    }

                    continue;
                }

                (to[a], apart[a]) = (b, differ);
            }

            var (whole, first) = Root(fixedFace < 0 ? Math.Max(0, Array.FindIndex(faces, f => IsSided(f))) : fixedFace);
            // Net: whether a mirror is left over any face once those one inside the other have cancelled, or any face must turn
            net = false;
            for (int i = 0; i < faces.Length; i++)
            {
                if (!IsSided(faces[i]))
                {
                    continue;
                }

                var (root, turned) = Root(i);
                if (root != whole)
                {
                    return null;
                }

                turns[i] = turned ^ first;
                net |= turns[i] || (mirrored ^ faces[i].Placement.Transform.IsNegative ^ OwnSurfaceMirrored(faces[i]));
            }

            closed = Balanced(uses, turns);
            return closed || (!mirrored && fixedFace >= 0) || !net ? turns : null;

            (int Root, bool Turned) Root(int i)
            {
                bool turned = false;
                int root = i;
                for (; to[root] != root; root = to[root])
                {
                    turned ^= apart[root];
                }

                // Every face on the way joined to the root at once, so that the ways stay short
                for (bool left = turned; to[i] != i;)
                {
                    (int next, bool step) = (to[i], apart[i]);
                    (to[i], apart[i]) = (root, left);
                    left ^= step;
                    i = next;
                }

                return (root, turned);
            }
        }

        private static Dictionary<Shape, List<(int Face, bool Reversed)>> Uses(Shape[] faces)
        {
            var uses = new Dictionary<Shape, List<(int Face, bool Reversed)>>(ShapeHasher.Instance);
            for (int i = 0; i < faces.Length; i++)
            {
                if (faces[i].Orientation is not (Orientation.Forward or Orientation.Reversed))
                {
                    continue;
                }

                for (var edges = new Explorer(faces[i], ShapeKind.Edge); edges.More(); edges.Next())
                {
                    Shape edge = edges.Current();
                    if (edge.Orientation is Orientation.Forward or Orientation.Reversed && !Tool.Degenerated(ShapeCasts.Edge(edge)))
                    {
                        if (!uses.TryGetValue(edge, out var list))
                        {
                            uses[edge] = list = [];
                        }

                        list.Add((i, edge.Orientation == Orientation.Reversed));
                    }
                }
            }

            return uses;
        }

        // Whether every edge is run as often one way as the other: the faces, so turned, close a space
        private static bool Balanced(Dictionary<Shape, List<(int Face, bool Reversed)>> uses, bool[] turns)
        {
            foreach (var list in uses.Values)
            {
                int sum = 0;
                foreach (var (face, reversed) in list)
                {
                    sum += reversed ^ turns[face] ? 1 : -1;
                }

                if (sum != 0)
                {
                    return false;
                }
            }

            return true;
        }
    }
}
