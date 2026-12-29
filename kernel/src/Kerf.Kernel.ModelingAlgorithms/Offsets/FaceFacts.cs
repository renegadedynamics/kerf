// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.CompilerServices;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// What the general checks of a result need to know of one face where it is, each worked out once it is asked for. Those of a frozen face are kept with it:
/// most faces of a result came as they are from an input, whose own checks worked them out already (decision 88208).
/// </summary>
/// <remarks>
/// A frozen <c>TShape</c>, its children and their geometry never change, so nothing here does either. One place of a face is kept, the last asked; nothing is
/// for one that isn't frozen, or in a working overlay. Every value is an object that doesn't change, published by one write: two threads may each
/// work one out, and it is the same.
/// </remarks>
internal sealed class FaceFacts
{
    private static readonly ConditionalWeakTable<TShape, FaceFacts> Kept = new();

    private readonly Face _face;
    private StrongBox<BoundingBox>? _box;
    private StrongBox<double>? _loosest;
    private SurfaceFacts? _surface;
    private Known<RoundFace>? _round;
    private Known<FlatFace>? _flat;
    private OutlineFacts? _outline;
    private CornerFacts? _corners;

    private FaceFacts(Shape face) => _face = (Face)face.Oriented(Orientation.Forward);

    /// <summary>What is known of a face; kept with it only if <paramref name="keep"/>: not where it was moved only to be looked at.</summary>
    internal static FaceFacts Of(Shape face, bool keep = true)
    {
        if (!keep || face.TShape() is not { IsFrozen: true } of || WorkingOverlay.Current is not null)
        {
            return new FaceFacts(face);
        }
        if (Kept.TryGetValue(of, out FaceFacts? known) && known._face.Placement.IsEqual(face.Placement))
        {
            return known;
        }
        known = new FaceFacts(face);
        Kept.AddOrUpdate(of, known);
        return known;
    }

    /// <summary>The loose box, which is never measured from a mesh.</summary>
    internal BoundingBox Box => (_box ??= new StrongBox<BoundingBox>(((Shape)_face).BoundsOrThrow(optimal: false))).Value;

    /// <summary>The loosest of the face and its edges.</summary>
    internal double Loosest => (_loosest ??= new StrongBox<double>(CrossingFaces.Loosest(_face))).Value;

    internal Plane3D? Plane => OfSurface.Plane;

    /// <summary>As swept about an axis, or null.</summary>
    internal RoundFace? Round => (_round ??= new Known<RoundFace>(Plane is null ? RoundFace.Of(_face) : null)).Value;

    /// <summary>As a flat face bounded by straight edges and circles, or null.</summary>
    internal FlatFace? Flat => (_flat ??= new Known<FlatFace>(Plane is { } plane ? FlatFace.Of(_face, plane) : null)).Value;

    /// <summary>Whether the surface could go through itself: a plane doesn't, nor does a cylinder, cone or ball, nor a ring whose tube is clear of its middle.</summary>
    internal bool MayCrossItself => OfSurface.MayCrossItself;

    private SurfaceFacts OfSurface => _surface ??= new SurfaceFacts(_face);

    /// <summary>Whether two faces share a corner.</summary>
    internal bool SharesCorner(FaceFacts other) => (_corners ??= new CornerFacts(_face)).Overlaps(other._corners ??= new CornerFacts(other._face));

    /// <summary>How its outlines close.</summary>
    internal OutlineFacts Outline => _outline ??= OutlineFacts.Of(_face);

    // One worked out, or found not to be
    private sealed record Known<T>(T? Value) where T : class;

    private sealed class SurfaceFacts
    {
        internal SurfaceFacts(Face face)
        {
            var surface = new FaceSurfaceAdaptor(face, false);
            SurfaceKind kind = surface.GetType();
            MayCrossItself = kind switch
            {
                SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere => false,
                SurfaceKind.Torus => surface.Torus() is var ring && ring.MinorRadius >= ring.MajorRadius,
                _ => true,
            };
            Plane = kind == SurfaceKind.Plane ? surface.Plane() : null;
        }

        internal bool MayCrossItself { get; }
        internal Plane3D? Plane { get; }
    }

    private sealed class CornerFacts
    {
        private readonly Shape[] _corners;

        // A bit for each, by its hash: two faces with none in common share no corner
        private readonly ulong _bits;

        // The same corners to look one up in, made once and kept, as a face with many holes meets every one of their walls. Published whole by one write, and
        // never changed after
        private HashSet<Shape>? _set;

        internal CornerFacts(Face face)
        {
            _corners = [.. face.AllVertices().Select(static v => (Shape)v)];
            foreach (Shape corner in _corners)
            {
                _bits |= 1UL << (ShapeComparer.Same.GetHashCode(corner) * 0x61c88647 >>> 26);
            }
        }

        internal bool Overlaps(CornerFacts other)
        {
            if ((_bits & other._bits) == 0)
            {
                return false;
            }
            if ((long)_corners.Length * other._corners.Length > 1024)
            {
                return _corners.Length >= other._corners.Length ? Holds(other) : other.Holds(this);
            }
            foreach (Shape one in _corners)
            {
                foreach (Shape two in other._corners)
                {
                    if (one.IsSame(two))
                    {
                        return true;
                    }
                }
            }
            return false;
        }

        // Whether one of the corners of a face with no more of them is among these
        private bool Holds(CornerFacts fewer)
        {
            HashSet<Shape> set = _set ??= new HashSet<Shape>(_corners, ShapeComparer.Same);
            return Array.Exists(fewer._corners, set.Contains);
        }
    }
}

/// <summary>How a face's outlines close: whether there is one, whether an edge lies inside the face, its loosest edge or corner, and where one doesn't close.</summary>
/// <param name="Any">Whether there was an outline to ask: a mesh's face has none.</param>
/// <param name="Inside">Whether an edge lies inside the face.</param>
/// <param name="Loosest">The loosest edge or corner.</param>
/// <param name="Open">For each outline that doesn't close, a corner its edges end at an odd number of times.</param>
/// <remarks>
/// Each edge counts as often as the outline lists it, so that a slit, passed along both ways, counts twice.
/// An edge of no length counts only where it joins two corners; those that only lie in the face (its internal ones,
/// <paramref name="Inside"/>) bound nothing and are passed over; an outline with an edge that has no end somewhere (an endless plane's) isn't asked.
/// </remarks>
internal sealed record OutlineFacts(bool Any, bool Inside, double Loosest, Shape[] Open)
{
    // An outline whose edges lie in order has at most two corners unmatched on the way
    private const int MostUnmatched = 32;

    internal static OutlineFacts Of(Shape face)
    {
        var walk = new Walk();
        List<Shape>? open = null;
        for (var wires = new Iterator(face); wires.More(); wires.Next())
        {
            Shape wire = wires.Value();
            if (wire.Type != ShapeKind.Wire || walk.Closes(wire))
            {
                continue;
            }
            // Which corner is said goes by the order they were met in
            var ends = new Dictionary<Shape, int>(ShapeComparer.Same);
            walk.Along(wire, ends);
            foreach ((Shape corner, int times) in ends)
            {
                if (times % 2 != 0)
                {
                    (open ??= []).Add(corner);
                    break;
                }
            }
        }
        return new OutlineFacts(walk.Any, walk.Inside, walk.Loosest, open is null ? [] : [.. open]);
    }

    private sealed class Walk
    {
        // The corners met an odd number of times so far
        private readonly List<Shape> _odd = [];
        private bool _many;

        internal bool Any { get; private set; }
        internal bool Inside { get; private set; }
        internal double Loosest { get; private set; }

        // Whether every corner is met an even number of times, or there is an edge without an end; false also where there are too many to say at once
        internal bool Closes(Shape wire)
        {
            _odd.Clear();
            _many = false;
            return Along(wire, null) || _odd.Count == 0 && !_many;
        }

        // Counts each corner; true for an outline that isn't asked
        internal bool Along(Shape wire, Dictionary<Shape, int>? ends)
        {
            bool endless = false;
            for (var edges = new Iterator(wire); edges.More(); edges.Next())
            {
                Shape edge = edges.Value();
                if (edge.Type != ShapeKind.Edge)
                {
                    continue;
                }
                Any = true;
                bool bounds = edge.Orientation is Orientation.Forward or Orientation.Reversed;
                if (Tool.Degenerated((Edge)edge))
                {
                    // At a cone's tip it may join two corners that lie at one place, and then the outline goes on from the other
                    if (bounds)
                    {
                        Shape[] tips = [.. Corners(edge)];
                        if (tips.Length == 2 && !tips[0].IsSame(tips[1]))
                        {
                            Count(tips[0], ends);
                            Count(tips[1], ends);
                        }
                    }
                    continue;
                }
                Loosest = Math.Max(Loosest, Tool.Tolerance((Edge)edge));
                int met = 0;
                Inside |= !bounds;
                for (var corners = new Iterator(edge); corners.More(); corners.Next())
                {
                    Shape corner = corners.Value();
                    if (corner.Type != ShapeKind.Vertex)
                    {
                        continue;
                    }
                    Loosest = Math.Max(Loosest, Tool.Tolerance((Vertex)corner));
                    if (bounds && corner.Orientation is Orientation.Forward or Orientation.Reversed)
                    {
                        Count(corner, ends);
                        met++;
                    }
                }
                endless |= bounds && met < 2;
            }
            return endless;
        }

        private void Count(Shape corner, Dictionary<Shape, int>? ends)
        {
            if (ends is not null)
            {
                ends[corner] = ends.GetValueOrDefault(corner) + 1;
                return;
            }
            for (int i = _odd.Count - 1; i >= 0; i--)
            {
                if (_odd[i].IsSame(corner))
                {
                    _odd.RemoveAt(i);
                    return;
                }
            }
            if (_odd.Count < MostUnmatched)
            {
                _odd.Add(corner);
            }
            else
            {
                _many = true;
            }
        }

        private static IEnumerable<Shape> Corners(Shape edge)
        {
            for (var corners = new Iterator(edge); corners.More(); corners.Next())
            {
                if (corners.Value() is { Type: ShapeKind.Vertex, Orientation: Orientation.Forward or Orientation.Reversed } corner)
                {
                    yield return corner;
                }
            }
        }
    }
}
