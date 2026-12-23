// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Engine.Topology;

/// <summary>
/// The public <c>Moved</c> and <c>Located</c> by a placement that mirrors, of a shape that holds faces (decision 82904).
/// </summary>
/// <remarks>
/// A face's orientation says which side of its surface the material is, by the surface's normal, and the kernel's algorithms
/// read a surface under a mirroring placement with its normal turned over: a solid left so is inside out to its volume, its
/// classifier and the Booleans, and the right way round to its mesh, which allows for the mirror. OCCT's
/// <c>BRepBuilderAPI_Transform</c> therefore never leaves a mirror in a location: it rewrites the geometry, and the faces'
/// orientations with it. So do these. Edges, wires and vertices have no side, so a mirror stays their placement, as a turn does.
/// </remarks>
internal static class MirroredPlacements
{
    // Its own inverse, and exact: it changes the signs of the Zs
    private static readonly Transform3D Flip = Transform3D.Mirror(new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)));

    /// <summary>The shape moved by a placement that mirrors, the mirror made part of its geometry and its own placement kept;
    /// null where the placement may be composed into the shape's as any other.</summary>
    internal static Shape? Moved(in Shape shape, in Placement placement) =>
        // A shape already under a mirror (made by the kernel's own code): the two make a turn, which is a placement
        !placement.Transform.IsNegative || shape.IsDefault || shape.Placement.Transform.IsNegative || !HoldsFace(shape)
            ? null
            : Mirrored(shape, placement.Transform);

    /// <summary>The shape at a placement that mirrors, the whole placement made part of its geometry (its own is then the
    /// identity); null where the placement may be the shape's as any other.</summary>
    internal static Shape? Located(in Shape shape, in Placement placement) =>
        !placement.Transform.IsNegative || shape.IsDefault || !HoldsFace(shape)
            ? null
            : Mirrored(shape.Located(new Placement()), placement.Transform);

    /// <summary>
    /// The shape with every mirror its compounds place their parts by made part of the parts' geometry, for data that holds
    /// such placements (a BREP file OCCT wrote); the shape itself where it has none. A part mirrored to many places is mirrored
    /// once, over one plane, and placed at each by what is left of its placement, a turn and a move.
    /// <paramref name="left"/> is set where a mirror places a face or shell inside a shell or solid, which can't be taken apart
    /// from its neighbours: that solid is as the data holds it.
    /// </summary>
    internal static Shape Settled(in Shape shape, out bool left)
    {
        var done = new Dictionary<Shape, Shape>(ShapeHasher.Instance);
        var flipped = new Dictionary<Shape, Shape>(ShapeHasher.Instance);
        bool found = false;
        Shape settled = Part(shape);
        left = found;
        return settled;

        Shape Part(Shape s)
        {
            Cancellation.ThrowIfRequested();
            Shape forward = s.Oriented(Orientation.Forward);
            if (!done.TryGetValue(forward, out Shape made))
            {
                done[forward] = made = Made(forward);
            }

            return made.WithComposedOrientation(s.Orientation);
        }

        Shape Made(Shape s)
        {
            Placement at = s.Placement;
            Shape inner = s.LocatedAsPlacement(new Placement());
            if (s.Type != ShapeKind.Compound)
            {
                found |= HoldsMirroredFace(inner);
                return at.Transform.IsNegative && HoldsFace(inner) ? Flipped(inner, at) : s;
            }

            bool changed = false;
            var parts = new List<Shape>();
            for (var it = new Iterator(inner, cumOri: false, cumLoc: false); it.More(); it.Next())
            {
                Shape part = Part(it.Value());
                changed |= !part.IsSameAndOriented(it.Value());
                parts.Add(part);
            }

            if (changed)
            {
                inner = Compound.Create(parts);
            }

            return at.Transform.IsNegative && HoldsFace(inner) ? Flipped(inner, at) : changed ? inner.LocatedAsPlacement(at) : s;
        }

        Shape Flipped(Shape inner, in Placement at)
        {
            if (!flipped.TryGetValue(inner, out Shape made))
            {
                flipped[inner] = made = Mirrored(inner, Flip);
            }

            return made.LocatedAsPlacement(new Placement(at.Transform * Flip));
        }
    }

    // Whether a shape's faces are under a mirror inside it, at any depth
    private static bool HoldsMirroredFace(in Shape shape)
    {
        for (var faces = new Explorer(shape, ShapeKind.Face); faces.More(); faces.Next())
        {
            if (faces.Current().Placement.Transform.IsNegative)
            {
                return true;
            }
        }

        return false;
    }

    private static bool HoldsFace(in Shape shape) =>
        shape.Type is ShapeKind.Face or ShapeKind.Shell || new Explorer(shape, ShapeKind.Face).More();

    private static Shape Mirrored(in Shape shape, in Transform3D mirror)
    {
        var modification = new TrsfModification(mirror);
        // The meshes go with the faces, as they do under any placement: a mesh is all an STL's face has
        modification.IsCopyMesh() = true;
        Modifier modifier;
        try
        {
            modifier = new Modifier(shape, modification);
        }
        catch (UnwatchedFitException e)
        {
            // A curve on a face that has no exact form where its range is moved to its edge's (an offset curve): inside an
            // operation the fit is its result's warning; Moved and Located have nothing to warn by, so they refuse
            throw Refusal.Argument(new DomainErrorException("A placement that mirrors is made part of the shape's geometry, and this shape's would need an approximation past its tolerance, which Moved and Located can't warn of: use Transformed, whose result carries the warning. " + e.Diagnostic.Message));
        }

        return modifier.IsDone
            ? modifier.ModifiedShape(shape)
            : throw Refusal.Argument(new DomainErrorException("A placement that mirrors couldn't be made part of the shape's geometry: mirror the shape with a transform"));
    }
}
