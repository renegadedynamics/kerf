// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Meshing.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Construction;

/// <summary>
/// Shapes transformed into new shapes (docs/api/construction.md; OCCT's <c>BRepBuilderAPI_Transform</c> and
/// <c>GTransform</c>), as extension members: <c>shape.Transformed(t)</c>. A rigid move only changes the placement; a
/// scale, a mirror or a general transformation copies the geometry. For a placement alone, Topology's <c>Moved</c>.
/// </summary>
public static class ShapeTransforms
{
    private static readonly Diagnostic Failure = Diagnostic.Error(ConstructionDiagnostics.TransformFailed, "The shape couldn't be transformed.");

    extension<TShape>(TShape shape) where TShape : struct, IShape<TShape>
    {
        /// <summary>The shape transformed by <paramref name="transform"/>. With <paramref name="copyGeometry"/>, a rigid move
        /// too makes new geometry (OCCT's <c>BRepBuilderAPI_Transform</c> with <c>Copy</c>), where without it only the
        /// placement changes.</summary>
        public Result<ShapeWithHistory<Shape>> Transformed(in Transform3D transform, bool copyGeometry = false)
        {
            MakerOutcome.NotNull(shape.AsShape(), nameof(shape));
            Shape s = shape.AsShape();
            Transform3D t = transform;
            return EngineOperation.Run<Shape>(range => MakerOutcome.Of(new Transform(s, t, copyGeometry), range, [s]), Failure);
        }

        /// <summary>The shape transformed by a general (affine) transformation, such as a scale by axis; its geometry
        /// is converted to B-splines where it must be. With <paramref name="copyGeometry"/>, geometry the transformation
        /// leaves as it is is copied too (OCCT's <c>BRepBuilderAPI_GTransform</c> with <c>Copy</c>).</summary>
        public Result<ShapeWithHistory<Shape>> Transformed(in GeneralTransform3D transform, bool copyGeometry = false)
        {
            MakerOutcome.NotNull(shape.AsShape(), nameof(shape));
            Shape s = shape.AsShape();
            GeneralTransform3D t = transform;
            return EngineOperation.Run<Shape>(range => MakerOutcome.Of(new GTransform(s, t, copyGeometry), range, [s]), Failure, checkedAs: "The transformed shape");
        }

        /// <summary>The shape mirrored in the plane of <paramref name="frame"/> (its origin and its normal, the main
        /// direction).</summary>
        public Result<ShapeWithHistory<Shape>> Mirrored(in Frame3D frame)
        {
            MakerOutcome.Valid(frame, nameof(frame));
            return shape.Transformed(Transform3D.Mirror(frame));
        }

        /// <summary>The shape scaled by <paramref name="factor"/> about <paramref name="center"/>.</summary>
        public Result<ShapeWithHistory<Shape>> Scaled(double factor, Point3D center)
        {
            if (!(Math.Abs(factor) > Tolerances.Linear) || double.IsInfinity(factor))
            {
                throw new KernelArgumentOutOfRangeException(nameof(factor), factor, "The scale factor must be a non-zero number.");
            }
            return shape.Transformed(Transform3D.Scale(center, factor));
        }
    }
}

/// <summary>Wires projected onto shapes (docs/api/construction.md; OCCT's <c>BRepProj_Projection</c>).</summary>
public static class ShapeProjections
{
    /// <summary><paramref name="wire"/> projected onto <paramref name="target"/> along <paramref name="direction"/>
    /// (a cylindrical projection): the wires it makes on the shape's faces.</summary>
    public static Result<ImmutableArray<Wire>> Project(Wire wire, Shape target, Direction3D direction)
    {
        MakerOutcome.NotNull(wire, nameof(wire));
        MakerOutcome.NotNull(target, nameof(target));
        MakerOutcome.Valid(direction, nameof(direction));
        // A mesh is projected onto as the solid it bounds (decision 2809)
        if (Kerf.Meshing.MeshParts.Of(target) is { HasMesh: true } parts)
        {
            Result<Shape> solid = parts.ToSolid();
            if (!solid.TryGetValue(out target))
            {
                return Result<ImmutableArray<Wire>>.Failure([.. solid.Diagnostics]);
            }
        }

        return Wires(() => new Projection(wire, target, direction));
    }

    /// <summary><paramref name="edge"/> projected onto <paramref name="target"/> along <paramref name="direction"/>, as a
    /// wire's is.</summary>
    public static Result<ImmutableArray<Wire>> Project(Edge edge, Shape target, Direction3D direction)
    {
        MakerOutcome.NotNull(edge, nameof(edge));
        MakerOutcome.NotNull(target, nameof(target));
        MakerOutcome.Valid(direction, nameof(direction));
        // A mesh is projected onto as the solid it bounds (decision 2809)
        if (Kerf.Meshing.MeshParts.Of(target) is { HasMesh: true } parts)
        {
            Result<Shape> solid = parts.ToSolid();
            if (!solid.TryGetValue(out target))
            {
                return Result<ImmutableArray<Wire>>.Failure([.. solid.Diagnostics]);
            }
        }

        return Wires(() => new Projection(edge, target, direction));
    }

    /// <summary><paramref name="edge"/> projected onto <paramref name="target"/> from <paramref name="eye"/>, as a wire's is.</summary>
    public static Result<ImmutableArray<Wire>> Project(Edge edge, Shape target, Point3D eye)
    {
        MakerOutcome.NotNull(edge, nameof(edge));
        MakerOutcome.NotNull(target, nameof(target));
        // A mesh is projected onto as the solid it bounds (decision 2809)
        if (Kerf.Meshing.MeshParts.Of(target) is { HasMesh: true } parts)
        {
            Result<Shape> solid = parts.ToSolid();
            if (!solid.TryGetValue(out target))
            {
                return Result<ImmutableArray<Wire>>.Failure([.. solid.Diagnostics]);
            }
        }

        return Wires(() => new Projection(edge, target, eye));
    }

    /// <summary><paramref name="wire"/> projected onto <paramref name="target"/> from <paramref name="eye"/> (a conical
    /// projection).</summary>
    public static Result<ImmutableArray<Wire>> Project(Wire wire, Shape target, Point3D eye)
    {
        MakerOutcome.NotNull(wire, nameof(wire));
        MakerOutcome.NotNull(target, nameof(target));
        // A mesh is projected onto as the solid it bounds (decision 2809)
        if (Kerf.Meshing.MeshParts.Of(target) is { HasMesh: true } parts)
        {
            Result<Shape> solid = parts.ToSolid();
            if (!solid.TryGetValue(out target))
            {
                return Result<ImmutableArray<Wire>>.Failure([.. solid.Diagnostics]);
            }
        }

        return Wires(() => new Projection(wire, target, eye));
    }

    // Kerf (decision 2797): watched for approximations kept past their tolerance, as every public boundary is
    private static Result<ImmutableArray<Wire>> Wires(Func<Projection> project) => InexactFits.Watched(() => Projected(project));

    private static Result<ImmutableArray<Wire>> Projected(Func<Projection> project)
    {
        try
        {
            Projection projection = project();
            var wires = ImmutableArray.CreateBuilder<Wire>();
            for (projection.Init(); projection.More(); projection.Next())
            {
                wires.Add(projection.Current());
            }
            return wires.Count > 0
                ? wires.ToImmutable()
                : Result<ImmutableArray<Wire>>.Failure(Diagnostic.Error(ConstructionDiagnostics.ProjectionEmpty, "The wire's projection doesn't meet the shape."));
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            return Result<ImmutableArray<Wire>>.Failure(FailureDiagnostics.ToDiagnostic(e));
        }
    }
}
