// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Topology;

namespace Kerf;

/// <summary>
/// A <see cref="Diagnostic"/>'s sub-shapes. <see cref="Diagnostic"/> lives in Kerf.Kernel.Foundation, which can't name
/// shapes, so they are read and set here, as extension members: <c>diagnostic.Shapes</c>,
/// <c>diagnostic.WithShapes(face)</c>.
/// </summary>
public static class DiagnosticShapes
{
    extension(Diagnostic diagnostic)
    {
        /// <summary>
        /// The sub-shapes the diagnostic concerns, only those the operation named: empty if it names none, which means not known
        /// which, never that none is concerned (docs/api/diagnostics.md).
        /// </summary>
        public ImmutableArray<Shape> Shapes => diagnostic.ShapeData is SameShapes shapes ? shapes.Items : [];

        /// <summary>The diagnostic, concerning <paramref name="shapes"/> in place of any it named.</summary>
        public Diagnostic WithShapes(params ReadOnlySpan<Shape> shapes) =>
            diagnostic with { ShapeData = shapes.IsEmpty ? null : new SameShapes(ImmutableArray.Create(shapes)) };

        /// <summary>The diagnostic, concerning <paramref name="shapes"/> in place of any it named.</summary>
        public Diagnostic WithShapes(IEnumerable<Shape> shapes)
        {
            KernelArgumentNullException.ThrowIfNull(shapes);
            var array = shapes.ToImmutableArray();
            return diagnostic with { ShapeData = array.IsEmpty ? null : new SameShapes(array) };
        }
    }

    /// <summary>
    /// A diagnostic's shapes as its <see cref="Diagnostic.ShapeData"/>: equal to another list of the same length whose shapes
    /// are, one by one, the same shapes (<see cref="Shape.IsSame"/>), and hashed to agree, so that two diagnostics naming the
    /// same edge, made apart, are equal as two carrying the same values are. Foundation can't name shapes, so it compares
    /// these through <see cref="object.Equals(object?)"/>.
    /// </summary>
    private sealed class SameShapes(ImmutableArray<Shape> items)
    {
        public ImmutableArray<Shape> Items { get; } = items;

        public override bool Equals(object? obj)
        {
            if (obj is not SameShapes other || other.Items.Length != Items.Length)
            {
                return false;
            }
            for (int i = 0; i < Items.Length; i++)
            {
                if (!Items[i].IsSame(other.Items[i]))
                {
                    return false;
                }
            }
            return true;
        }

        public override int GetHashCode()
        {
            var hash = new HashCode();
            foreach (Shape shape in Items)
            {
                hash.Add(shape, ShapeComparer.Same);
            }
            return hash.ToHashCode();
        }
    }
}

/// <summary>
/// A shape an operation built, with the history of how its sub-shapes came from the inputs' (decision 1332). It converts
/// to the shape, so the common case stays short: <c>Solid part = BooleanOperations.Cut(block, hole).Value;</c>.
/// </summary>
/// <typeparam name="TShape">The shape's type: <see cref="Shape"/> or one of the eight typed shapes.</typeparam>
/// <param name="Shape">The shape built.</param>
/// <param name="History">What the operation did to its inputs' sub-shapes.</param>
public sealed record ShapeWithHistory<TShape>(TShape Shape, ShapeHistory History) where TShape : struct, IShape<TShape>
{
    /// <summary>The history; never null.</summary>
    public ShapeHistory History
    {
        get;
        init => field = value ?? throw new KernelArgumentNullException(nameof(value));
    } = History ?? throw new KernelArgumentNullException(nameof(History));

    /// <summary>The shape built.</summary>
    public static implicit operator TShape(ShapeWithHistory<TShape> built)
    {
        KernelArgumentNullException.ThrowIfNull(built);
        return built.Shape;
    }
}
