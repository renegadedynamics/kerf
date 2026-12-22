// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;

namespace Kerf.Topology;

/// <summary>
/// A shape named without keeping its data alive: for a record that names shapes which may since have gone, and is only
/// ever compared with shapes its reader still holds.
/// </summary>
/// <remarks>
/// <para>
/// While anything else holds the shape's data (a shape of it, here or moved), <see cref="TryGetShape"/> gives the shape back,
/// <see cref="Shape.IsSameAndOriented"/> to the one it was made from. Once nothing does, it gives nothing; and then no shape anyone
/// holds can be <see cref="Shape.IsSame"/> as it, so a comparison with what is held answers as the shape itself would have.
/// It may give the shape back for a while after the last holder lets go, until the runtime collects it.
/// </para>
/// <para>
/// Kerf.Modeling holds where each sub-shape of a part came from this way (its <c>Trace</c>), so a part doesn't keep the
/// geometry of every face its steps rebuilt.
/// </para>
/// </remarks>
public readonly struct WeakShape
{
    private readonly WeakReference<TShape>? _tShape;
    private readonly Placement _location;
    private readonly Orientation _orientation;

    /// <summary>Names <paramref name="shape"/> without keeping its data alive; a null shape names nothing.</summary>
    /// <param name="shape">The shape.</param>
    public WeakShape(Shape shape)
    {
        _tShape = shape.TShape() is { } tShape ? new WeakReference<TShape>(tShape) : null;
        _location = shape.Placement;
        _orientation = shape.Orientation;
    }

    /// <summary>The shape, if its data is still held: false once it has gone, or if it names nothing.</summary>
    /// <param name="shape">The shape, as it was named (its placement and orientation); a null shape if it has gone.</param>
    public bool TryGetShape(out Shape shape)
    {
        if (_tShape is not null && _tShape.TryGetTarget(out var tShape))
        {
            shape = new Shape(tShape, _location, _orientation);
            return true;
        }
        shape = new Shape();
        return false;
    }
}
