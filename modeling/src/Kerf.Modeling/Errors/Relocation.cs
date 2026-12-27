namespace Kerf.Modeling;

/// <summary>
/// What is moved, or said, between a frame near an operation's inputs (the kernel's <see cref="Kerf.Construction.LocalFrame"/>) and
/// where they are.
/// </summary>
internal static class Relocation
{
    /// <summary><paramref name="shape"/> moved by <paramref name="by"/>, the same shape placed elsewhere; a default one as it is.</summary>
    internal static T Of<T>(T shape, Placement by) where T : struct, IShape<T> => shape.AsShape().IsDefault ? shape : shape.AsShape().Moved(by).As<T>();

    /// <summary><paramref name="diagnostic"/> with the shapes it names moved by <paramref name="by"/>; its words are left as they are.</summary>
    internal static Diagnostic Relocated(this Diagnostic diagnostic, Placement by) =>
        diagnostic.Shapes.IsEmpty ? diagnostic : diagnostic.WithShapes(diagnostic.Shapes.Select(s => Of(s, by)));

    /// <summary>A point for a message, "(10, 0, 0)", where it is outside the frame in use, its components written by <paramref name="component"/>.</summary>
    internal static string Point(Point3D point, Func<double, string> component)
    {
        point = Kerf.Construction.LocalFrame.InWorld(point);
        return $"({component(point.X)}, {component(point.Y)}, {component(point.Z)})";
    }
}
