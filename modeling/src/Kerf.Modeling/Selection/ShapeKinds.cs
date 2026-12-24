
namespace Kerf.Modeling;

/// <summary>
/// What the native binding's wrapper classes gave a shape, for Kerf's shape structs: its kind (the wrappers were
/// subclasses, TopoDS_Edge for an edge). OCCT's <c>std::hash</c>, which build123d listed sub-shapes by, is gone: a hash
/// can be shared by two different shapes, so it never says two are the same (decision 2790).
/// </summary>
internal static class ShapeKinds
{
    /// <summary>Whether the shape isn't null and is of <paramref name="type"/>.</summary>
    public static bool Is(this Shape shape, ShapeKind type) => !shape.IsDefault && shape.Type == type;

    public static bool IsVertex(this Shape shape) => shape.Is(ShapeKind.Vertex);

    public static bool IsEdge(this Shape shape) => shape.Is(ShapeKind.Edge);

    public static bool IsWire(this Shape shape) => shape.Is(ShapeKind.Wire);

    public static bool IsFace(this Shape shape) => shape.Is(ShapeKind.Face);

    public static bool IsShell(this Shape shape) => shape.Is(ShapeKind.Shell);

    public static bool IsSolid(this Shape shape) => shape.Is(ShapeKind.Solid);

    /// <summary>The shapes of a type among others (LINQ's <c>OfType</c> looks at the static type, here always <see cref="Shape"/>).</summary>
    public static IEnumerable<T> OfKind<T>(this IEnumerable<Shape> shapes) where T : struct, IShape<T> =>
        shapes.Where(s => !s.IsDefault && s.Type == T.Type).Select(s => s.As<T>());

    public static bool IsCompound(this Shape shape) => shape.Is(ShapeKind.Compound);
}
