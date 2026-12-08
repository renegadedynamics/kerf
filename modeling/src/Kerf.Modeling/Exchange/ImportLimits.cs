using Kerf.Exchange;

namespace Kerf.Modeling;

/// <summary>
/// Limits for importing data that may be hostile or broken: a reader refuses data past them with an error, rather than
/// allocate without bound. The defaults allow any reasonable model.
/// </summary>
/// <remarks>
/// Every limit applies to the format it names, checked as the data is parsed.
/// </remarks>
/// <param name="MaxBytes">The most bytes read (every format).</param>
/// <param name="MaxEntities">The most STEP records.</param>
/// <param name="MaxDepth">The deepest nesting: STEP's parameter lists, glTF's node hierarchy.</param>
/// <param name="MaxTriangles">The most triangles (STL, glTF).</param>
/// <param name="MaxNodes">The most nodes: glTF's in the data; in a STEP model, each assembly or part counted at every place
/// it is placed, before any is built (the kernel's <c>ReadLimits.MaxNodes</c>).</param>
/// <param name="MaxExpandedShapes">The most sub-shapes a STEP read expands one place at a time where the data shares a
/// shape in many: those copied to give a mapped item a scale, each counted at every place it is used (the kernel's
/// <c>ReadLimits.MaxExpandedShapes</c>); also a BREP shape's copy where its root placement has a scale.</param>
/// <param name="MaxPlacementItems">The most placement items a BREP file's table of placements makes, each item of every
/// placement it builds, counted before each is made (the kernel's <c>ReadLimits.MaxPlacementItems</c>).</param>
/// <param name="MaxTraversalSteps">The most steps a BREP read's walks may take where the file lists shapes, curves or faces many
/// times over: each sub-shape at every place it is used, each curve of an edge compared as another is added, each
/// version-1 face's edge uses (the kernel's <c>ReadLimits.MaxWalkSteps</c>).</param>
/// <param name="MaxSubShapes">The most sub-shapes a BREP file's table of shapes lists, every shape each entry lists as part
/// of it, in every entry, used or not, counted as the table is read, before each is built (the kernel's
/// <c>ReadLimits.MaxSubShapes</c>).</param>
public sealed record ImportLimits(long MaxBytes = 1L << 30, int MaxEntities = 20_000_000, int MaxDepth = 1_000,
                                  long MaxTriangles = 50_000_000, int MaxNodes = 1_000_000, long MaxExpandedShapes = 2_000_000,
                                  long MaxPlacementItems = 2_000_000, long MaxTraversalSteps = 200_000_000, long MaxSubShapes = 10_000_000)
{
    /// <summary>The default limits: a gigabyte, 20 million STEP records, 50 million triangles, a million nodes.</summary>
    public static ReadLimits Default { get; } = new();


    internal ReadLimits ToReadLimits() =>
        new()
        {
            MaxBytes = MaxBytes, MaxEntities = MaxEntities, MaxDepth = MaxDepth, MaxTriangles = MaxTriangles, MaxNodes = MaxNodes,
            MaxExpandedShapes = MaxExpandedShapes, MaxPlacementItems = MaxPlacementItems, MaxTraversalSteps = MaxTraversalSteps,
            MaxSubShapes = MaxSubShapes,
        };
}

/// <summary>
/// How an importer reads (<see cref="Importers"/>): the limits for data that may be hostile or broken, and a name for the
/// data in the messages.
/// </summary>
public sealed record ImportOptions
{
    /// <summary>The defaults: <see cref="ReadLimits.Default"/>, and the data named by the reader.</summary>
    public static ImportOptions Default { get; } = new();

    /// <summary>The limits past which the data is refused with <c>exchange.limit-exceeded</c>.</summary>
    public ReadLimits Limits { get; init; } = ReadLimits.Default;

    /// <summary>
    /// What STEP's messages call the data ("Could not import <i>name</i>: …"): for a stream, "STEP data" if null; for a file,
    /// its full path if null. The other formats' messages don't name their data.
    /// </summary>
    public string? Name { get; init; }
}
