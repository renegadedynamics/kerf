namespace Kerf.Modeling;

/// <summary>A sweep's value, or a surface loft's: a shape given with a report, which carries the step's warnings as a shape returned would.</summary>
internal interface IReported
{
    /// <summary>The same value, its shape carried by <paramref name="carry"/>.</summary>
    IReported Carrying(Func<ModelShape, ModelShape> carry);

    /// <summary>The shape made (for the assurance a call requires, decision 3430).</summary>
    ModelShape Made { get; }
}
