namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

/// <summary>
/// Where lane PFA's features are tested: at a thousandth of the size, as drawn and a thousand times it, far from the origin, tilted, and
/// turned over. Each is a scale for the lengths and a placement for what they make.
/// </summary>
internal static class PartFeatureWorlds
{
    public static TheoryData<string> Names => ["plain", "small", "large", "far", "tilted", "over", "small tilted far"];

    public static (double Scale, Placement At) Of(string name) => name switch
    {
        "plain" => (1, Placement.Identity),
        "small" => (1e-3, Placement.Identity),
        "large" => (1e3, Placement.Identity),
        "far" => (1, Placement.Translation(12345.678, -54321.09, 9876.5)),
        "tilted" => (1, Tilted(new Point3D(7, -3, 11))),
        "over" => (1, Placement.FromFrame(Frame3D.At(new Point3D(1, 2, 3), zDirection: new Vector3D(0, 0, -1)))),
        "small tilted far" => (1e-3, Tilted(new Point3D(3, -5, 2))),
        _ => throw new ArgumentException(name),
    };

    private static Placement Tilted(Point3D at) => Placement.FromFrame(Frame3D.At(at, zDirection: new Vector3D(0.3, -0.5, 0.7), xDirection: new Vector3D(1, 0.4, 0)));

    /// <summary>A frame as the world sees it from where it is placed.</summary>
    public static Frame3D Local(Placement at, Frame3D frame)
    {
        Vector3D Turned(Direction3D d) => new(d.Dot(at.Frame.XDirection), d.Dot(at.Frame.YDirection), d.Dot(at.Frame.ZDirection));
        return Frame3D.At(at.Frame.ToLocalCoordinates(frame.Origin), Turned(frame.XDirection), Turned(frame.ZDirection));
    }

    /// <summary>A success, valid, with the volume worked, as many solids as said and no warnings.</summary>
    public static Part Made(Result<Part> result, double volume, double relative = 1e-7, int solids = 1)
    {
        Assert.True(result.IsSuccess, result.IsFailure ? result.Error!.Message : "");
        // A tolerance the kernel applied is said at a thousandth and a thousand times the size, whatever the operation
        Assert.Empty(result.Diagnostics.Where(d => !d.Message.Contains("tolerance", StringComparison.Ordinal)).Select(d => d.Message));
        Assert.True(Math.Abs(volume - result.Value.Volume) <= relative * Math.Abs(volume), $"expected {volume:R}, was {result.Value.Volume:R}");
        Assert.True(result.Value.IsValid);
        Assert.Equal(solids, result.Value.Solids().Count);
        return result.Value;
    }

    /// <summary>A failure with the code, saying the words; its limit, if it says one.</summary>
    public static double? Refused(Result<Part> result, DiagnosticCode code, params string[] says)
    {
        Assert.True(result.IsFailure, result.IsSuccess ? $"expected a failure, was a part of volume {result.Value.Volume:R}" : "");
        Assert.True(code == result.Error!.Code, $"{result.Error.Code}: {result.Error.Message}");
        foreach (var words in says)
            Assert.Contains(words, result.Error.Message, StringComparison.Ordinal);
        return result.Error.TryGetValue(DiagnosticValue.Limit, out double limit) ? limit : null;
    }
}
