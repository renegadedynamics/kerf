using Kerf.Exchange;
using System.Globalization;
using System.Text;
using System.Text.RegularExpressions;

namespace Kerf.Modeling.Tests;

/// <summary>Shapes made wrong by hand, as an operation that went wrong would give them, by editing a right shape's BREP text.</summary>
internal static partial class WrongShapes
{
    /// <summary>
    /// The shape with one edge gone from every outline that had it: those outlines don't close.
    /// </summary>
    internal static Shape WithOpenOutline(Shape shape) => Edited(shape, text =>
    {
        string lost = Wires().Match(text).Groups[2].Value;
        return Wires().Replace(text, wire => Regex.IsMatch(wire.Groups[1].Value, $@"[+-]{lost} 0 ")
            ? $"Wi\n\n0101000\n{Regex.Replace(wire.Groups[1].Value, $@"[+-]{lost} 0 ", "")}*" : wire.Value);
    });

    /// <summary>
    /// A cone, a bar crossing its side and a pin as version 0.13.0 fused them (issue 236): the edges where the cone and the bar cross
    /// lie inside both faces and divide neither, so the shape holds the two whole, one through the other; the validity check passes it.
    /// </summary>
    internal static Shape WithUndividedCrossing()
    {
        using Stream stream = typeof(WrongShapes).Assembly.GetManifestResourceStream("Topology.Issues.236-undivided.brep")!;
        return Brep.Read(stream).Value;
    }

    /// <summary>
    /// A block with a floor moved past the bottom as version 0.13.0 moved it (issue 192): the floor's faces go through the
    /// bottom, where nothing divides them; the validity check passes it.
    /// </summary>
    internal static Shape WithFloorThrough()
    {
        using Stream stream = typeof(WrongShapes).Assembly.GetManifestResourceStream("Topology.Issues.192-floor-through.brep")!;
        return Brep.Read(stream).Value;
    }

    /// <summary>The shape with every corner loosened to <paramref name="tolerance"/>.</summary>
    internal static Shape Loosened(Shape shape, double tolerance) =>
        Edited(shape, text => Corners().Replace(text, "Ve\n" + tolerance.ToString("R", CultureInfo.InvariantCulture)));

    // An outline's edges, and the number of the first
    [GeneratedRegex(@"Wi\n\n\d{7}\n((?:[+-](\d+) 0 )(?:[+-]\d+ 0 )*)\*")]
    private static partial Regex Wires();

    [GeneratedRegex(@"Ve\n *\S+")]
    private static partial Regex Corners();

    internal static string Text(Shape shape)
    {
        var stream = new MemoryStream();
        Assert.True(Brep.Write(shape, stream, new BrepWriteOptions { Binary = false }).IsSuccess);
        return Encoding.Latin1.GetString(stream.ToArray()).ReplaceLineEndings("\n");
    }

    private static Shape Edited(Shape shape, Func<string, string> edit)
    {
        string text = Text(shape), edited = edit(text);
        Assert.NotEqual(text, edited);
        return Brep.Read(new MemoryStream(Encoding.Latin1.GetBytes(edited))).Value;
    }
}
