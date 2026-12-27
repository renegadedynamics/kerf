using System.Globalization;

namespace Kerf.Modeling;

/// <summary>
/// Numbers in the modelling layer's text, in .NET's invariant format: the shortest text that reads back as the same double, and components to a .NET
/// numeric format, values within tolerance of zero shown as zero.
/// </summary>
internal static class Formatting
{
    /// <summary>The shortest invariant text that reads back as <paramref name="value"/> ("1", "0.5", "1E-07").</summary>
    public static string Number(double value) => value.ToString(CultureInfo.InvariantCulture);

    /// <summary>A component in <paramref name="format"/> (a .NET numeric format; "G6" when null or empty), zero within
    /// tolerance of zero, so that noise doesn't print as "-0" or "1E-17".</summary>
    public static string Component(double value, string? format)
    {
        double shown = Math.Abs(value) > Constants.Tolerance ? value : 0.0;
        return shown.ToString(string.IsNullOrEmpty(format) ? "G6" : format, CultureInfo.InvariantCulture);
    }

    /// <summary>A point for a message, "(10, 0, 0)", its components as <see cref="Component"/> gives them: a shape's own
    /// text ("VERTEX FORWARD") says nothing a user can find in the model.</summary>
    /// <remarks>Every point in the layer's messages is written by this or the forms below: where the operation runs in a frame
    /// near its inputs (<see cref="InFrame"/>) they say where the point is outside it.</remarks>
    public static string Point(Point3D point) => Point(point, static c => Component(c, null));

    /// <summary>As the form above, its components in <paramref name="format"/> (a .NET numeric format).</summary>
    public static string Point(Point3D point, string format) => Point(point, c => c.ToString(format, CultureInfo.InvariantCulture));

    /// <summary>As the form above, its components written by <paramref name="component"/>.</summary>
    public static string Point(Point3D point, Func<double, string> component)
    {
        point = Kerf.Construction.LocalFrame.InWorld(point);
        return $"({component(point.X)}, {component(point.Y)}, {component(point.Z)})";
    }
}
