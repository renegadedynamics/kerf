// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Modeling;

/// <summary>What a hole's sizes must be, for the hole objects and the operations that cut holes alike (decision 87603).</summary>
internal static class HoleChecks
{
    // Six figures, as a maker reads a size; and no minus sign on a zero
    internal static string N(double value) => (value == 0 ? 0.0 : value).ToString("G6", System.Globalization.CultureInfo.InvariantCulture);

    internal static ModelingException Refused(string message) => Failures.Expected(ModelingDiagnostics.HoleFailed, message);

    // What a counterbored and a countersunk hole can't be made of: the same for the operations and for the hole objects,
    // which made a plain hole or one with its head the wrong way round (decision 87603)
    internal static void CounterBore(double radius, double counterBoreRadius, double counterBoreDepth, double? depth)
    {
        Positive("radius", radius);
        Positive("counterbore's radius", counterBoreRadius);
        Positive("counterbore's depth", counterBoreDepth);
        Depth(depth);
        if (counterBoreRadius <= radius)
            throw Refused($"The counterbore must be wider than the hole: its radius is {N(counterBoreRadius)} and the hole's {N(radius)}. " +
                          "Give a larger counterbore radius, or cut a plain hole.");
        if (depth is { } d && counterBoreDepth >= d)
            throw Refused($"The hole must be deeper than its counterbore: it is {N(d)} deep and the counterbore {N(counterBoreDepth)}. " +
                          "Give a deeper hole or a shallower counterbore.");
    }

    // Its cone may be deeper than the hole, whose floor then cuts it off (Sink): a countersink in a thin plate is one
    internal static void CounterSink(double radius, double counterSinkRadius, Angle counterSinkAngle, double? depth)
    {
        Positive("radius", radius);
        Positive("countersink's radius", counterSinkRadius);
        Depth(depth);
        if (!(counterSinkAngle.Degrees > 0 && counterSinkAngle.Degrees < 180))
            throw Refused($"The countersink's angle must be more than 0° and less than 180°; it is {N(counterSinkAngle.Degrees)}°.");
        if (counterSinkRadius <= radius)
            throw Refused($"The countersink must be wider than the hole: its radius is {N(counterSinkRadius)} and the hole's {N(radius)}. " +
                          "Give a larger countersink radius, or cut a plain hole.");
    }

    /// <summary>
    /// A countersink's cone, from <paramref name="counterSinkRadius"/> at <paramref name="down"/>'s origin to its tip
    /// <paramref name="cone"/> along it, or cut off flat at the hole's <paramref name="depth"/> where that is less.
    /// </summary>
    internal static Shape Sink(double counterSinkRadius, double cone, double? depth, Frame3D down)
    {
        if (!(depth < cone))
            return ShapeBuilders.ConeSolid(counterSinkRadius, 0.0, cone, down);
        var floor = SinkFloor(counterSinkRadius, cone, depth.Value);
        return ShapeBuilders.ConeSolid(counterSinkRadius, floor > Constants.Tolerance ? floor : 0, depth.Value, down);
    }

    /// <summary>The radius a countersink's cone has at a depth, above its tip.</summary>
    internal static double SinkFloor(double counterSinkRadius, double cone, double depth) => counterSinkRadius * (cone - depth) / cone;

    internal static void Positive(string what, double value)
    {
        if (!(value > 0 && double.IsFinite(value)))
            throw Refused($"The {what} must be a positive number; it is {N(value)}.");
    }

    internal static void Depth(double? depth)
    {
        if (depth is { } d && !(d > 0 && double.IsFinite(d)))
            throw Refused($"The depth must be a positive number, or null for a hole right through the part; it is {N(d)}.");
    }
}
