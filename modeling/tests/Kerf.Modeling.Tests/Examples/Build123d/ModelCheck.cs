// Derived from build123d (Apache-2.0), changed: see NOTICE.md in this folder.
using Xunit.Abstractions;
using Xunit.Sdk;
using Kerf.Measurement;

namespace Kerf.Modeling.Tests.Examples.Build123d;

using Kerf.Modeling;

/// <summary>
/// The checks every ported build123d model gets: a valid shape, the number of solids, and where they are given the
/// counts of faces and edges, the bounding box and the volume. The volume is compared with a figure worked out
/// without Kerf or OCCT (by hand, or by an integration of our own), never with Kerf's own earlier answer.
/// </summary>
internal static class ModelCheck
{
    /// <summary>The opt-in switch for the models that take more than a few seconds, as KERF_THREAD_SWEEP is for threads.</summary>
    public static bool SlowEnabled => Environment.GetEnvironmentVariable("KERF_GALLERY_SLOW") == "1";

    public static void Solid(ITestOutputHelper output, string name, Shape model, int solids,
        double? volume = null, double relative = 1e-9,
        int? faces = null, int? edges = null,
        (double X, double Y, double Z)? min = null, (double X, double Y, double Z)? max = null, double boxTolerance = 1e-6)
    {
        int faceCount = model.Faces().Count, edgeCount = model.Edges().Count, solidCount = model.Solids().Count;
        var box = model.Bounds().Value;
        double measured = model.Volume;
        // Written out first, so a failing assertion still leaves the figures in the log
        output.WriteLine($"{name}: volume {measured:R}, solids {solidCount}, faces {faceCount}, edges {edgeCount}, " +
                         $"box ({box.Minimum.X:R}, {box.Minimum.Y:R}, {box.Minimum.Z:R}) to ({box.Maximum.X:R}, {box.Maximum.Y:R}, {box.Maximum.Z:R})");
        if (volume is double expected)
            output.WriteLine($"{name}: independent volume {expected:R}, relative difference {(measured - expected) / expected:E3}");

        Assert.True(model.IsValid, $"{name} isn't a valid shape");
        Assert.Equal(solids, solidCount);
        if (faces is int f)
            Assert.Equal(f, faceCount);
        if (edges is int e)
            Assert.Equal(e, edgeCount);
        if (min is var (x0, y0, z0))
            Near(name, "minimum", new Point3D(x0, y0, z0), box.Minimum, boxTolerance);
        if (max is var (x1, y1, z1))
            Near(name, "maximum", new Point3D(x1, y1, z1), box.Maximum, boxTolerance);
        if (volume is double v && Math.Abs(measured - v) > relative * Math.Abs(v))
            throw new XunitException($"{name}: volume {measured:R} differs from the independent {v:R} by " +
                                     $"{(measured - v) / v:E3} of it, more than {relative:E0}");
    }

    private static void Near(string name, string which, Point3D expected, Point3D actual, double tolerance)
    {
        if (expected.DistanceTo(actual) > tolerance)
            throw new XunitException($"{name}: the bounding box's {which} is {actual.Describe()}, not {expected.Describe()}");
    }
}
