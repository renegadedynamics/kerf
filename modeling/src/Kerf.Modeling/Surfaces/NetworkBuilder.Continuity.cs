using System.Globalization;
using Kerf.Construction;

namespace Kerf.Modeling;

/// <summary>
/// A network asked tangent or curvature continuous to faces at its boundary (decision 3522): the variational fill of its
/// four boundary curves, through its inner curves, placed on the fill's domain by the network's own Gordon surface, measured
/// against every curve both ways, its angle and curvature to the faces along their edges, and proved free of folds.
/// </summary>
internal static partial class NetworkBuilder
{
    // Points held along each inner curve
    private const int ThroughPoints = 512;

    private static (Face Face, NetworkSurfaceReport Report) Continuous(Request request, List<Strand> sections, List<Strand> rails, AppliedTolerance applied,
                                                                       double cornerGap, Shape[] shapes, CancellationToken token,
                                                                       (GordonSurface Surface, Measured Measure)? compact = null)
    {
        double tolerance = applied.Value;
        var options = request.Options;
        var all = sections.Concat(rails).ToList();
        ModelingException Refused(string message, Strand? strand = null, Point3D? at = null)
        {
            var error = Diagnostic.Error(ModelingDiagnostics.NetworkNotContinuous, message);
            if (strand is not null)
                error = error.WithValue(strand.Name, strand.Index);
            if (at is { } p)
                error = Located(error, p);
            return Failures.Failed([error.WithShapes(strand is null ? shapes : [strand.Edge])]);
        }
        // A closed network has no four-sided boundary for the fill
        foreach (var family in new[] { sections, rails })
            if (family.All(c => c.ClosedWithin(tolerance)))
                throw Refused($"The network surface can't be made tangent or curvature continuous at its boundary: its {family[0].Name}s are closed, so it is a tube with no four-sided boundary, which the variational fill needs. Leave TangentTo and CurvatureTo empty, or split the closed curves.");

        // The reference: the exact Gordon surface, or the fitted one (whether NetworkFit.ExactElseApproximate or not: the surface made is
        // approximate either way), which places every curve on the fill's domain
        GordonSurface? gordon = compact?.Surface;
        Measured? measure = compact?.Measure;
        Result<GordonSurface> made = compact is null ? Surfaces.Gordon([.. sections.Select(c => c.Curve)], [.. rails.Select(c => c.Curve)], tolerance) : compact.Value.Surface;
        if (compact is not null)
        {
        }
        else if (made.TryGetValue(out var exact))
        {
            CheckPoles(exact.Surface, shapes);
            var measured = Measure(exact.Surface, sections, rails, exact, tolerance, token);
            if (measured.Stated <= tolerance)
                (gordon, measure) = (exact, measured);
        }
        else if (!(made.Error!.TryGetValue("approximate", out var a) && a == 1))
            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.NetworkFailed, string.Create(CultureInfo.InvariantCulture,
                    $"The kernel couldn't build the network surface through curves that cross once each, which places them for the variational fill: {made.Error!.Message}"))
                .WithShapes(shapes), made.Error!]);
        if (gordon is null && Fitted(sections, rails, tolerance, token) is { } fitted && fitted.Measure.Stated <= tolerance)
            (gordon, measure) = (fitted.Surface, fitted.Measure);
        if (gordon is null || measure is null)
            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.NetworkInexact, string.Create(CultureInfo.InvariantCulture,
                    $"The network surface through its curves, exact or fitted, isn't within its tolerance of {tolerance:G3} mm of them, so its curves can't be placed for the variational fill that makes it tangent or curvature continuous."))
                .WithValue("tolerance", tolerance).WithShapes(shapes)]);
        var reference = gordon.Surface;
        // The reference folding says the curves cross over each other: refused naming the cell, as for the exact surface
        CheckFolds(reference, measure);

        // The boundary: the first and last section and rail, along the reference's own edges, each ending at two corners
        var (ub, vb) = reference.Bounds;
        Strand Edge(double[] isos, int[] given, List<Strand> family, double at, double span, string which)
        {
            int k = Enumerable.Range(0, isos.Length).MinBy(i => Math.Abs(isos[i] - at));
            if (!(Math.Abs(isos[k] - at) <= 1e-9 * span) || given[k] < 0)
                throw Refused(string.Create(CultureInfo.InvariantCulture,
                    $"The network surface can't be made tangent or curvature continuous at its boundary: its {which} edge isn't one of its {family[0].Name}s (the {(family[0].IsSection ? "rail" : "section")}s run on past the last {family[0].Name}). Its boundary must be its outermost sections and rails."));
            return family[given[k]];
        }
        double uSpan = ub.Maximum - ub.Minimum, vSpan = vb.Maximum - vb.Minimum;
        var boundary = new List<Strand>
        {
            Edge(measure.V, measure.SectionAtV, sections, vb.Minimum, vSpan, "first"),
            Edge(measure.U, measure.RailAtU, rails, ub.Maximum, uSpan, "second"),
            Edge(measure.V, measure.SectionAtV, sections, vb.Maximum, vSpan, "third"),
            Edge(measure.U, measure.RailAtU, rails, ub.Minimum, uSpan, "fourth"),
        };
        Point3D[] corners = [reference.Evaluate(ub.Minimum, vb.Minimum), reference.Evaluate(ub.Maximum, vb.Minimum),
                             reference.Evaluate(ub.Maximum, vb.Maximum), reference.Evaluate(ub.Minimum, vb.Maximum)];
        foreach (var strand in boundary)
            foreach (var end in new[] { strand.P[0], strand.P[^1] })
                if (!(corners.Min(c => c.DistanceTo(end)) <= tolerance))
                    throw Refused(string.Create(CultureInfo.InvariantCulture,
                        $"The network surface can't be made tangent or curvature continuous at its boundary: {strand.Name} {strand.Index + 1}, on its boundary, runs on past its corners to {Formatting.Point(end)}. The boundary curves must end where they meet; trim it to the {(strand.IsSection ? "rail" : "section")}s at its ends."), strand, end);

        // The inner curves, each sampled and placed on the reference by its nearest point, marching along it
        var inner = all.Where(c => !boundary.Contains(c)).ToList();
        var sheet = new NetworkSheet(reference);
        var seeds = SeedGrid(sheet);
        var curves = new List<PatchBuilder.ThroughCurve>();
        foreach (var strand in inner)
        {
            Cancellation.ThrowIfRequested(token);
            var t = new double[ThroughPoints + 1];
            var uv = new (double U, double V)[ThroughPoints + 1];
            var (u, v) = Seed(seeds, strand.P[0]);
            for (int k = 0; k <= ThroughPoints; k++)
            {
                t[k] = strand.Range.Minimum + (strand.Range.Maximum - strand.Range.Minimum) * k / ThroughPoints;
                var p = strand.Curve.Evaluate(t[k]);
                var near = NearestOn(sheet, p, u, v);
                if (near.At.DistanceTo(p) > tolerance && Seed(seeds, p) is var again && NearestOn(sheet, p, again.U, again.V) is var other
                    && other.At.DistanceTo(p) < near.At.DistanceTo(p))
                    near = other;
                (u, v) = (near.U, near.V);
                uv[k] = (u, v);
            }
            curves.Add(new PatchBuilder.ThroughCurve(string.Create(CultureInfo.InvariantCulture, $"{strand.Name} {strand.Index + 1}"), strand.Curve, strand.Range, t, uv));
        }
        var through = new PatchBuilder.FillThrough { Reference = reference, Curves = curves };

        // The fill, as a patch of the four boundary curves through the inner ones
        string Edges() => string.Join(", ", boundary.Select((s, i) => $"edge {i + 1} is {s.Name} {s.Index + 1}"));
        var patchOptions = new PatchOptions
        {
            TangentTo = options.TangentTo,
            CurvatureTo = options.CurvatureTo,
            Tolerance = tolerance,
            AngularTolerance = options.AngularTolerance,
            CurvatureTolerance = options.CurvatureTolerance,
        };
        Face face;
        PatchReport patch;
        try
        {
            (face, patch) = PatchBuilder.BuildThrough(PatchBuilder.Given(boundary.Select(s => (IShape)s.Edge), patchOptions), through);
        }
        catch (ModelingException e)
        {
            throw Unmet(e, boundary, inner, Edges(), shapes);
        }

        // The guarantee: the kernel's proof over the face's parameters (decision 3624)
        ProveUnfolded(Surfaces.Folds(face, token), shapes, token);

        // The report: the boundary curves as the patch measured them, the inner ones as the fill did, both ways
        var curveReports = new Dictionary<Strand, NetworkCurveReport>();
        for (int i = 0; i < boundary.Count; i++)
        {
            var s = boundary[i];
            var e = patch.Edges[i];
            curveReports[s] = measure.Curves[s] with { Deviation = e.Deviation, TangentAngle = e.TangentAngle, CurvatureError = e.CurvatureError };
        }
        for (int i = 0; i < inner.Count; i++)
            curveReports[inner[i]] = measure.Curves[inner[i]] with { Deviation = Figure.Measured(through.Deviation[i], Math.Max(measure.Scale, DenseMeasure.ScaleOf(inner[i].Curve, inner[i].MP))) };
        var deviation = curveReports.Values.Aggregate(default(Figure), (most, c) => most.Max(c.Deviation));
        int poles = through.Poles;
        var report = new NetworkSurfaceReport(false, applied, deviation, cornerGap, false, false, poles, null,
            [.. sections.Select(c => curveReports[c])], [.. rails.Select(c => curveReports[c])], patch.TangentAngle, patch.CurvatureError);
        return (face, report);
    }

    /// <summary>
    /// The fill's refusal said of the network: an inner curve it is off, as <c>network-inexact</c> naming the curve, the
    /// point and the figure; anything else as <c>network-not-continuous</c>, naming the boundary curve where the patch named
    /// an edge, with the patch's figures; the patch's own diagnostics kept beside it.
    /// </summary>
    private static ModelingException Unmet(ModelingException e, List<Strand> boundary, List<Strand> inner, string edges, Shape[] shapes)
    {
        var errors = e.Diagnostics.Where(d => d.IsError).ToList();
        // The patch's own reason, past its wrapper saying the fill didn't make it
        var first = errors.FirstOrDefault(d => d.Code != ModelingDiagnostics.PatchFailed) ?? errors.FirstOrDefault() ?? e.Diagnostics.FirstOrDefault();
        Diagnostic said;
        if (e.Diagnostics.FirstOrDefault(d => d.TryGetValue("through", out _)) is { } off && off.TryGetValue("through", out var index)
            && (int)index >= 0 && (int)index < inner.Count)
        {
            var strand = inner[(int)index];
            said = Diagnostic.Error(ModelingDiagnostics.NetworkInexact, string.Create(CultureInfo.InvariantCulture,
                    $"The network surface, made tangent or curvature continuous at its boundary by the variational fill, doesn't pass through {strand.Name} {strand.Index + 1}: {off.Message}"))
                .WithValue(strand.Name, strand.Index).WithShapes([strand.Edge]);
            foreach (var name in new[] { "deviation", "tolerance", "x", "y", "z" })
                if (off.TryGetValue(name, out var value))
                    said = said.WithValue(name, value);
        }
        else
        {
            Strand? named = null;
            if (errors.Concat(e.Diagnostics).FirstOrDefault(d => d.TryGetValue("edge", out _)) is { } withEdge && withEdge.TryGetValue("edge", out var edge)
                && (int)edge >= 1 && (int)edge <= boundary.Count)
                named = boundary[(int)edge - 1];
            said = Diagnostic.Error(ModelingDiagnostics.NetworkNotContinuous, string.Create(CultureInfo.InvariantCulture,
                $"The network surface couldn't be made tangent or curvature continuous at its boundary as asked{(named is null ? "" : $", along {named.Name} {named.Index + 1}")}: {first?.Message ?? e.Message} (As a patch of its boundary, {edges}.)"));
            if (named is not null)
                said = said.WithValue(named.Name, named.Index).WithShapes([named.Edge]);
            else
                said = said.WithShapes(shapes);
            if (first is not null)
                foreach (var name in new[] { "angle", "error", "deviation", "tolerance", "x", "y", "z", "reason" })
                    if (first.TryGetValue(name, out var value))
                        said = said.WithValue(name, value);
        }
        return Failures.Failed([said, .. e.Diagnostics], e);
    }
}
