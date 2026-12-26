using System.Collections.Immutable;
using System.Globalization;
using Kerf.Construction;
using Kerf.Healing;

namespace Kerf.Modeling;

/// <summary>
/// The work of a <see cref="NetworkSurface"/> (decisions 3530 to 3537): the network checked (each section crosses each
/// rail once, within a tenth of the tolerance), the kernel's Gordon surface built through it, and the surface measured
/// against every curve both ways, its cells against their Coons patches, and its normals for folds.
/// </summary>
internal static partial class NetworkBuilder
{
    // The most poles a network surface may take (the design note's cap)
    internal const int PoleLimit = 250_000;
    // A cell bulging more than this fraction of its diagonal from its Coons patch is warned of (the owner's 25%)
    internal const double RippleLimit = 0.25;
    // A section and a rail are taken to meet within this fraction of the applied tolerance
    internal const double MeetFraction = 0.1;
    // Samples along each curve: at least these, and more for a B-spline of many spans
    private const int MinSamples = 48, MaxSamples = 400;
    // The surface's normals are compared on this grid per cell for folds
    private const int FoldGridPerCell = 8;

    /// <summary>What was asked, checked on its own.</summary>
    internal sealed record Request(ImmutableArray<Edge> Sections, ImmutableArray<Edge> Rails, NetworkSurfaceOptions Options)
    {
        /// <summary>The curves given, as given: objects whose classes the surface takes in, kernel shapes that carry none
        /// (decision 3430).</summary>
        public ImmutableArray<IShape> Given { get; init; } = [];
    }

    /// <summary>The curves given and the options, checked as a caller could check them, without geometry.</summary>
    internal static Request Given(IEnumerable<IShape> sections, IEnumerable<IShape> rails, NetworkSurfaceOptions options)
    {
        LayerArgumentNullException.ThrowIfNull(sections);
        LayerArgumentNullException.ThrowIfNull(rails);
        LayerArgumentNullException.ThrowIfNull(options);
        var given = new List<IShape>();
        var s = Curves(sections, "section", nameof(sections), given);
        var r = Curves(rails, "rail", nameof(rails), given);
        if (options.Tolerance is { } asked && (!(asked > 0) || !double.IsFinite(asked)))
            throw new LayerArgumentException($"A network surface's tolerance must be positive and finite, not {options.Tolerance}.", nameof(options));
        if (!Enum.IsDefined(options.Fit))
            throw new LayerArgumentException($"A network surface's Fit must be NetworkFit.Exact or NetworkFit.WithinTolerance, not {(int)options.Fit}.", nameof(options));
        // As a patch's (decision 3522)
        if (options.TangentTo.IsDefault || options.CurvatureTo.IsDefault)
            throw new LayerArgumentException("A network surface's TangentTo and CurvatureTo must be arrays, empty for none.", nameof(options));
        if (options.TangentTo.Any(f => f.IsDefault) || options.CurvatureTo.Any(f => f.IsDefault))
            throw new LayerArgumentException($"A face given to a network surface's {(options.TangentTo.Any(f => f.IsDefault) ? "TangentTo" : "CurvatureTo")} is null.", nameof(options));
        if (!(options.AngularTolerance.Radians > 0) || !double.IsFinite(options.AngularTolerance.Radians))
            throw new LayerArgumentException("A network surface's angular tolerance must be positive and finite.", nameof(options));
        if (!(options.CurvatureTolerance > 0) || !double.IsFinite(options.CurvatureTolerance))
            throw new LayerArgumentException($"A network surface's curvature tolerance must be positive and finite, not {options.CurvatureTolerance}.", nameof(options));
        return new Request(s, r, options) { Given = [.. given] };
    }

    private static ImmutableArray<Edge> Curves(IEnumerable<IShape> given, string what, string name, List<IShape> items)
    {
        var edges = ImmutableArray.CreateBuilder<Edge>();
        int index = 0;
        foreach (var item in given)
        {
            if (item is null)
                throw new LayerArgumentNullException(name, $"{what} {index + 1} of a network surface is null.");
            items.Add(item);
            var shape = item.AsShape();
            var own = shape.IsDefault ? [] : shape.SubShapes<Edge>().Where(e => !e.IsDegenerate).ToList();
            if (shape.IsDefault || shape.Type is not (ShapeKind.Edge or ShapeKind.Wire or ShapeKind.Compound) || own.Count != 1
                || shape.SubShapes<Face>().Any())
                throw new LayerArgumentException(string.Create(CultureInfo.InvariantCulture,
                    $"Each {what} of a network surface is one curve: an edge, or a wire or curve object of one edge; {what} {index + 1} is {(shape.IsDefault ? "empty" : own.Count > 1 ? $"{own.Count} edges (join them into one curve first, as a Spline through them)" : TopoUtil.KindName(shape))}."), name);
            edges.Add(own[0]);
            index++;
        }
        if (edges.Count < 2)
            throw new LayerArgumentException($"A network surface needs at least two {what}s, not {edges.Count}.", name);
        return edges.ToImmutable();
    }

    /// <summary>
    /// The surface: its face and its report. Failures are thrown as the layer's. There is no time limit (decision 3695):
    /// the caller's cancellation, or <c>Cancellation.Within</c>, is the bound, and stops it as a cancellation.
    /// </summary>
    internal static (Face Face, NetworkSurfaceReport Report) Build(Request request) => Built(request);

    /// <summary>One curve of the network, sampled.</summary>
    private sealed class Strand
    {
        public required int Index { get; init; }
        public required bool IsSection { get; init; }
        public required Edge Edge { get; init; }
        public required Curve3D Curve { get; init; }     // trimmed to the edge's range
        public required Interval Range { get; init; }
        public required double[] T { get; init; }        // sample parameters
        public required Point3D[] P { get; init; }       // sample points
        public required double[] Sag { get; init; }      // each piece's midpoint distance from its chord
        public required int Poles { get; init; }
        // Where it is measured from (decision 3546): the samples above and points of every knot span of a B-spline given
        // (the knots among them), however many, so a feature of a few short spans isn't stepped over
        public required double[] MT { get; init; }
        public required Point3D[] MP { get; init; }
        public required double[] Knots { get; init; }    // where it parts into smooth stretches (Stretches)
        public int Each { get; init; } = 4;              // the points a stretch takes (Stretches)
        public string Name => IsSection ? "section" : "rail";
        // Closed within the tolerance the kernel's Gordon is given, so the report says what the engine built (review 1)
        public bool ClosedWithin(double tolerance) => P[0].DistanceTo(P[^1]) <= tolerance;
    }

    private static Strand Sampled(Edge edge, int index, bool isSection)
    {
        if (!edge.TryGetCurve(out var curve, out var range) || curve is null)
            throw Failures.Expected(ModelingDiagnostics.NetworkFailed, $"{(isSection ? "Section" : "Rail")} {index + 1} of the network has no curve.", shapes: [edge]);
        int spans = curve is BSplineCurve3D b ? Math.Max(1, b.Knots.Count - 1) : 1;
        int poles = curve switch { BSplineCurve3D bs => bs.ControlPointCount, LineCurve3D => 2, _ => 9 };
        int n = Math.Clamp(8 * spans, MinSamples, MaxSamples);
        var t = new double[n + 1];
        var p = new Point3D[n + 1];
        for (int k = 0; k <= n; k++)
        {
            t[k] = range.Minimum + (range.Maximum - range.Minimum) * k / n;
            p[k] = curve.Evaluate(t[k]);
        }
        var sag = new double[n];
        for (int k = 0; k < n; k++)
        {
            var mid = curve.Evaluate(0.5 * (t[k] + t[k + 1]));
            sag[k] = mid.DistanceTo(Mid(p[k], p[k + 1]));
        }
        var trimmed = new TrimmedCurve3D(curve, range.Minimum, range.Maximum);
        var (knots, each) = Stretches(curve, range);
        var mt = new SortedSet<double>(t);
        double[] ends = [range.Minimum, .. knots, range.Maximum];
        for (int k = 0; k + 1 < ends.Length; k++)
            for (int g = 0; g <= each; g++)
                mt.Add(ends[k] + (ends[k + 1] - ends[k]) * g / each);
        double[] measured = [.. mt];
        return new Strand { Index = index, IsSection = isSection, Edge = edge, Curve = trimmed, Range = range, T = t, P = p, Sag = sag, Poles = poles,
                            MT = measured, MP = [.. measured.Select(curve.Evaluate)], Knots = knots, Each = each };
    }

    /// <summary>
    /// Where a curve given is to be measured (decision 3546): the parameters inside its range that part it into stretches
    /// each smooth and of one piece, and the points to take on each. A B-spline's are its knots, at its degree plus one
    /// points a span (four at least); a trimmed curve's and an offset curve's are their basis curve's, which they share
    /// their parameter with (an offset's spans each in three, since it bends more sharply than its basis); a Bézier curve,
    /// a line and a conic are one stretch. A curve of any other kind (there is none today) is parted evenly into 64.
    /// </summary>
    internal static (double[] Knots, int Each) Stretches(Curve3D curve, Interval range)
    {
        double[] Inside(IEnumerable<double> at) => [.. at.Where(x => x > range.Minimum && x < range.Maximum).Distinct().Order()];
        // A periodic basis repeats its knots every period: those of every turn the range reaches
        IEnumerable<double> Turns(BSplineCurve3D b)
        {
            if (!b.IsPeriodic)
                return b.Knots;
            double period = b.LastParameter - b.FirstParameter;
            int from = (int)Math.Floor((range.Minimum - b.FirstParameter) / period), to = (int)Math.Ceiling((range.Maximum - b.FirstParameter) / period);
            return Enumerable.Range(from, Math.Max(1, to - from + 1)).SelectMany(turn => b.Knots.Select(k => k + turn * period));
        }
        switch (curve)
        {
            case BSplineCurve3D b:
                return (Inside(Turns(b)), (b.IsRational ? 2 : 1) * Math.Max(4, b.Degree + 1));
            case BezierCurve3D z:
                return ([], Math.Max(4, z.Degree + 1));
            case TrimmedCurve3D trimmed:
                return Stretches(trimmed.BasisCurve, range);
            case OffsetCurve3D offset:
                {
                    var (basis, each) = Stretches(offset.BasisCurve, range);
                    double[] ends = [range.Minimum, .. basis, range.Maximum];
                    var thirds = new List<double>();
                    for (int k = 0; k + 1 < ends.Length; k++)
                        for (int g = 0; g < 3; g++)
                            thirds.Add(ends[k] + (ends[k + 1] - ends[k]) * g / 3);
                    return (Inside(thirds), each);
                }
            case LineCurve3D or ConicCurve3D:
                return ([], 4);
            default:
                return (Inside(Enumerable.Range(1, 63).Select(k => range.Minimum + (range.Maximum - range.Minimum) * k / 64)), 4);
        }
    }

    private static Point3D Mid(Point3D a, Point3D b) => new(0.5 * (a.X + b.X), 0.5 * (a.Y + b.Y), 0.5 * (a.Z + b.Z));

    private static (Face Face, NetworkSurfaceReport Report) Built(Request request)
    {
        var sections = request.Sections.Select((e, i) => Sampled(e, i, true)).ToList();
        var rails = request.Rails.Select((e, i) => Sampled(e, i, false)).ToList();
        var all = sections.Concat(rails).ToList();
        double size = Diagonal(all.SelectMany(c => c.P));
        double extent = all.SelectMany(c => c.P).Select(p => Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z)))).DefaultIfEmpty(0).Max();
        // The tolerance asked, as given; by default the network rule's: 1e-5 of the network's size, at least 1e-6 and the
        // numeric floor, no ceiling (decision 3703); a default said by the deviation the surface reached, or with its
        // failure (decision 3725)
        var applied = ToleranceSizes.Applied(request.Options.Tolerance, ModelingTolerances.Current.Network, "network surface", size, double.PositiveInfinity, extent, state: false, judged: true);
        return ToleranceSizes.Judging(applied, "network surface", size, double.PositiveInfinity, () => Built(request, sections, rails, all, size, applied), made => made.Report.Deviation);
    }

    private static (Face Face, NetworkSurfaceReport Report) Built(Request request, List<Strand> sections, List<Strand> rails, List<Strand> all, double size, AppliedTolerance applied)
    {
        var token = Cancellation.Current;
        double tolerance = applied.Value;
        double meet = MeetFraction * tolerance;
        var shapes = all.Select(c => (Shape)c.Edge).ToArray();

        // A lower bound on the poles before anything is built, from the merged knot vectors at the curves' own degree
        // (decision 3524): refused at once only well past the limit; the poles built are counted after, the real gate
        // Not for a fit asked within the tolerance, whose surface merges no knots (decision 3544), unless it falls back
        void RefuseTooManyKnots()
        {
            var (across, along, degree) = Estimate(sections, rails);
            long estimate = (long)across * along;
            if (estimate <= EstimateMargin * PoleLimit)
                return;
            throw Refusal(ModelingDiagnostics.NetworkTooComplex, string.Create(CultureInfo.InvariantCulture,
                $"The network surface would take at least {estimate} poles before it is built ({across} across its sections times {along} along its rails, at their degree {degree}: its curves' knots don't line up, so each one's are kept apart), more than {PoleLimit}. Use fewer curves, or curves of fewer poles sharing their knots (each family's curves made alike, as by one fit), or fit it within the tolerance (NetworkSurfaceOptions.Fit)."),
                [("poles", estimate), ("limit", PoleLimit)], shapes);
        }
        bool fit = request.Options.Fit == NetworkFit.WithinTolerance;
        if (!fit)
            RefuseTooManyKnots();

        // Each section crosses each rail once, within a tenth of the tolerance
        var errors = new List<Diagnostic>();
        var crossings = new List<Point3D>();
        var crossed = new Dictionary<(int Section, int Rail), Contact>();
        double cornerGap = 0;
        foreach (var s in sections)
            foreach (var r in rails)
            {
                Cancellation.ThrowIfRequested(token);
                var (contacts, nearest) = Contacts(s, r, tolerance, size);
                if (contacts.Count > 1)
                {
                    var ordered = contacts.OrderBy(c => c.S).ToList();
                    var second = ordered[1];
                    string how = RunTogether(s, r, ordered, tolerance)
                        ? string.Create(CultureInfo.InvariantCulture, $"run together within the tolerance from {Formatting.Point(ordered[0].At)} to {Formatting.Point(ordered[^1].At)}")
                        : string.Create(CultureInfo.InvariantCulture, $"meet {contacts.Count} times ({string.Join(", ", ordered.Select(c => Formatting.Point(c.At)))})");
                    errors.Add(Located(Diagnostic.Error(ModelingDiagnostics.NetworkNotGrid, string.Create(CultureInfo.InvariantCulture,
                            $"Section {s.Index + 1} and rail {r.Index + 1} {how}, not cross once: a network's every section crosses every rail once, so where the surface passes through them can't be told. Split the curve, or trim it to one crossing."))
                        .WithValue("section", s.Index).WithValue("rail", r.Index).WithValue("count", contacts.Count), second.At)
                        .WithShapes([s.Edge, r.Edge]));
                    continue;
                }
                var contact = contacts.Count == 1 ? contacts[0] : nearest;
                if (!(contact.Gap <= meet))
                {
                    errors.Add(Located(Diagnostic.Error(ModelingDiagnostics.NetworkCurvesMiss, string.Create(CultureInfo.InvariantCulture,
                            $"Section {s.Index + 1} and rail {r.Index + 1} don't meet: they come no closer than {contact.Gap:G3} mm, at {Formatting.Point(contact.At)}, more than {meet:G3} mm (a tenth of the applied tolerance). Move one onto the other."))
                        .WithValue("section", s.Index).WithValue("rail", r.Index).WithValue("gap", contact.Gap).WithValue("limit", meet), contact.At)
                        .WithShapes([s.Edge, r.Edge]));
                    continue;
                }
                cornerGap = Math.Max(cornerGap, contact.Gap);
                crossings.Add(contact.At);
                crossed[(s.Index, r.Index)] = contact;
            }
        // No two sections, and no two rails, meet but at their ends (decision 3538): two rails that cross make the
        // surface between them fold over (a bow-tie) or pass through itself, whatever the normals do
        var tips = new List<Tip>();
        MeetOnlyAtEnds(sections, rails, tolerance, size, errors, tips, token);
        MeetOnlyAtEnds(rails, sections, tolerance, size, errors, tips, token);
        // Closed curves of one family with their seams in one place (decision 3523)
        if (errors.Count == 0)
        {
            SeamsAligned(sections, rails, crossed, tolerance, errors);
            SeamsAligned(rails, sections, crossed, tolerance, errors);
        }
        if (errors.Count > 0)
            throw Failures.Failed([.. errors]);

        // Asked tangent or curvature continuous at the boundary: the variational fill through the curves (decision 3522)
        bool continuous = !request.Options.TangentTo.IsEmpty || !request.Options.CurvatureTo.IsEmpty;
        // Asked fitted within the tolerance (decision 3544): the curves refitted on knots each family shares and the
        // Gordon surface summed on those, measured against the curves given. A network it doesn't take (a closed curve) is
        // built exactly, as by default; one it can't hold within the tolerance is refused
        (GordonSurface Surface, Measured Measure)? compact = null;
        if (fit)
        {
            compact = Compact(sections, rails, crossed, tolerance, shapes, refuse: !continuous, token);
            if (compact is null)
                RefuseTooManyKnots();
        }

        // Asked tangent or curvature continuous at the boundary: the variational fill through the curves (decision 3522),
        // placed by the fitted surface where one was asked and made
        var form = new Form();
        (Face, NetworkSurfaceReport) Tried() => continuous ? Continuous(request, sections, rails, applied, cornerGap, shapes, token, form, compact)
            : Exactly(request, sections, rails, all, applied, crossed, tips, crossings, cornerGap, shapes, token, form, compact);

        // Every check below is the surface's own. A surface made smooth (kernel decision 84101) that fails one gives way to the
        // creased one it took the place of, held to the same checks, so no network is refused for having been smoothed; what
        // was warned of the one given up goes with it. Where neither passes, the refusal is the creased one's
        using (var trial = WarningLog.Trying())
            try
            {
                var made = Tried();
                trial.Stands();
                return made;
            }
            catch (ModelingException) when (!form.IsCreased && form.Used.Any(s => s.Creased() is not null))
            {
            }
            catch (ModelingException)
            {
                trial.Stands();
                throw;
            }
        form.IsCreased = true;
        return Tried();
    }

    /// <summary>The kernel's surfaces used so far, and whether the creased one is to be used wherever it made a smooth one
    /// (decision 84110).</summary>
    private sealed class Form
    {
        public List<GordonSurface> Used { get; } = [];
        public bool IsCreased { get; set; }
    }

    /// <summary>
    /// The kernel's Gordon surface through the curves, measured; the creased one where <paramref name="form"/> asks for it,
    /// or where the smooth one is measured past the tolerance. No measure where it wasn't built,
    /// or takes too many poles where <paramref name="shapes"/> isn't given to refuse it with.
    /// </summary>
    private static (Result<GordonSurface> Made, Measured? Measure) Gordon(List<Curve3D> along, List<Curve3D> across, List<Strand> sections, List<Strand> rails, double tolerance,
                                                                          bool allowApproximate, Form form, Shape[]? shapes, CancellationToken token)
    {
        var made = Surfaces.Gordon(along, across, tolerance, allowApproximate);
        if (!made.TryGetValue(out var surface))
            return (made, null);
        if (form.IsCreased && surface.Creased() is { } creased)
            (made, surface) = (creased, creased.Value);
        form.Used.Add(surface);
        if (shapes is not null)
            CheckPoles(surface.Surface, shapes);
        else if (surface.Surface.ControlPoints.RowCount * surface.Surface.ControlPoints.ColumnCount > PoleLimit)
            return (made, null);
        var measure = Measure(surface.Surface, sections, rails, surface, tolerance, token);
        if (!(measure.Stated <= tolerance) && surface.Creased() is { } was)
        {
            form.IsCreased = true;
            (made, measure) = (was, Measure(was.Value.Surface, sections, rails, was.Value, tolerance, token));
        }
        return (made, measure);
    }

    private static (Face Face, NetworkSurfaceReport Report) Exactly(Request request, List<Strand> sections, List<Strand> rails, List<Strand> all, AppliedTolerance applied,
        Dictionary<(int Section, int Rail), Contact> crossed, List<Tip> tips, List<Point3D> crossings, double cornerGap, Shape[] shapes, CancellationToken token, Form form,
        (GordonSurface Surface, Measured Measure)? compact)
    {
        double tolerance = applied.Value;
        // The kernel's Gordon surface: exact, or approximate where allowed (and, where not, tried to say what it would give)
        GordonSurface? gordon = compact?.Surface;
        Measured? measure = compact?.Measure;
        var (made, taken) = compact is null ? Gordon([.. sections.Select(c => c.Curve)], [.. rails.Select(c => c.Curve)], sections, rails, tolerance, false, form, shapes, token)
            : (compact.Value.Surface, null);
        // What the kernel said of the surface used: of a crease it left
        IReadOnlyList<Diagnostic> creased = made.Diagnostics;
        string? inexact = null;
        Diagnostic? kernel = null;
        (Strand Strand, Point3D At)? worst = null;
        double exactDeviation = double.NaN;
        if (compact is not null)
        {
        }
        else if (made.TryGetValue(out var exact))
        {
            var measured = taken!;
            if (measured.Stated <= tolerance)
                (gordon, measure) = (exact, measured);
            else
            {
                (worst, exactDeviation) = (measured.Worst, measured.Stated);
                // Rational curves are named as the cause only where there are some (review 2, finding 4)
                var rational = all.Where(c => c.Curve.ToBSpline().TryGetValue(out var b) && b.IsRational).ToList();
                string why = rational.Count > 0
                    ? string.Create(CultureInfo.InvariantCulture, $"{Named(rational)} {(rational.Count == 1 ? "is" : "are")} rational, and rational curves of mixed weights (circular arcs of different spans, say) are more than the exact construction can hold together")
                    : "the exact construction doesn't hold its curves together within it";
                inexact = string.Create(CultureInfo.InvariantCulture,
                    $"The network surface built exactly through its curves is {measured.Stated:G3} mm from {measured.Worst.Strand.Name} {measured.Worst.Strand.Index + 1} at {Formatting.Point(measured.Worst.At)}, more than its tolerance of {tolerance:G3} mm: {why}.");
            }
        }
        else
        {
            kernel = made.Error!;
            if (!(kernel.TryGetValue("approximate", out var a) && a == 1))
                throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.NetworkFailed, string.Create(CultureInfo.InvariantCulture,
                        $"The kernel couldn't build the network surface through curves that cross once each: {kernel.Message}"))
                    .WithValue("stage", kernel.TryGetValue("stage", out var stage) ? stage : 0).WithValue("status", kernel.TryGetValue("status", out var status) ? status : 0).WithShapes(shapes), kernel]);
            inexact = string.Create(CultureInfo.InvariantCulture, $"The network surface can't be built exactly through its curves: the kernel's exact construction failed ({kernel.Message}).");
        }
        if (inexact is not null)
        {
            // Fitted: through polynomial curves within a twentieth of the tolerance of the rational ones, or the kernel's
            // approximate fallback; measured against the curves given, and checked for folds (which, where they are found,
            // are the refusal: an approximation that folds says the curves cross over each other between their crossings)
            var fitted = Fitted(sections, rails, tolerance, form, token);
            if (fitted is { } f)
                try
                {
                    CheckFolds(f.Surface.Surface, f.Measure);
                }
                catch (ModelingException e) when (TipNear(e, tips, crossings, tolerance) is { } tip)
                {
                    // The exact construction failed (or came out off its curves) where curves of one family meet at a tip,
                    // and the fit folds at it: the tip is the cause, not a fold in the network (review 2, finding 3;
                    // decision 3542)
                    var folded = e.Diagnostics.First(d => d.Code == ModelingDiagnostics.NetworkFolds);
                    var failed = Located(Diagnostic.Error(ModelingDiagnostics.NetworkFailed, string.Create(CultureInfo.InvariantCulture,
                            $"{inexact} {Named(tip.Curves, true)} meet at a tip at {Formatting.Point(tip.At)}, which the exact construction can't build through; fitted approximately, the surface folds back on itself at the tip (near {Formatting.Point(FoldAt(folded))}), so it is refused, with NetworkFit.ExactElseApproximate or without. End the {tip.Curves[0].Name}s short of the tip on a {(tip.Curves[0].IsSection ? "rail" : "section")} across them, and close the end another way (a Patch, say).")), tip.At)
                        .WithValue("tip", 1).WithValue(tip.Curves[0].Name, tip.Curves[0].Index).WithValue("other", tip.Curves[1].Index)
                        .WithShapes([.. tip.Curves.Select(c => (Shape)c.Edge)]);
                    throw kernel is null ? Failures.Failed([failed]) : Failures.Failed([failed, kernel]);
                }
            if (fitted is { } within && within.Measure.Stated <= tolerance && (request.Options.Fit == NetworkFit.ExactElseApproximate))
                (gordon, measure, creased) = (within.Surface with { IsApproximate = true }, within.Measure, within.Said);
            else
            {
                string would = fitted is not { } g ? " It couldn't be fitted approximately either."
                    : g.Measure.Stated <= tolerance
                        ? string.Create(CultureInfo.InvariantCulture, $" Fitted approximately (NetworkFit.ExactElseApproximate) it is {g.Measure.Stated:G3} mm from its curves at its farthest (the largest found), within its tolerance.")
                        : string.Create(CultureInfo.InvariantCulture, $" Fitted approximately it is {g.Measure.Stated:G3} mm from its curves, more than its tolerance, so it is refused too.");
                var error = Diagnostic.Error(ModelingDiagnostics.NetworkInexact, inexact + would).WithValue("tolerance", tolerance);
                if (!(request.Options.Fit == NetworkFit.ExactElseApproximate))
                    error = error.WithValue("approximate", 1);
                if (worst is { } w)
                    error = Located(error.WithValue(w.Strand.Name, w.Strand.Index).WithValue("deviation", exactDeviation), w.At).WithShapes([w.Strand.Edge]);
                else
                    error = error.WithShapes(shapes);
                if (fitted is { } h)
                    error = error.WithValue("fitted", h.Measure.Stated);
                throw kernel is null ? Failures.Failed([error]) : Failures.Failed([error, kernel]);
            }
        }
        var surface = gordon!.Surface;
        var final = measure!;
        int poleCount = surface.ControlPoints.RowCount * surface.ControlPoints.ColumnCount;

        // Folds, then ripples
        CheckFolds(surface, final);
        var ripple = Ripples(surface, final, token);
        if (ripple.Figure.Value > RippleLimit)
            WarningLog.Raise(Located(Diagnostic.Warning(ModelingDiagnostics.NetworkRipples, string.Create(CultureInfo.InvariantCulture,
                    $"The network surface bulges {ripple.Bulge:G3} mm from the Coons patch of a cell's own four curves near {Formatting.Point(ripple.At)}, {ripple.Figure.Value:P0} of the cell's diagonal, more than {RippleLimit:P0}: it waves between its curves while meeting them. Uneven spacing along the curves does this; space their crossings more evenly, or add curves."))
                .WithValue("section", ripple.Section).WithValue("rail", ripple.Rail).WithValue("ripple", ripple.Figure.Value).WithValue("bulge", ripple.Bulge), ripple.At));
        if (compact is null)
            WarnOfCrease(surface, final, sections, rails, creased, canFit: !all.Any(c => c.ClosedWithin(tolerance)));
        if (gordon.IsApproximate)
        {
            // A fit is asked for to have a smaller surface: one that takes more poles than the exact one says so (decision 84104)
            long? exactPoles = compact is null ? null : ExactPoles(sections, rails, crossed, tolerance, poleCount);
            string larger = exactPoles is { } fewer && fewer < poleCount
                ? string.Create(CultureInfo.InvariantCulture, $" It takes {poleCount} poles, more than the {fewer} the surface built exactly (NetworkFit.Exact) needs, or up to {4 * fewer} where that is smoothed between its curves: a looser Tolerance takes fewer.") : "";
            var approximate = Diagnostic.Warning(ModelingDiagnostics.NetworkApproximate, string.Create(CultureInfo.InvariantCulture,
                    $"The network surface was fitted {(compact is null ? "approximately" : "within its tolerance, as asked (NetworkSurfaceOptions.Fit)")}, not built exactly through its curves: it is {final.Stated:G3} mm from them at its farthest (the largest found), within its tolerance of {tolerance:G3} mm.{larger}"))
                .WithValue("deviation", final.Stated).WithValue("tolerance", tolerance).WithValue("fit", compact is null ? 0 : 1);
            WarningLog.Raise(larger.Length > 0 ? approximate.WithValue("poles", poleCount).WithValue("exact", exactPoles!.Value) : approximate);
        }

        // The guarantee: the kernel's proof that the surface neither folds nor passes through itself (decision 3624). A
        // sheet can pass through another with no normal turning over and no two curves meeting, beside a boundary curve
        // too; the 8 x 8 check above is only an early, located refusal
        Cancellation.ThrowIfRequested(token);
        ProveUnfolded(Surfaces.Folds(surface, surface.Bounds, token), shapes, token);

        if (!ShapeFactory.FromSurface(surface, checkResult: false).TryGetValue(out var face))
            throw Failures.Expected(ModelingDiagnostics.NetworkFailed, "The network surface's face couldn't be made from its surface.", shapes: shapes);
        var validation = face.Validate();
        if (!validation.IsValid)
            throw Failures.Invalid(face, validation, "The network surface");

        // Measured (decisions 3515, 3516): every curve against the surface both ways, on every span of the curve and the
        // surface, every peak refined, raised by its rounding; the ripple on every span of every cell, every peak refined
        var report = new NetworkSurfaceReport(!gordon.IsApproximate, applied, final.Figure, cornerGap,
            sections.All(c => c.ClosedWithin(tolerance)), rails.All(c => c.ClosedWithin(tolerance)), poleCount, ripple.Figure,
            [.. sections.Select(c => final.Curves[c])], [.. rails.Select(c => final.Curves[c])]);
        return (face, report);
    }

    // A fitted curve is held within this fraction of the tolerance of the curve given, at matched parameters; the rest is
    // for the gap at the crossings (a tenth) and the measure after
    internal const double FitFraction = 0.25;

    /// <summary>
    /// The surface fitted within the tolerance (<see cref="NetworkFit.WithinTolerance"/>, decision 3544): the curves
    /// refitted on knots each family shares and the Gordon surface summed on them (<see cref="NetworkFitting"/>), measured
    /// against the curves given both ways like any other, each curve's figure no less than its fitted curve's distance
    /// from it at matched parameters. Null where the network isn't one the fit takes (a closed curve), which is then built
    /// exactly; a curve that can't be fitted within the tolerance, or a surface measured past it, is refused where
    /// <paramref name="refuse"/> (else null too).
    /// </summary>
    private static (GordonSurface Surface, Measured Measure)? Compact(List<Strand> sections, List<Strand> rails,
        Dictionary<(int Section, int Rail), Contact> crossed, double tolerance, Shape[] shapes, bool refuse, CancellationToken token)
    {
        // A crossing within the tolerance of a curve's end is taken as at the end where it is so on every curve of the
        // family (as the kernel's Gordon snaps it), so the surface ends on the curve across it, not a sliver past it
        NetworkFitting.Curve Of(Strand c, List<Strand> across, Func<Strand, Contact> met) =>
            new(c.Curve, c.Range, [.. across.Select(x => c.IsSection ? met(x).S : met(x).R)], [.. across.Select(x => met(x).At)],
                [.. across.Select(x => c.P[0].DistanceTo(met(x).At) <= tolerance)], [.. across.Select(x => c.P[^1].DistanceTo(met(x).At) <= tolerance)],
                c.Knots, c.ClosedWithin(tolerance));
        var s = sections.Select(c => Of(c, rails, x => crossed[(c.Index, x.Index)])).ToList();
        var r = rails.Select(c => Of(c, sections, x => crossed[(x.Index, c.Index)])).ToList();
        var outcome = NetworkFitting.Fit(s, r, FitFraction * tolerance, token);
        if (outcome.Loose is { } loose)
        {
            if (!refuse)
                return null;
            var strand = (loose.IsSection ? sections : rails)[loose.Index];
            throw Failures.Failed([Located(Diagnostic.Error(ModelingDiagnostics.NetworkInexact, string.Create(CultureInfo.InvariantCulture,
                    $"The network surface can't be fitted within its tolerance of {tolerance:G3} mm (NetworkSurfaceOptions.Fit): {strand.Name} {strand.Index + 1}, refitted on {loose.Spans} spans of the knots its family shares, is still {loose.Deviation:G3} mm from the curve given at {Formatting.Point(loose.At)}, more than {FitFraction * tolerance:G3} mm (a quarter of the tolerance). Give a looser Tolerance, or build it exactly (NetworkFit.Exact)."))
                .WithValue(strand.Name, strand.Index).WithValue("deviation", loose.Deviation).WithValue("tolerance", tolerance).WithValue("fit", 1), loose.At)
                .WithShapes([strand.Edge])]);
        }
        if (outcome.Fit is not { } fit)
            return null;
        CheckPoles(fit.Surface, shapes);
        // Its figure (Deviation) is the measure below, set once measured
        var gordon = new GordonSurface(fit.Surface, true, 0, [.. fit.SectionV], [.. fit.RailU], default);
        var measured = Measure(fit.Surface, sections, rails, gordon, tolerance, token);
        // Each curve's figure: the larger of the surface measured against it and its fitted curve against it
        var curves = new Dictionary<Strand, NetworkCurveReport>();
        double largest = measured.Deviation;
        var worst = measured.Worst;
        foreach (var (strand, report) in measured.Curves)
        {
            double fitted = (strand.IsSection ? fit.SectionDeviation : fit.RailDeviation)[strand.Index];
            // Both measured on every span, every peak refined (decision 3516), each raised by its rounding (decision 3515)
            curves[strand] = report with { Deviation = report.Deviation.Max(Figure.Measured(fitted, measured.Scale)) };
            largest = Math.Max(largest, fitted);
        }
        measured = measured with { Deviation = largest, Curves = curves };
        gordon = gordon with { Deviation = measured.Figure };
        if (measured.Stated <= tolerance)
            return (gordon, measured);
        if (!refuse)
            return null;
        throw Failures.Failed([Located(Diagnostic.Error(ModelingDiagnostics.NetworkInexact, string.Create(CultureInfo.InvariantCulture,
                $"The network surface fitted within its tolerance (NetworkSurfaceOptions.Fit) is {measured.Stated:G3} mm from {worst.Strand.Name} {worst.Strand.Index + 1} at {Formatting.Point(worst.At)}, more than its tolerance of {tolerance:G3} mm. Give a looser Tolerance, or build it exactly (NetworkFit.Exact)."))
            .WithValue(worst.Strand.Name, worst.Strand.Index).WithValue("deviation", measured.Stated).WithValue("tolerance", tolerance).WithValue("fit", 1), worst.At)
            .WithShapes([worst.Strand.Edge])]);
    }

    private static void CheckPoles(BSplineSurface surface, Shape[] shapes)
    {
        int poles = surface.ControlPoints.RowCount * surface.ControlPoints.ColumnCount;
        if (poles > PoleLimit)
            throw Refusal(ModelingDiagnostics.NetworkTooComplex, string.Create(CultureInfo.InvariantCulture,
                $"The network surface takes {poles} poles, more than {PoleLimit}. Use fewer curves, or curves of fewer poles."),
                [("poles", poles), ("limit", PoleLimit)], shapes);
    }

    /// <summary>
    /// The network fitted: each rational curve (or any but a polynomial B-spline) replaced by a polynomial B-spline within
    /// a twentieth of the tolerance of it, the exact construction through those, or else the kernel's approximate fallback;
    /// measured against the curves given. Null where neither builds.
    /// </summary>
    private static (GordonSurface Surface, Measured Measure, IReadOnlyList<Diagnostic> Said)? Fitted(List<Strand> sections, List<Strand> rails, double tolerance, Form form, CancellationToken token)
    {
        List<Curve3D>? Polynomial(List<Strand> strands)
        {
            var curves = new List<Curve3D>();
            foreach (var strand in strands)
            {
                Cancellation.ThrowIfRequested(token);
                if (strand.Curve.ToBSpline().TryGetValue(out var b) && !b.IsRational)
                {
                    curves.Add(b);
                    continue;
                }
                int n = Math.Max(4 * strand.P.Length, 200);
                var points = new Point3D[n + 1];
                for (int k = 0; k <= n; k++)
                    points[k] = strand.Curve.Evaluate(strand.Range.Minimum + (strand.Range.Maximum - strand.Range.Minimum) * k / n);
                if (!BSplineCurve3D.Approximate(points, new ApproximationOptions { Tolerance = tolerance / 20, MaxDegree = 8, Continuity = Continuity.C2 }).TryGetValue(out var fit))
                    return null;
                curves.Add(fit);
            }
            return curves;
        }
        (Result<GordonSurface> Made, Measured? Measure) given = default;
        bool isMade = Polynomial(sections) is { } s && Polynomial(rails) is { } r && (given = Gordon(s, r, sections, rails, tolerance, true, form, null, token)).Measure is not null;
        if (!isMade && !given.Made.IsSuccess)
        {
            given = Gordon([.. sections.Select(c => c.Curve)], [.. rails.Select(c => c.Curve)], sections, rails, tolerance, true, form, null, token);
            isMade = given.Measure is not null && given.Made.Value.IsApproximate;
        }
        return isMade ? (given.Made.Value, given.Measure!, given.Made.Diagnostics) : null;
    }

    // ---- Before building: the poles, and closed curves' seams ----

    // The lower bound refuses at once only past this many times the limit (decision 3524)
    internal const int EstimateMargin = 2;

    /// <summary>
    /// A lower bound on the poles the kernel's Gordon surface would take, across and along, from the merged knot vectors
    /// (decision 3524), and the degree assumed. Gordon puts each family's curves on one knot vector: every curve's interior
    /// knots, as fractions of its range (curves made alike share theirs, merged within 1e-9; independent ones stay apart),
    /// and the other family's crossings at the degree. The degree is the curves' own: the kernel keeps it for polynomial
    /// curves (kernel decision 3526) and raises it to three times for a network with a rational curve, which this doesn't
    /// assume; the count after building catches what this misses (NBT review).
    /// </summary>
    private static (long Across, long Along, int Degree) Estimate(List<Strand> sections, List<Strand> rails)
    {
        var all = sections.Concat(rails).Select(c => c.Curve.ToBSpline().TryGetValue(out var b) ? b : null).ToList();
        int highest = all.Max(b => b?.Degree ?? 1);
        int degree = Math.Max(1, highest);
        long Along(List<Strand> family, int crossings)
        {
            // Each merged knot's multiplicity: its largest over the curves that have it
            var knots = new SortedDictionary<double, int>();
            foreach (var strand in family)
            {
                if (!strand.Curve.ToBSpline().TryGetValue(out var b))
                    continue;
                double first = b.Knots[0], span = b.Knots[^1] - first;
                for (int k = 1; k + 1 < b.Knots.Count; k++)
                {
                    double at = Math.Round((b.Knots[k] - first) / span, 9);
                    int multiplicity = Math.Min(degree, b.Multiplicities[k] + degree - b.Degree);
                    knots[at] = Math.Max(knots.GetValueOrDefault(at), multiplicity);
                }
            }
            return degree + 1 + knots.Values.Sum() + (long)Math.Max(0, crossings - 2) * degree;
        }
        return (Along(sections, rails.Count), Along(rails, sections.Count), degree);
    }

    /// <summary>
    /// The poles of the surface built exactly at its curves' own degree, where a fit of this many may be larger; the smooth
    /// form of it (kernel decision 84101) takes up to four times as many. Counted from the curves' knots and crossings, not
    /// built, as building it takes several times as long as a small fit. Rational curves', whose degree the
    /// construction settles only as it goes, and those running on past the outermost across them, are built to be counted.
    /// </summary>
    private static long? ExactPoles(List<Strand> sections, List<Strand> rails, Dictionary<(int Section, int Rail), Contact> crossed, double tolerance, int poles)
    {
        // It has at least its curves' own each way
        if ((long)sections.Max(c => c.Poles) * rails.Max(c => c.Poles) >= poles)
            return null;
        if (Counted(sections, rails, crossed) is { } u && Counted(rails, sections, crossed) is { } v)
            return u * v;
        var (across, along, _) = Estimate(sections, rails);
        return across * along <= EstimateMargin * PoleLimit
            && Surfaces.Gordon([.. sections.Select(c => c.Curve)], [.. rails.Select(c => c.Curve)], tolerance).TryGetValue(out var exact)
            ? (long)exact.Surface.ControlPoints.RowCount * exact.Surface.ControlPoints.ColumnCount : null;
    }

    /// <summary>
    /// The poles along a family's curves of the surface built exactly through polynomial curves: a knot of the full degree
    /// at each inner crossing, unless every curve crosses there at the same fraction; the curves' other knots, brought to
    /// the shared parameters by the map linear between crossings, those within 1e-9 one; and the blending's, at the average
    /// of three crossings running. Null for what it doesn't count.
    /// </summary>
    private static long? Counted(List<Strand> family, List<Strand> across, Dictionary<(int Section, int Rail), Contact> crossed)
    {
        const double same = 1e-9;
        var curves = new List<BSplineCurve3D>();
        foreach (var strand in family)
        {
            if (!strand.Curve.ToBSpline().TryGetValue(out var b) || b.IsRational || b.IsPeriodic)
                return null;
            curves.Add(b);
        }
        // Where each crosses the others, as fractions of its range, all run the way the first does
        double[][] at = [.. family.Select(c => across.Select(x =>
        {
            var met = crossed[c.IsSection ? (c.Index, x.Index) : (x.Index, c.Index)];
            double f = ((c.IsSection ? met.S : met.R) - c.Range.Minimum) / c.Range.Length;
            return f <= same ? 0 : f >= 1 - same ? 1 : f;
        }).ToArray())];
        int[] order = [.. Enumerable.Range(0, across.Count).OrderBy(k => at[0][k])];
        bool[] isTurned = [.. at.Select(a => a[order[0]] > a[order[^1]])];
        at = [.. at.Select((a, i) => order.Select(k => isTurned[i] ? 1 - a[k] : a[k]).ToArray())];
        double[] shared = [.. order.Select((_, k) => at.Average(a => a[k]))];
        if (at.Any(a => a[0] != 0 || a[^1] != 1 || a.Zip(a.Skip(1)).Any(x => !(x.Second - x.First > same))))
            return null;
        int blending = Math.Min(3, across.Count - 1), degree = Math.Max(blending, curves.Max(b => b.Degree));
        bool isMapped = at.Any(a => a.Zip(shared).Any(x => Math.Abs(x.First - x.Second) > same));
        var knots = new List<(double At, int Multiplicity)>();
        for (int k = 1; isMapped && k + 1 < shared.Length; k++)
            knots.Add((shared[k], degree));
        for (int k = 1; k + blending < shared.Length; k++)
            knots.Add((shared[k..(k + blending)].Average(), 1 + degree - blending));
        for (int i = 0; i < curves.Count; i++)
        {
            var b = curves[i];
            for (int k = 1; k + 1 < b.Knots.Count; k++)
            {
                double f = (b.Knots[k] - b.Knots[0]) / (b.Knots[^1] - b.Knots[0]);
                f = isTurned[i] ? 1 - f : f;
                int cell = Math.Clamp(Array.FindLastIndex(at[i], a => a <= f), 0, shared.Length - 2);
                double t = isMapped ? shared[cell] + (f - at[i][cell]) * (shared[cell + 1] - shared[cell]) / (at[i][cell + 1] - at[i][cell]) : f;
                knots.Add((t, Math.Min(degree, b.Multiplicities[k] + degree - b.Degree)));
            }
        }
        // Knots at one place are one, of the largest multiplicity
        knots.Sort();
        long count = degree + 1;
        for (int k = 0; k < knots.Count;)
        {
            int next = k + 1, multiplicity = knots[k].Multiplicity;
            for (; next < knots.Count && knots[next].At - knots[next - 1].At <= same; next++)
                multiplicity = Math.Max(multiplicity, knots[next].Multiplicity);
            (count, k) = (count + multiplicity, next);
        }
        return count;
    }

    /// <summary>
    /// The closed curves of a family, each against the first, refused where its seam (where it starts and ends) isn't in the
    /// same place across the other family: on the same curve of it, or between the same two (decision 3523). A surface
    /// closed round them has its seam along one line across; a closed curve starting elsewhere would twist the surface
    /// round onto itself, which the kernel either can't order or builds pinched.
    /// </summary>
    private static void SeamsAligned(List<Strand> family, List<Strand> across, Dictionary<(int Section, int Rail), Contact> crossed, double tolerance,
                                     List<Diagnostic> errors)
    {
        var closed = family.Where(c => c.ClosedWithin(tolerance)).ToList();
        if (closed.Count < 2)
            return;
        // Where each starts: on a curve across (its crossing at the start), or between the last and first crossed
        (bool On, int A, int B)? Seam(Strand x)
        {
            var at = new List<(double F, int Index, bool Start)>();
            foreach (var c in across)
            {
                if (!crossed.TryGetValue(x.IsSection ? (x.Index, c.Index) : (c.Index, x.Index), out var contact))
                    return null;
                double t = x.IsSection ? contact.S : contact.R;
                at.Add(((t - x.Range.Minimum) / (x.Range.Maximum - x.Range.Minimum), c.Index, contact.At.DistanceTo(x.P[0]) <= tolerance));
            }
            var on = at.Where(a => a.Start).Select(a => a.Index).DefaultIfEmpty(-1).Min();
            if (on >= 0)
                return (true, on, on);
            at.Sort((p, q) => p.F.CompareTo(q.F));
            return (false, Math.Min(at[0].Index, at[^1].Index), Math.Max(at[0].Index, at[^1].Index));
        }
        string Said((bool On, int A, int B) seam, string other) => seam.On
            ? $"on {other} {seam.A + 1}"
            : $"between {other}s {seam.A + 1} and {seam.B + 1}";
        if (Seam(closed[0]) is not { } first)
            return;
        string name = closed[0].Name, other = across[0].Name;
        foreach (var x in closed.Skip(1))
        {
            if (Seam(x) is not { } seam || seam == first)
                continue;
            errors.Add(Located(Diagnostic.Error(ModelingDiagnostics.NetworkSeamsMisaligned, string.Create(CultureInfo.InvariantCulture,
                    $"The closed {name}s' seams don't line up: {name} {closed[0].Index + 1} starts and ends {Said(first, other)}, but {name} {x.Index + 1} {Said(seam, other)}, at {Formatting.Point(x.P[0])}. A closed curve's start is the surface's seam, so every closed {name} must start in the same place across the {other}s: on the same {other}, or between the same two. Start {name} {x.Index + 1} there."))
                .WithValue(name, x.Index).WithValue("other", closed[0].Index), x.P[0])
                .WithShapes([closed[0].Edge, x.Edge]));
            return;
        }
    }

    // ---- Where a section meets a rail ----

    private readonly record struct Contact(double S, double R, double Gap, Point3D At);

    /// <summary>
    /// Every pair of one family (two sections, or two rails) that meets anywhere but at an end of both, an error each
    /// (decision 3538). Curves of one family lie side by side across the surface, so where two of them touch, the
    /// surface between them pinches to a point there and, past it, comes back the other way: a bow-tie, or a sheet passing
    /// through another. Where they meet at their ends (a tip, a pole every rail runs into), the surface's side collapses
    /// there, which a surface may do.
    /// </summary>
    private static void MeetOnlyAtEnds(List<Strand> family, List<Strand> across, double tolerance, double size, List<Diagnostic> errors,
                                       List<Tip> tips, CancellationToken token)
    {
        // Where every curve across is closed, one pair of this family may be the same curve at their seam: the first
        // and the last, closing the surface round (decision 3541)
        bool closedAcross = across.All(c => c.ClosedWithin(tolerance));
        bool seamTaken = false;
        for (int a = 0; a < family.Count; a++)
            for (int b = a + 1; b < family.Count; b++)
            {
                Cancellation.ThrowIfRequested(token);
                Strand x = family[a], y = family[b];
                var (contacts, _) = Contacts(x, y, tolerance, size);
                var inside = contacts.Where(c => !(AtEnd(x, c.At, tolerance) && AtEnd(y, c.At, tolerance))).OrderBy(c => c.S).ToList();
                if (inside.Count > 0 && closedAcross && !seamTaken && Coincide(x, y, tolerance) && across.All(c => DistanceToCurve(x, c.P[0]) <= tolerance))
                {
                    seamTaken = true;
                    continue;
                }
                if (inside.Count == 0)
                {
                    foreach (var c in contacts)
                        AddTip(tips, c.At, x, y, tolerance);
                    continue;
                }
                string name = x.Name, plural = x.IsSection ? "sections" : "rails";
                string how = inside.Count > 1 && RunTogether(x, y, inside, tolerance)
                    ? string.Create(CultureInfo.InvariantCulture, $"run together within the tolerance from {Formatting.Point(inside[0].At)} to {Formatting.Point(inside[^1].At)}")
                    : string.Create(CultureInfo.InvariantCulture, $"meet at {string.Join(", ", inside.Select(c => Formatting.Point(c.At)))}");
                errors.Add(Located(Diagnostic.Error(ModelingDiagnostics.NetworkFolds, string.Create(CultureInfo.InvariantCulture,
                        $"{char.ToUpperInvariant(name[0])}{name[1..]}s {x.Index + 1} and {y.Index + 1} {how}, not only at their ends: the surface between them would pinch there and fold over, or pass through itself. A network's {plural} lie side by side and meet, if at all, only where they all end together. Move one off the other."))
                    .WithValue(name, x.Index).WithValue("other", y.Index), inside[0].At)
                    .WithShapes([x.Edge, y.Edge]));
            }
    }

    /// <summary>A point where curves of one family meet at their ends.</summary>
    private sealed record Tip(Point3D At, List<Strand> Curves);

    private static void AddTip(List<Tip> tips, Point3D at, Strand x, Strand y, double tolerance)
    {
        var tip = tips.FirstOrDefault(t => t.At.DistanceTo(at) <= 10 * tolerance && t.Curves[0].IsSection == x.IsSection);
        if (tip is null)
            tips.Add(tip = new Tip(at, []));
        foreach (var c in new[] { x, y })
            if (!tip.Curves.Contains(c))
                tip.Curves.Add(c);
        tip.Curves.Sort((p, q) => p.Index.CompareTo(q.Index));
    }

    /// <summary>
    /// The tip a fold refused in <paramref name="e"/> lies at, if any: no further from it than the nearest crossing of a
    /// section and a rail other than at the tip, so within the cells that run into the tip.
    /// </summary>
    private static Tip? TipNear(ModelingException e, List<Tip> tips, List<Point3D> crossings, double tolerance)
    {
        if (tips.Count == 0 || e.Diagnostics.FirstOrDefault(d => d.Code == ModelingDiagnostics.NetworkFolds) is not { } fold
            || !fold.TryGetValue("x", out _))
            return null;
        var at = FoldAt(fold);
        foreach (var tip in tips)
        {
            double reach = crossings.Where(c => c.DistanceTo(tip.At) > 10 * tolerance).Select(c => c.DistanceTo(tip.At)).DefaultIfEmpty(double.PositiveInfinity).Min();
            if (at.DistanceTo(tip.At) <= reach)
                return tip;
        }
        return null;
    }

    private static Point3D FoldAt(Diagnostic d) =>
        d.TryGetValue("x", out var x) && d.TryGetValue("y", out var y) && d.TryGetValue("z", out var z) ? new Point3D(x, y, z) : Point3D.Origin;

    // "Rail 2", "Sections 1 and 3", "Rails 1, 2, 3 and 4", "Sections 1 and 2, and rail 3"
    private static string Named(List<Strand> curves, bool capital = false)
    {
        static string And(List<string> items) => items.Count == 1 ? items[0] : $"{string.Join(", ", items[..^1])} and {items[^1]}";
        var parts = curves.GroupBy(c => c.IsSection).OrderBy(g => g.Key ? 0 : 1).Select(g =>
        {
            var numbers = g.OrderBy(c => c.Index).Select(c => (c.Index + 1).ToString(CultureInfo.InvariantCulture)).ToList();
            return $"{(g.Key ? "section" : "rail")}{(numbers.Count == 1 ? "" : "s")} {And(numbers)}";
        }).ToList();
        string said = parts.Count == 1 ? parts[0] : $"{parts[0]}, and {parts[1]}";
        return capital ? $"{char.ToUpperInvariant(said[0])}{said[1..]}" : said;
    }

    // Whether the two curves are the same curve within the tolerance: each one's samples within it of the other
    private static bool Coincide(Strand a, Strand b, double tolerance) =>
        a.P.All(p => DistanceToCurve(b, p) <= tolerance) && b.P.All(p => DistanceToCurve(a, p) <= tolerance);

    // Whether p is at one of the strand's ends, within the tolerance
    private static bool AtEnd(Strand strand, Point3D p, double tolerance) =>
        p.DistanceTo(strand.P[0]) <= tolerance || p.DistanceTo(strand.P[^1]) <= tolerance;

    // Whether the contacts (ordered along a) are one stretch where the two curves run together within the tolerance, not
    // separate crossings: midway between each two, the curves are still within it
    private static bool RunTogether(Strand a, Strand b, List<Contact> ordered, double tolerance)
    {
        for (int k = 0; k + 1 < ordered.Count; k++)
            if (!(DistanceToCurve(b, a.Curve.Evaluate(0.5 * (ordered[k].S + ordered[k + 1].S))) <= tolerance))
                return false;
        return true;
    }

    /// <summary>
    /// Every place the two curves come within the tolerance of each other (each a local least distance, refined by
    /// Gauss-Newton from the closest pair of the two polylines' pieces), one per point; and their nearest approach.
    /// </summary>
    private static (List<Contact> Contacts, Contact Nearest) Contacts(Strand a, Strand b, double tolerance, double size)
    {
        var found = new List<Contact>();
        Contact nearest = new(0, 0, double.PositiveInfinity, Point3D.Origin);
        double bestPiece = double.PositiveInfinity;
        (int I, int J, double S, double T) bestAt = default;
        double sagB = b.Sag.Max();
        for (int i = 0; i < a.Sag.Length; i++)
        {
            Point3D p0 = a.P[i], p1 = a.P[i + 1];
            for (int j = 0; j < b.Sag.Length; j++)
            {
                Point3D q0 = b.P[j], q1 = b.P[j + 1];
                double margin = 2 * (a.Sag[i] + b.Sag[j]) + tolerance;
                // Boxes first
                if (Apart(p0, p1, q0, q1, Math.Max(margin, bestPiece - margin) + 2 * (a.Sag[i] + sagB)))
                    continue;
                var (d, s, t) = SegmentDistance(p0, p1, q0, q1);
                if (d < bestPiece)
                {
                    bestPiece = d;
                    bestAt = (i, j, s, t);
                }
                if (d <= margin)
                    Add(found, Refined(a, b, Lerp(a.T, i, s), Lerp(b.T, j, t)), tolerance, size);
            }
        }
        if (double.IsFinite(bestPiece))
            nearest = Refined(a, b, Lerp(a.T, bestAt.I, bestAt.S), Lerp(b.T, bestAt.J, bestAt.T));
        foreach (var c in found)
            if (c.Gap < nearest.Gap)
                nearest = c;
        return (found, nearest);

        static double Lerp(double[] t, int i, double f) => t[i] + f * (t[i + 1] - t[i]);
    }

    // A contact found, unless it is one found already (within 10 tolerances, or 1e-9 of the size)
    private static void Add(List<Contact> found, Contact c, double tolerance, double size)
    {
        if (!(c.Gap <= tolerance))
            return;
        double same = Math.Max(10 * tolerance, 1e-9 * size);
        for (int k = 0; k < found.Count; k++)
            if (found[k].At.DistanceTo(c.At) <= same)
            {
                if (c.Gap < found[k].Gap)
                    found[k] = c;
                return;
            }
        found.Add(c);
    }

    private static bool Apart(Point3D p0, Point3D p1, Point3D q0, Point3D q1, double margin) =>
        Math.Min(p0.X, p1.X) - margin > Math.Max(q0.X, q1.X) || Math.Min(q0.X, q1.X) - margin > Math.Max(p0.X, p1.X)
        || Math.Min(p0.Y, p1.Y) - margin > Math.Max(q0.Y, q1.Y) || Math.Min(q0.Y, q1.Y) - margin > Math.Max(p0.Y, p1.Y)
        || Math.Min(p0.Z, p1.Z) - margin > Math.Max(q0.Z, q1.Z) || Math.Min(q0.Z, q1.Z) - margin > Math.Max(p0.Z, p1.Z);

    // The least distance between two segments, and where on each (0 to 1)
    private static (double D, double S, double T) SegmentDistance(Point3D p0, Point3D p1, Point3D q0, Point3D q1)
    {
        Vector3D u = p1 - p0, v = q1 - q0, w = p0 - q0;
        double a = u.Dot(u), b = u.Dot(v), c = v.Dot(v), d = u.Dot(w), e = v.Dot(w);
        double denominator = a * c - b * b, s, t;
        if (a <= 1e-300 && c <= 1e-300)
            return (p0.DistanceTo(q0), 0, 0);
        if (a <= 1e-300)
            (s, t) = (0, Math.Clamp(e / c, 0, 1));
        else if (c <= 1e-300)
            (s, t) = (Math.Clamp(-d / a, 0, 1), 0);
        else
        {
            s = denominator > 1e-14 * a * c ? Math.Clamp((b * e - c * d) / denominator, 0, 1) : 0;
            t = (b * s + e) / c;
            if (t < 0)
                (t, s) = (0, Math.Clamp(-d / a, 0, 1));
            else if (t > 1)
                (t, s) = (1, Math.Clamp((b - d) / a, 0, 1));
        }
        var pp = p0 + s * u;
        var qq = q0 + t * v;
        return (pp.DistanceTo(qq), s, t);
    }

    // The two curves' nearest points from (s, t), by Gauss-Newton on |A(s) - B(t)|², kept in their ranges
    private static Contact Refined(Strand a, Strand b, double s, double t)
    {
        for (int iteration = 0; iteration < 30; iteration++)
        {
            var da = a.Curve.Derivatives(s, 1);
            var db = b.Curve.Derivatives(t, 1);
            Vector3D r = da.Point - db.Point, ta = da.FirstDerivative, tb = db.FirstDerivative;
            double m11 = ta.Dot(ta), m12 = -ta.Dot(tb), m22 = tb.Dot(tb), g1 = ta.Dot(r), g2 = -tb.Dot(r);
            double det = m11 * m22 - m12 * m12;
            double ds, dt;
            if (Math.Abs(det) > 1e-14 * Math.Max(1e-300, m11 * m22))
                (ds, dt) = (-(m22 * g1 - m12 * g2) / det, -(m11 * g2 - m12 * g1) / det);
            else
                (ds, dt) = (m11 > 1e-300 ? -g1 / m11 : 0, m22 > 1e-300 ? -g2 / m22 : 0);
            double ns = Math.Clamp(s + ds, a.Range.Minimum, a.Range.Maximum), nt = Math.Clamp(t + dt, b.Range.Minimum, b.Range.Maximum);
            bool done = Math.Abs(ns - s) <= 1e-15 * (1 + Math.Abs(s)) && Math.Abs(nt - t) <= 1e-15 * (1 + Math.Abs(t));
            (s, t) = (ns, nt);
            if (done)
                break;
        }
        Point3D pa = a.Curve.Evaluate(s), pb = b.Curve.Evaluate(t);
        return new Contact(s, t, pa.DistanceTo(pb), Mid(pa, pb));
    }

    private static Diagnostic Located(Diagnostic d, Point3D at) => d.WithValue("x", at.X).WithValue("y", at.Y).WithValue("z", at.Z);

    private static double Diagonal(IEnumerable<Point3D> points)
    {
        double x0 = double.MaxValue, y0 = double.MaxValue, z0 = double.MaxValue, x1 = double.MinValue, y1 = double.MinValue, z1 = double.MinValue;
        foreach (var p in points)
            (x0, y0, z0, x1, y1, z1) = (Math.Min(x0, p.X), Math.Min(y0, p.Y), Math.Min(z0, p.Z), Math.Max(x1, p.X), Math.Max(y1, p.Y), Math.Max(z1, p.Z));
        return new Point3D(x0, y0, z0).DistanceTo(new Point3D(x1, y1, z1));
    }

    // ---- The surface measured against its curves ----

    private sealed record Measured(double Deviation, (Strand Strand, Point3D At) Worst, Dictionary<Strand, NetworkCurveReport> Curves,
                                   double[] U, double[] V, int[] RailAtU, int[] SectionAtV, double Scale)
    {
        /// <summary>The deviation as stated: what was found raised by its rounding (decision 3515), which every judgment
        /// against the tolerance uses, so a result is never said within a tolerance its figure exceeds.</summary>
        public double Stated => Figure.Measured(Deviation, Scale).Value;

        /// <summary>The deviation's figure: measured on every span of the curves and the surface, every peak refined (decision 3516).</summary>
        public Figure Figure => Figure.Measured(Deviation, Scale);
    }

    /// <summary>The largest coordinate magnitude of a surface's poles and its curves' points: what a measure of it rounds
    /// with (decision 3515).</summary>
    private static double ScaleOf(BSplineSurface surface, IEnumerable<Strand> strands)
    {
        double most = 0;
        static double Of(Point3D p) => Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z)));
        var poles = surface.ControlPoints;
        for (int i = 0; i < poles.RowCount; i++)
            for (int j = 0; j < poles.ColumnCount; j++)
                most = Math.Max(most, Of(poles[i, j]));
        foreach (var strand in strands)
            most = Math.Max(most, DenseMeasure.ScaleOf(strand.Curve, strand.MP));
        return most;
    }

    /// <summary>
    /// The surface against every curve, both ways: the curve's points from the surface (Gauss-Newton from the nearest of a
    /// grid, then marching), and the surface's iso-parametric line at the curve (the v of a section, the u of a rail, as the
    /// kernel placed it) from the curve. Also each curve's place across the surface and its direction.
    /// </summary>
    private static Measured Measure(BSplineSurface surface, List<Strand> sections, List<Strand> rails, GordonSurface gordon, double tolerance, CancellationToken token)
    {
        var (ub, vb) = surface.Bounds;
        var sheet = new NetworkSheet(surface);
        var seeds = SeedGrid(sheet);
        double largest = 0;
        (Strand, Point3D) worst = (sections[0], sections[0].P[0]);
        var curves = new Dictionary<Strand, NetworkCurveReport>();
        var vs = gordon.ProfileParameters;
        var us = gordon.GuideParameters;
        var sectionAtV = Enumerable.Repeat(-1, vs.Length).ToArray();
        var railAtU = Enumerable.Repeat(-1, us.Length).ToArray();
        // What the measure rounds with, and the level below which a sampled peak is rounding's and isn't refined (decision 3515)
        double scale = ScaleOf(surface, sections.Concat(rails));
        double floor = Figure.RoundingAllowance(0, scale);
        double[] uKnots = [.. surface.UKnots.Distinct().Order()], vKnots = [.. surface.VKnots.Distinct().Order()];
        int surfaceEach = (surface.IsURational || surface.IsVRational ? 2 : 1) * (Math.Max(surface.UDegree, surface.VDegree) + 2);
        foreach (var strand in sections.Concat(rails))
        {
            Cancellation.ThrowIfRequested(token);
            // The curve's points from the surface, marching: on every span of the curve (its measure's points, MT), and
            // where the path of its feet crosses a knot line of the surface (placed linearly between them), every
            // local largest above the rounding allowance refined by Brent's method (decision 3516)
            double off = 0;
            Point3D offAt = strand.MP[0];
            var (u, v) = Seed(seeds, strand.MP[0]);
            (double Distance, double U, double V) Foot(Point3D p, double u0, double v0)
            {
                var (q, nu, nv) = NearestOn(sheet, p, u0, v0);
                double d = q.DistanceTo(p);
                if (d > 1e-9 * (1 + Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z)) && Seed(seeds, p) is var again && NearestOn(sheet, p, again.U, again.V) is var other
                    && other.At.DistanceTo(p) < d)
                    (nu, nv, d) = (other.U, other.V, other.At.DistanceTo(p));
                return (d, nu, nv);
            }
            var ts = new List<double>(strand.MT);
            var uvs = new List<(double U, double V)>(ts.Count);
            for (int k = 0; k < ts.Count; k++)
            {
                if ((k & 255) == 255)
                    Cancellation.ThrowIfRequested(token);
                var f = Foot(strand.Curve.Evaluate(ts[k]), u, v);
                (u, v) = (f.U, f.V);
                uvs.Add((u, v));
            }
            var breaks = new List<double>();
            for (int k = 0; k + 1 < ts.Count; k++)
                for (int axis = 0; axis < 2; axis++)
                {
                    double x0 = axis == 0 ? uvs[k].U : uvs[k].V, x1 = axis == 0 ? uvs[k + 1].U : uvs[k + 1].V;
                    // Placed by the feet's parameters taken linearly between the two samples: a break near the knot line is
                    // what the parts need, not the line itself
                    foreach (double knot in (axis == 0 ? uKnots : vKnots).Where(x => x > Math.Min(x0, x1) && x < Math.Max(x0, x1)))
                        breaks.Add(ts[k] + (ts[k + 1] - ts[k]) * (knot - x0) / (x1 - x0));
                }
            double[] sites = [.. ts];
            if (breaks.Count > 0)
            {
                // The crossings' parts take the surface's points a span too
                sites = DenseMeasure.Sites(ts[0], ts[^1], ts.Concat(breaks), 1);
                var more = new List<double>();
                foreach (double x in breaks)
                {
                    int i = Array.BinarySearch(sites, x);
                    if (i < 0)
                        continue;
                    double lo = sites[Math.Max(0, i - 1)], hi = sites[Math.Min(sites.Length - 1, i + 1)];
                    for (int g = 1; g < surfaceEach; g++)
                    {
                        more.Add(lo + (x - lo) * g / surfaceEach);
                        more.Add(x + (hi - x) * g / surfaceEach);
                    }
                }
                sites = DenseMeasure.Sites(ts[0], ts[^1], sites.Concat(more), 1);
                uvs.Clear();
                (u, v) = Seed(seeds, strand.Curve.Evaluate(sites[0]));
                foreach (double t in sites)
                {
                    var f = Foot(strand.Curve.Evaluate(t), u, v);
                    (u, v) = (f.U, f.V);
                    uvs.Add((u, v));
                }
            }
            double FromSurface(double t)
            {
                int i = Array.BinarySearch(sites, t);
                if (i < 0)
                    i = Math.Clamp(~i, 0, sites.Length - 1);
                return Foot(strand.Curve.Evaluate(t), uvs[i].U, uvs[i].V).Distance;
            }
            var (most, mostAt) = DenseMeasure.LargestAt(FromSurface, sites, floor, 1e-6, 0.25);
            if (most > off)
                (off, offAt) = (most, strand.Curve.Evaluate(mostAt));
            // Its place: the nearest of the kernel's isos to its middle's, and its direction against the surface's
            var mid = uvs[uvs.Count / 2];
            var iso = strand.IsSection ? vs : us;
            double at0 = strand.IsSection ? mid.V : mid.U;
            int order = Enumerable.Range(0, iso.Length).MinBy(k => Math.Abs(iso[k] - at0));
            var dd = surface.Derivatives(mid.U, mid.V, 1);
            var tangent = strand.Curve.Derivative(sites[sites.Length / 2], 1);
            bool reversed = tangent.Dot(strand.IsSection ? dd.DerivativeU : dd.DerivativeV) < 0;
            if (strand.IsSection)
                sectionAtV[order] = strand.Index;
            else
                railAtU[order] = strand.Index;
            // The surface's iso there from the curve: on every span of the surface along it, and where the curve's knots
            // fall on it (its feet's parameters), each part at the surface's points a span and the curve's, every local
            // largest refined (decision 3516)
            double isoValue = iso[order];
            var along = strand.IsSection ? ub : vb;
            var isoBreaks = new List<double>(strand.IsSection ? uKnots : vKnots);
            foreach (double knot in strand.Knots)
            {
                int i = Array.BinarySearch(sites, knot);
                if (i < 0)
                    i = Math.Clamp(~i, 0, sites.Length - 1);
                isoBreaks.Add(strand.IsSection ? uvs[i].U : uvs[i].V);
            }
            var isoSites = DenseMeasure.Sites(along.Minimum, along.Maximum, isoBreaks, Math.Max(surfaceEach, strand.Each));
            var (fromCurve, fromCurveAt) = DenseMeasure.LargestAt(w => MeasuredDistanceToCurve(strand, strand.IsSection ? sheet.Evaluate(w, isoValue) : sheet.Evaluate(isoValue, w)),
                                                                  isoSites, floor, 1e-6, 0.25);
            if (fromCurve > off)
                (off, offAt) = (fromCurve, strand.IsSection ? surface.Evaluate(fromCurveAt, isoValue) : surface.Evaluate(isoValue, fromCurveAt));
            // Measured (decisions 3515, 3516), raised by its rounding
            curves[strand] = new NetworkCurveReport(strand.Index, order, reversed, Figure.Measured(off, scale));
            if (off > largest)
                (largest, worst) = (off, (strand, offAt));
        }
        return new Measured(largest, worst, curves, [.. us], [.. vs], railAtU, sectionAtV, scale);
    }

    // The surface's points on a grid, from which projections start
    private static (int N, double[] U, double[] V, Point3D[,] P) SeedGrid(NetworkSheet surface)
    {
        const int n = 24;
        var (ub, vb) = surface.Surface.Bounds;
        var u = new double[n + 1];
        var v = new double[n + 1];
        var p = new Point3D[n + 1, n + 1];
        for (int i = 0; i <= n; i++)
        {
            u[i] = ub.Minimum + (ub.Maximum - ub.Minimum) * i / n;
            v[i] = vb.Minimum + (vb.Maximum - vb.Minimum) * i / n;
        }
        for (int i = 0; i <= n; i++)
            for (int j = 0; j <= n; j++)
                p[i, j] = surface.Evaluate(u[i], v[j]);
        return (n, u, v, p);
    }

    private static (double U, double V) Seed((int N, double[] U, double[] V, Point3D[,] P) grid, Point3D p)
    {
        double best = double.PositiveInfinity;
        (double, double) at = (grid.U[0], grid.V[0]);
        for (int i = 0; i <= grid.N; i++)
            for (int j = 0; j <= grid.N; j++)
            {
                double d = grid.P[i, j].DistanceTo(p);
                if (d < best)
                    (best, at) = (d, (grid.U[i], grid.V[j]));
            }
        return at;
    }

    // The point of the surface nearest p, by Gauss-Newton steps from (u, v), kept in the surface's bounds
    private static (Point3D At, double U, double V) NearestOn(NetworkSheet surface, Point3D p, double u, double v)
    {
        var (us, vs) = surface.Surface.Bounds;
        var (q, su, sv) = surface.First(u, v);
        for (int iteration = 0; iteration < 30; iteration++)
        {
            Vector3D r = p - q;
            double a = su.Dot(su), b = su.Dot(sv), c = sv.Dot(sv), det = a * c - b * b;
            double ru = su.Dot(r), rv = sv.Dot(r), du, dv;
            if (Math.Abs(det) > 1e-14 * Math.Max(1e-300, a * c))
                (du, dv) = ((c * ru - b * rv) / det, (a * rv - b * ru) / det);
            else
                (du, dv) = (a > 1e-300 ? ru / a : 0, c > 1e-300 ? rv / c : 0);
            (u, v) = (Math.Clamp(u + du, us.Minimum, us.Maximum), Math.Clamp(v + dv, vs.Minimum, vs.Maximum));
            var was = q;
            (q, su, sv) = surface.First(u, v);
            if (q.DistanceTo(was) <= 1e-14 * (1 + Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z)))
                break;
        }
        return (q, u, v);
    }

    // The distance from p to the curve: Newton from the nearest point of the chords between its measure's points and, where
    // p isn't on the curve there, from the nearest of its samples and, apart, of its measure's points (every span, so a
    // narrow tooth's too), kept in its range; the nearest foot. A foot is a point of the curve, so the distance never
    // understates; seeded on every span, it doesn't overstate by settling on a far local nearest. The chords are for a tight
    // bend, as of a rail that crosses a narrow strip at a slant: the nearest of the points can lie on the bend's other
    // side, and the steps from it stay there (decision 84108)
    private static double MeasuredDistanceToCurve(Strand strand, Point3D p)
    {
        int chord = 0;
        double part = 0, best = double.PositiveInfinity;
        for (int k = 0; k + 1 < strand.MP.Length; k++)
        {
            var from = strand.MP[k];
            double x = strand.MP[k + 1].X - from.X, y = strand.MP[k + 1].Y - from.Y, z = strand.MP[k + 1].Z - from.Z;
            double px = p.X - from.X, py = p.Y - from.Y, pz = p.Z - from.Z, square = x * x + y * y + z * z;
            double at = square > 0 ? Math.Clamp((px * x + py * y + pz * z) / square, 0, 1) : 0;
            (px, py, pz) = (px - at * x, py - at * y, pz - at * z);
            double d = px * px + py * py + pz * pz;
            if (d < best)
                (best, chord, part) = (d, k, at);
        }
        double t = strand.MT[chord] + part * (strand.MT[chord + 1] - strand.MT[chord]);
        double found = DistanceFrom(strand, p, strand.Curve.Evaluate(t), t);
        if (found <= 1e-13 * (1 + Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z)))
            return found;
        int sample = NearestOf(strand.P, p), measured = NearestOf(strand.MP, p);
        found = Math.Min(found, DistanceFrom(strand, p, strand.P[sample], strand.T[sample]));
        // The measure's points take in the samples: where both start in one place they end in one
        return strand.T[sample] == strand.MT[measured] ? found : Math.Min(found, DistanceFrom(strand, p, strand.MP[measured], strand.MT[measured]));
    }

    // The distance from p to the curve: Newton from the nearest of its samples, kept in its range
    private static double DistanceToCurve(Strand strand, Point3D p)
    {
        int sample = NearestOf(strand.P, p);
        return DistanceFrom(strand, p, strand.P[sample], strand.T[sample]);
    }

    // The first of the points nearest p
    private static int NearestOf(Point3D[] points, Point3D p)
    {
        int nearest = 0;
        double best = double.PositiveInfinity;
        for (int k = 0; k < points.Length; k++)
        {
            double x = points[k].X - p.X, y = points[k].Y - p.Y, z = points[k].Z - p.Z, d = x * x + y * y + z * z;
            if (d < best)
                (best, nearest) = (d, k);
        }
        return nearest;
    }

    private static double DistanceFrom(Strand strand, Point3D p, Point3D start, double t)
    {
        double best = start.DistanceTo(p);
        for (int iteration = 0; iteration < 30; iteration++)
        {
            var d = strand.Curve.Derivatives(t, 2);
            Vector3D r = d.Point - p;
            double g = r.Dot(d.FirstDerivative), h = d.FirstDerivative.Dot(d.FirstDerivative) + r.Dot(d.SecondDerivative);
            if (!(h > 0))
                h = d.FirstDerivative.Dot(d.FirstDerivative);
            if (!(h > 1e-300))
                break;
            double next = Math.Clamp(t - g / h, strand.Range.Minimum, strand.Range.Maximum);
            bool done = Math.Abs(next - t) <= 1e-15 * (1 + Math.Abs(t));
            t = next;
            if (done)
                break;
        }
        return Math.Min(best, strand.Curve.Evaluate(t).DistanceTo(p));
    }

    // ---- Folds and ripples ----

    // Each cell's lines: the kernel's isos, with the surface's own bounds where no curve lies there
    private static (double[] Lines, int[] Given) Lines(double[] isos, int[] given, Interval bounds)
    {
        var lines = new List<(double At, int Given)>();
        for (int k = 0; k < isos.Length; k++)
            lines.Add((isos[k], given[k]));
        double span = bounds.Maximum - bounds.Minimum;
        if (lines.All(l => Math.Abs(l.At - bounds.Minimum) > 1e-9 * span))
            lines.Add((bounds.Minimum, -1));
        if (lines.All(l => Math.Abs(l.At - bounds.Maximum) > 1e-9 * span))
            lines.Add((bounds.Maximum, -1));
        lines.Sort((x, y) => x.At.CompareTo(y.At));
        return ([.. lines.Select(l => l.At)], [.. lines.Select(l => l.Given)]);
    }

    private readonly record struct Ripple(double Ratio, double Bulge, Point3D At, int Section, int Rail, double Scale)
    {
        /// <summary>The ratio's figure (decisions 3515, 3516): measured on every span of every cell, every peak refined,
        /// raised by its rounding.</summary>
        public Figure Figure => Figure.Measured(Ratio, Scale);
    }

    /// <summary>
    /// Each cell's largest distance from the Coons patch of its own four sides (the surface's isos along its curves), over
    /// the cell's diagonal (decision 3516): sampled on every knot span of the surface inside the cell, at its degree plus
    /// two points a span each way (six at least), and every local largest refined by Brent's method in each parameter in
    /// turn. A bulge is a combination of nine of the surface's points, so it rounds by about four of a point's distances:
    /// its rounding scale is four times the poles' magnitude, over the diagonal (decision 3515).
    /// </summary>
    private static Ripple Ripples(BSplineSurface surface, Measured measure, CancellationToken token)
    {
        var (ub, vb) = surface.Bounds;
        var sheet = new NetworkSheet(surface);
        var (u, railAt) = Lines(measure.U, measure.RailAtU, ub);
        var (v, sectionAt) = Lines(measure.V, measure.SectionAtV, vb);
        double[] uKnots = [.. surface.UKnots.Distinct()], vKnots = [.. surface.VKnots.Distinct()];
        int uEach = Math.Max(6, surface.UDegree + 2) * (surface.IsURational ? 2 : 1), vEach = Math.Max(6, surface.VDegree + 2) * (surface.IsVRational ? 2 : 1);
        Ripple worst = new(0, 0, Point3D.Origin, -1, -1, 0);
        for (int a = 0; a + 1 < u.Length; a++)
            for (int b = 0; b + 1 < v.Length; b++)
            {
                Cancellation.ThrowIfRequested(token);
                Point3D p00 = sheet.Evaluate(u[a], v[b]), p10 = sheet.Evaluate(u[a + 1], v[b]),
                        p01 = sheet.Evaluate(u[a], v[b + 1]), p11 = sheet.Evaluate(u[a + 1], v[b + 1]);
                double diagonal = Math.Max(p00.DistanceTo(p11), p10.DistanceTo(p01));
                if (!(diagonal > 0))
                    continue;
                // The points of the cell's sides at a u and at a v, kept: the grid's rows and columns share them, and so do
                // the refinements, which hold one parameter while they move the other
                var acrossAt = new Dictionary<double, (Vector3D, Vector3D)>();
                var alongAt = new Dictionary<double, (Vector3D, Vector3D)>();
                double Bulge(double uu, double vv)
                {
                    double s = (uu - u[a]) / (u[a + 1] - u[a]), t = (vv - v[b]) / (v[b + 1] - v[b]);
                    if (!acrossAt.TryGetValue(uu, out var across))
                        acrossAt[uu] = across = (V(sheet.Evaluate(uu, v[b])), V(sheet.Evaluate(uu, v[b + 1])));
                    if (!alongAt.TryGetValue(vv, out var along))
                        alongAt[vv] = along = (V(sheet.Evaluate(u[a], vv)), V(sheet.Evaluate(u[a + 1], vv)));
                    Vector3D c = (1 - t) * across.Item1 + t * across.Item2
                               + (1 - s) * along.Item1 + s * along.Item2
                               - ((1 - s) * (1 - t) * V(p00) + s * (1 - t) * V(p10) + (1 - s) * t * V(p01) + s * t * V(p11));
                    return (V(sheet.Evaluate(uu, vv)) - c).Magnitude;
                }
                double scale = 4 * CellScale(surface, p00, p10, p01, p11) / diagonal;
                var us = DenseMeasure.Sites(u[a], u[a + 1], uKnots, uEach);
                var vs = DenseMeasure.Sites(v[b], v[b + 1], vKnots, vEach);
                var (ratio, uu, vv) = DenseMeasure.LargestAt((x, y) => Bulge(x, y) / diagonal, us, vs, Figure.RoundingAllowance(0, scale));
                if (ratio > worst.Ratio)
                    worst = new Ripple(ratio, ratio * diagonal, sheet.Evaluate(uu, vv), sectionAt[b], railAt[a], scale);
            }
        return worst;

        static Vector3D V(Point3D p) => new(p.X, p.Y, p.Z);
    }

    // The magnitude a cell's points round with: its corners', or the surface's poles' where larger (a cell's own poles
    // aren't picked out; the whole surface's is the safe side)
    private static double CellScale(BSplineSurface surface, params Point3D[] corners)
    {
        static double Of(Point3D p) => Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z)));
        double most = corners.Max(Of);
        var poles = surface.ControlPoints;
        for (int i = 0; i < poles.RowCount; i++)
            for (int j = 0; j < poles.ColumnCount; j++)
                most = Math.Max(most, Of(poles[i, j]));
        return most;
    }

    /// <summary>
    /// The surface's normal on a grid of 8 x 8 a cell: refused where it vanishes inside the surface (a pinch; only on the
    /// surface's own boundary may it vanish, at a pole, where a whole side collapses to a point), or turns more than 90°
    /// between neighbors, a sample whose normal vanished passed over to the next (decision 3534).
    /// </summary>
    private static void CheckFolds(BSplineSurface surface, Measured measure) =>
        CheckFolds(surface, measure.U, measure.RailAtU, measure.V, measure.SectionAtV);

    /// <summary>The fold check on a surface whose rails lie at <paramref name="us"/> and sections at
    /// <paramref name="vs"/> (given indexes in <paramref name="railAtU"/> and <paramref name="sectionAtV"/>, -1 unknown).</summary>
    internal static void CheckFolds(BSplineSurface surface, double[] us, int[] railAtU, double[] vs, int[] sectionAtV)
    {
        var (ub, vb) = surface.Bounds;
        var sheet = new NetworkSheet(surface);
        var (u, railAt) = Lines(us, railAtU, ub);
        var (v, sectionAt) = Lines(vs, sectionAtV, vb);
        // The cell's curves are named only where every curve found an iso of its own: on a folded surface a curve's
        // nearest iso can be another's, and then naming them would mislabel them
        bool named = !sectionAtV.Contains(-1) && !railAtU.Contains(-1);
        int nu = (u.Length - 1) * FoldGridPerCell, nv = (v.Length - 1) * FoldGridPerCell;
        var normals = new Vector3D?[nu + 1, nv + 1];
        double Param(double[] lines, int k)
        {
            int cell = Math.Min(k / FoldGridPerCell, lines.Length - 2);
            return lines[cell] + (lines[cell + 1] - lines[cell]) * (k - cell * FoldGridPerCell) / FoldGridPerCell;
        }
        void Fold(double uu, double vv, string how)
        {
            var at = surface.Evaluate(uu, vv);
            int a = Math.Max(0, Math.Min(Array.FindLastIndex(u, x => x <= uu), u.Length - 2));
            int b = Math.Max(0, Math.Min(Array.FindLastIndex(v, x => x <= vv), v.Length - 2));
            string between = named
                ? string.Create(CultureInfo.InvariantCulture, $", between sections {Said(sectionAt[b])} and {Said(sectionAt[b + 1])} and rails {Said(railAt[a])} and {Said(railAt[a + 1])}")
                : "";
            var error = Diagnostic.Error(ModelingDiagnostics.NetworkFolds, string.Create(CultureInfo.InvariantCulture,
                $"The network surface {how} near {Formatting.Point(at)}{between}: its curves cross over each other there, or run back. Reorder or respace them."));
            if (named)
                error = error.WithValue("section", sectionAt[b]).WithValue("rail", railAt[a]);
            throw Failures.Failed([Located(error, at)]);
        }
        for (int i = 0; i <= nu; i++)
            for (int j = 0; j <= nv; j++)
            {
                double uu = Param(u, i), vv = Param(v, j);
                if (NormalAt(sheet, uu, vv) is { } n)
                {
                    normals[i, j] = n;
                    continue;
                }
                // Only on the boundary: a pole, a whole side of the surface collapsing to a point, where the normal is
                // undefined by nature. Inside, a vanishing normal is a pinch, whichever derivative vanished
                bool boundary = i == 0 || j == 0 || i == nu || j == nv;
                if (!boundary)
                    Fold(uu, vv, "pinches (its normal vanishes)");
            }
        // Each sample against the next with a normal along its row and its column
        for (int i = 0; i <= nu; i++)
            for (int j = 0; j <= nv; j++)
            {
                if (normals[i, j] is not { } n)
                    continue;
                for (int k = i + 1; k <= nu; k++)
                    if (normals[k, j] is { } a)
                    {
                        if (n.Dot(a) < 0)
                            Turned(Param(u, i), Param(v, j), Param(u, k), Param(v, j), n);
                        break;
                    }
                for (int k = j + 1; k <= nv; k++)
                    if (normals[i, k] is { } b)
                    {
                        if (n.Dot(b) < 0)
                            Turned(Param(u, i), Param(v, j), Param(u, i), Param(v, k), n);
                        break;
                    }
            }

        // The normal turns over between (u0, v0) and (u1, v1): halved to where it does, and refused there
        void Turned(double u0, double v0, double u1, double v1, Vector3D n0)
        {
            for (int k = 0; k < 40; k++)
            {
                double um = 0.5 * (u0 + u1), vm = 0.5 * (v0 + v1);
                if (NormalAt(sheet, um, vm) is not { } m)
                {
                    (u0, v0, u1, v1) = (um, vm, um, vm);
                    break;
                }
                if (m.Dot(n0) >= 0)
                    (u0, v0) = (um, vm);
                else
                    (u1, v1) = (um, vm);
            }
            Fold(0.5 * (u0 + u1), 0.5 * (v0 + v1), "folds back on itself");
        }

        static string Said(int given) => given < 0 ? "(the surface's edge)" : (given + 1).ToString(CultureInfo.InvariantCulture);
    }

    /// <summary>
    /// The kernel's proof over the whole surface (decisions 3624, 3539): refused <c>network-folds</c> where it folds or
    /// crosses itself (at the point the proof confirmed), <c>network-not-proved</c> where it couldn't be proved either way;
    /// a proof stopped by a cancel (or a time limit, decision 3694) throws as a cancellation.
    /// </summary>
    internal static void ProveUnfolded(BSplineSurface surface, Shape[] shapes, CancellationToken token)
    {
        Cancellation.ThrowIfRequested(token);
        ProveUnfolded(Surfaces.Folds(surface, surface.Bounds, token), shapes, token);
    }

    /// <summary>The proof given, as <see cref="ProveUnfolded(BSplineSurface, Shape[], CancellationToken)"/>.</summary>
    internal static void ProveUnfolded(Result<SurfaceFoldProof> proved, Shape[] shapes, CancellationToken token)
    {
        // Stopped by the caller's cancel or time limit: a cancellation, never a refusal (decision 3694)
        Cancellation.ThrowIfRequested(token);
        if (!proved.TryGetValue(out var proof))
            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.NetworkNotProved, "The network surface couldn't be proved free of folds and crossings: the proof failed.").WithShapes(shapes), .. proved.Diagnostics]);
        foreach (var warning in proved.Diagnostics.Where(d => !d.IsError))
            WarningLog.Raise(warning);
        switch (proof.Outcome)
        {
            case SurfaceFoldOutcome.Proved:
                return;
            case SurfaceFoldOutcome.Folds or SurfaceFoldOutcome.CrossesItself:
            {
                string what = proof.Outcome == SurfaceFoldOutcome.Folds ? "folds (its normal vanishes and turns back)" : "passes through itself";
                var error = Diagnostic.Error(ModelingDiagnostics.NetworkFolds, string.Create(CultureInfo.InvariantCulture,
                    $"The network surface {what}{(proof.At is { } p ? " at " + Formatting.Point(p) : "")}: between its curves it comes round onto itself (the kernel's proof: {proof.Reason}). Respace or reshape the curves so the surface between them stays apart."));
                throw Failures.Failed([(proof.At is { } at ? Located(error, at) : error).WithShapes(shapes)]);
            }
            default:
            {
                var error = Diagnostic.Error(ModelingDiagnostics.NetworkNotProved, string.Create(CultureInfo.InvariantCulture,
                    $"The network surface couldn't be proved free of folds and crossings{(proof.At is { } p ? " near " + Formatting.Point(p) : "")}: {proof.Reason}. It may be sound, but it isn't built unproved. Respace or reshape the curves there, or add curves."));
                throw Failures.Failed([(proof.At is { } at ? Located(error, at) : error).WithShapes(shapes)]);
            }
        }
    }

    // The surface's unit normal at (u, v), or null where its derivatives vanish or are parallel
    private static Vector3D? NormalAt(NetworkSheet surface, double u, double v)
    {
        var (_, du, dv) = surface.First(u, v);
        var n = du.Cross(dv);
        double scale = du.Magnitude * dv.Magnitude;
        return scale > 1e-300 && n.Magnitude > 1e-9 * scale ? n.Normalized() : null;
    }

    private static ModelingException Refusal(DiagnosticCode code, string message, (string Name, double Value)[] values, params ReadOnlySpan<Shape> shapes)
    {
        var error = Diagnostic.Error(code, message);
        foreach (var (name, value) in values)
            if (double.IsFinite(value))
                error = error.WithValue(name, value);
        if (!shapes.IsEmpty)
            error = error.WithShapes(shapes);
        return Failures.Failed([error]);
    }
}
