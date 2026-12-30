using System.Globalization;
using Kerf.Construction;
using Kerf.Healing;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// What <see cref="Operations.Enclose(IEnumerable{IShape}, EncloseOptions?)"/>, <see cref="Operations.Sew"/> and
/// <see cref="Operations.Openings"/> share: faces sewn within a tolerance, every gap the sewing closed past the faces' own
/// tolerances measured, and the free edges grouped into openings (decisions 3611 to 3615).
/// </summary>
internal static class Sewing
{
    /// <summary>
    /// The faces sewn: the sewn shape, the kernel's history, each edge's faces (a seam's face twice), and the free edges (on
    /// one face only, degenerate edges left out), in the sewn shape's order.
    /// </summary>
    internal sealed record Sewn(Shape Shape, ShapeHistory History, Dictionary<Shape, List<Face>> FacesOf, List<Shape> Free);

    /// <summary>
    /// <paramref name="faces"/> sewn within <paramref name="tolerance"/> (the kernel's <c>HealingOperations.Sew</c>), the
    /// gaps closed past the faces' own tolerances raised as one warning (<see cref="ModelingDiagnostics.SewToleranceRaised"/>),
    /// and a sewn edge lying further from its own faces than its tolerance says given a tolerance that covers it (the kernel's
    /// <c>HealingOperations.RaiseTolerances</c>, decision 3712), the history running from the faces given to what is returned.
    /// </summary>
    /// <param name="faces">The faces to sew.</param>
    /// <param name="tolerance">The sewing tolerance.</param>
    /// <param name="checkResult">Whether the kernel checks what it sewed.</param>
    /// <param name="what">The operation, in words, for a failure.</param>
    /// <param name="make">What the caller makes of the faces sewn, or its refusal of them.</param>
    /// <remarks>
    /// Where an edge is refused as too far from its own faces, though the edges sewn into it aren't that far apart, the
    /// faces are sewn once more with such edges fitted closer (kernel decision 95351), and judged by the same checks, the
    /// caller's included: refused again, by whichever, the first refusal stands. Faces accepted at the first try are never
    /// sewn again.
    /// </remarks>
    internal static T Sew<T>(List<Face> faces, double tolerance, bool checkResult, string what, Func<Sewn, T> make)
    {
        var first = Kernel(refit: false);
        if (!first.TryGetValue(out var sewing))
            Failures.Get(first, () => what);
        var result = Indexed(sewing!.Shape, sewing.History);
        (Diagnostic? Warning, List<(Edge Edge, double Tolerance)> Raises) gaps;
        try
        {
            gaps = GapsClosed(faces, result, tolerance);
        }
        catch (ModelingException refused)
        {
            if (WithinReach(refused, tolerance) && TryCloser(refused, out var made))
                return made;
            Failures.RaiseWarnings(first.Diagnostics);
            throw;
        }
        Failures.RaiseWarnings(first.Diagnostics);
        return make(Stated(result, gaps, what));

        Result<ShapeWithHistory<Shape>> Kernel(bool refit, List<Face>? some = null) =>
            HealingOperations.Sew((some ?? faces).Select(f => (Shape)f), new SewOptions { Tolerance = tolerance, CheckResult = checkResult, RefitEdges = refit });

        // The second try. A cancel is no refusal, and is thrown
        bool TryCloser(ModelingException refused, [System.Diagnostics.CodeAnalysis.MaybeNullWhen(false)] out T made)
        {
            made = default;
            // What the second try warns of, the caller's checks included, is said only once it is kept: refused, it is as if never made
            using var trial = WarningLog.Trying();
            try
            {
                // The faces along the refused edge alone first, as most that can't be mended are found out there, without
                // the cost of fitting every other edge
                var along = refused.Diagnostics.SelectMany(d => d.Shapes).ToList();
                var beside = faces.Where(f => (result.History.Modified(f) is { Count: > 0 } now ? now : [(Shape)f]).Any(n => along.Any(a => a.IsSame(n)))).ToList();
                if (beside.Count > 1 && beside.Count < faces.Count && Kernel(refit: true, beside).TryGetValue(out var pair))
                    GapsClosed(beside, Indexed(pair.Shape, pair.History), tolerance);
                var second = Kernel(refit: true);
                if (!second.TryKeep(out var again))
                    return false;
                var closer = Indexed(again.Shape, again.History);
                var (warning, raises) = GapsClosed(faces, closer, tolerance);
                made = make(Stated(closer, (Loosened(faces, closer, tolerance, warning), raises), what));
                // The general checks that every result has as its step ends would refuse it in their own words, too late for the
                // first refusal to stand
                if (made is ModelShape { Shape: var shape }
                    && ResultChecks.CheckResult(shape, [.. faces.Select(f => (Shape)f)], cancellationToken: Cancellation.Current).Any(c => c.Diagnostic is { IsError: true }))
                    return false;
                // What was refused before isn't built now with faces that go through one another where none of those checks looks: it is
                // built only where they are proved not to, and no face to fold or go through itself (kernel decision 95356)
                Shape? whole = made switch { ModelShape model => model.Shape, Shell shell => shell, _ => null };
                if (whole is { } all && !(FacesApart.AreProved(all, tolerance, out _, out _) && FacesApart.AreUnfolded(all, tolerance)))
                    return false;
            }
            catch (ModelingException)
            {
                return false;
            }
            trial.Stands();
            return true;
        }
    }

    // Whether the edges sewn into a refused edge lie close enough together for some fit of it to pass: else a second try can't help
    private static bool WithinReach(ModelingException refused, double tolerance) =>
        refused.Diagnostics.Any(d => d.Code == ModelingDiagnostics.SewInconsistent && d.TryGetValue("gap", out double gap) && Margin * gap <= tolerance);

    // The sewn shape with its raised edges stated and the gaps' warning raised
    private static Sewn Stated(Sewn result, (Diagnostic? Warning, List<(Edge Edge, double Tolerance)> Raises) gaps, string what)
    {
        var (warning, raises) = gaps;
        if (raises.Count > 0)
        {
            // Raised in a new shape sharing what didn't change (the sewn shape is the kernel's, but frozen as any); its history
            // after the sewing's, so a face or edge given still finds what it became
            var raised = Failures.Get(HealingOperations.RaiseTolerances(result.Shape, raises.Select(r => ((Shape)r.Edge, r.Tolerance))), () => what);
            var report = raised.Shape.Validate();
            if (!report.IsValid)
                throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.SewInconsistent, string.Create(CultureInfo.InvariantCulture,
                        $"The sewn shape, with {raises.Count} edge tolerance{(raises.Count == 1 ? "" : "s")} raised to cover how far the edges lie from their faces, isn't valid; the kernel's check follows."))
                    .WithShapes([raised.Shape]), report.ToDiagnostic("The sewn shape")]);
            result = Indexed(raised.Shape, result.History.Then(raised.History));
            warning = warning!.WithShapes([.. warning!.Shapes.Select(e => raised.History.Modified(e) is [var now] ? now : e)]);
        }
        if (warning is not null)
            WarningLog.Raise(warning);
        return result;
    }

    // The second try's warning, said also of corners it leaves looser than the tolerance asked and than the given faces' own
    // there (kernel decision 95355): the closer fit leaves each at the reach the first fit gave it. Null where there is nothing to say
    private static Diagnostic? Loosened(List<Face> faces, Sewn sewn, double tolerance, Diagnostic? warning)
    {
        var loose = sewn.Shape.SubShapes<Vertex>().Where(v => v.Tolerance > tolerance).ToList();
        if (loose.Count > 0)
        {
            var given = faces.SelectMany(f => f.SubShapes<Vertex>()).Select(v => (v.Point, v.Tolerance)).ToList();
            loose.RemoveAll(v => given.Any(g => g.Tolerance > tolerance && g.Tolerance + tolerance >= v.Tolerance && g.Point.DistanceTo(v.Point) <= v.Tolerance));
        }
        if (loose.Count == 0)
            return warning;
        var loosest = loose.MaxBy(v => v.Tolerance);
        var at = loosest.Point;
        string text = string.Create(CultureInfo.InvariantCulture,
            $"{loose.Count} corner{(loose.Count == 1 ? " has a tolerance" : "s have tolerances")} of up to {loosest.Tolerance:G3} mm (at {Formatting.Point(at)}), past the sewing tolerance of {tolerance:G3} mm asked: the faces were sewn a second time, with edges fitted closer, and the corners keep the reach of the first fit. A raised tolerance is a wider fuzz: later Booleans and checks treat anything within it of those corners as touching them, and features smaller than about ten times it near them may be lost.");
        // Where a gap was closed or an edge raised, the warning's place and shapes stay those
        warning = warning is null
            ? Diagnostic.Warning(ModelingDiagnostics.SewToleranceRaised, $"The sewing closed no gap past the faces' own tolerances. {text}")
                .WithValue("gap", 0).WithValue("tolerance", 0).WithValue("count", 0).WithValue("capped", 0)
                .WithValue("raised", 0).WithValue("along", 0).WithValue("past-asked", 0).WithValue("distance", 0).WithValue("raised-tolerance", 0)
                .WithValue("x", at.X).WithValue("y", at.Y).WithValue("z", at.Z)
                .WithShapes([.. sewn.FacesOf.Keys.Where(e => ((Edge)e).SubShapes<Vertex>().Any(v => loose.Any(l => l.IsSame(v))))])
            : warning with { Message = $"{warning.Message} {text}" };
        return warning.WithValue("corner-tolerance", loosest.Tolerance).WithValue("asked", tolerance);
    }

    // The sewn shape with each edge's faces (a seam's face twice) and its free edges (on one face, degenerate edges left out)
    private static Sewn Indexed(Shape sewn, ShapeHistory history)
    {
        var facesOf = new Dictionary<Shape, List<Face>>(ShapeComparer.Same);
        var order = new List<Shape>();
        foreach (var face in sewn.SubShapes<Face>())
            foreach (var edge in face.SubShapes<Edge>())
            {
                if (edge.IsDegenerate)
                    continue;
                if (!facesOf.TryGetValue(edge, out var list))
                {
                    facesOf[edge] = list = [];
                    order.Add(edge);
                }
                list.Add(face);
            }
        return new Sewn(sewn, history, facesOf, [.. order.Where(e => facesOf[e].Count == 1)]);
    }

    /// <summary>
    /// The sewing tolerance: <paramref name="given"/>, or by default the sewing rule's (decisions 3714, 3700:
    /// <see cref="ModelingTolerances.Sewing"/>): the larger of 1e-6 mm, 1e-9 times the diagonal of the faces' box and the
    /// numeric floor, so faces up to 1 m (1e3 mm) across keep 1e-6 mm, and a larger model sews within 1e-9 of its size
    /// (1e-5 mm at 10 m); the sewing's raise (decision 3713) keeps the tolerance stated honest. A default is stated in the
    /// info <see cref="ModelingDiagnostics.ToleranceApplied"/> where <paramref name="state"/> (the public sewing operations,
    /// which have no report), and warned of past the threshold.
    /// </summary>
    internal static double Tolerance(double? given, List<Face> faces, bool state)
    {
        if (given is double g)
            return g;
        double x0 = double.PositiveInfinity, y0 = x0, z0 = x0, x1 = double.NegativeInfinity, y1 = x1, z1 = x1;
        foreach (var face in faces)
            if (face.Bounds().TryGetValue(out var b))
            {
                (x0, y0, z0) = (Math.Min(x0, b.Minimum.X), Math.Min(y0, b.Minimum.Y), Math.Min(z0, b.Minimum.Z));
                (x1, y1, z1) = (Math.Max(x1, b.Maximum.X), Math.Max(y1, b.Maximum.Y), Math.Max(z1, b.Maximum.Z));
            }
        double diagonal = Math.Sqrt((x1 - x0) * (x1 - x0) + (y1 - y0) * (y1 - y0) + (z1 - z0) * (z1 - z0));
        double extent = double.IsFinite(diagonal) ? new[] { x0, y0, z0, x1, y1, z1 }.Max(Math.Abs) : 0;
        return ToleranceSizes.Applied(null, ModelingTolerances.Current.Sewing, "sewing", double.IsFinite(diagonal) ? diagonal : 0, double.PositiveInfinity, extent, state).Value;
    }

    /// <summary>
    /// The indexes of the faces given that the sewing left out of what it made: a face given twice, or lying on another
    /// (decision 3611). The kernel's sewing drops such a face without a word.
    /// </summary>
    internal static List<int> Dropped(Sewn sewn, List<Face> given)
    {
        var present = new HashSet<Shape>(sewn.Shape.SubShapes<Face>().Select(f => (Shape)f), ShapeComparer.Same);
        // A face whose every image in the result is already an earlier face's was merged into it: a copy
        var claimed = new HashSet<Shape>(ShapeComparer.Same);
        var dropped = new List<int>();
        for (int i = 0; i < given.Count; i++)
        {
            var images = sewn.History.Modified(given[i]);
            var kept = (images.Count > 0 ? images : new[] { (Shape)given[i] }).Where(present.Contains).ToList();
            if (kept.Count == 0 || kept.All(claimed.Contains))
                dropped.Add(i);
            else
                claimed.UnionWith(kept);
        }
        return dropped;
    }

    // ---- Gaps closed ----

    /// <summary>
    /// The edges the sewing made of two or more given edges further apart than their own tolerances allow (decisions 3612,
    /// 3617): one warning, the sewn edges its shapes, with the largest gap, where, and the tolerance it was over; or null.
    /// With it, the raises: each such edge lying further from its own faces than its tolerance says (decision 3619's
    /// measure), with the tolerance that states it (decision 3713).
    /// </summary>
    /// <remarks>
    /// Two edges each within its tolerance of the same curve may be the sum of their tolerances apart, so that sum (of the
    /// two largest, where more were sewn into one) is what the faces allow. Every sewn edge made of two or more given edges
    /// is measured, each source from every other and the sewn edge from each source (<see cref="SewingGaps.Largest(Edge, Func{Point3D, double})"/>):
    /// the sewn edge's tolerance is no bound, as the sewing may leave a feature of one source (a bump between the sewn
    /// edge's points) further off than it.
    /// </remarks>
    private static (Diagnostic? Warning, List<(Edge Edge, double Tolerance)> Raises) GapsClosed(List<Face> faces, Sewn sewn, double tolerance)
    {
        var sources = new Dictionary<Shape, List<Edge>>(ShapeComparer.Same);
        var seen = new HashSet<Shape>(ShapeComparer.Same);
        // Each given edge's given face, and each face of the result's given faces (decision 3635: the allowance is per face)
        var faceOfGiven = new Dictionary<Shape, Face>(ShapeComparer.Same);
        var givenOfFace = new Dictionary<Shape, List<Face>>(ShapeComparer.Same);
        foreach (var face in faces)
        {
            var faceImages = sewn.History.Modified(face);
            foreach (var image in faceImages.Count > 0 ? faceImages : new[] { (Shape)face })
            {
                if (!givenOfFace.TryGetValue(image, out var givenList))
                    givenOfFace[image] = givenList = [];
                givenList.Add(face);
            }
        }
        foreach (var face in faces)
            foreach (var edge in face.SubShapes<Edge>())
            {
                faceOfGiven.TryAdd(edge, face);
                if (edge.IsDegenerate || !seen.Add(edge))
                    continue;
                var images = sewn.History.Modified(edge);
                IEnumerable<Shape> into = images.Count > 0 ? images : sewn.FacesOf.ContainsKey(edge) ? new[] { (Shape)edge } : [];
                foreach (var image in into)
                {
                    if (!sewn.FacesOf.ContainsKey(image))
                        continue;
                    if (!sources.TryGetValue(image, out var list))
                        sources[image] = list = [];
                    if (!list.Any(e => e.IsSame(edge)))
                        list.Add(edge);
                }
            }
        var over = new List<Shape>();
        var gaps = new Dictionary<Shape, double>(ShapeComparer.Same);
        double largest = 0, allowedThere = 0;
        bool capped = false;
        Point3D at = default;
        var measured = new List<Shape>();
        foreach (var (image, list) in sources)
        {
            if (list.Count < 2)
                continue;
            var sewnEdge = (Edge)image;
            var tolerances = list.Select(e => e.Tolerance).OrderDescending().ToList();
            double allowed = tolerances[0] + tolerances[1];
            var (gap, where, cut) = Gap(sewnEdge, list);
            capped |= cut;
            gaps[image] = gap;
            measured.Add(image);
            if (gap <= allowed)
                continue;
            over.Add(image);
            if (gap > largest)
                (largest, at, allowedThere) = (gap, where, allowed);
        }
        // Every sewn edge made of two or more given edges is checked against its own faces (decisions 3619, 3713, review 1
        // of TRA): the kernel's sewing may give it a tolerance below how far it lies from them, even where the gap it closed
        // was within the given edges' own tolerances (sources of 0.06 sewn into an edge stating 0.0239, lying 0.0597 off).
        // What is measured is what the kernel's tolerance means: the 3D curve against the face's surface through the edge's
        // curve on that face at the same parameter, sampled at the knots of both. Within the edge's tolerance (or near a
        // vertex, the vertex's), nothing is done; past it, the edge is raised to 1.1 times its largest deviation, and refused
        // where that is past the tolerance asked, or where the measure was capped (a least value can't be raised on)
        var raises = new List<(Edge Edge, double Tolerance)>();
        double farthest = 0;
        int raisedWithin = 0, alongCount = 0;
        double alongApart = 0;
        foreach (var e in measured)
        {
            var edge = (Edge)e;
            var own = sewn.FacesOf[e];
            var vertices = edge.SubShapes<Vertex>().Select(v => (v.Point, v.Tolerance)).ToList();
            // Measured against the tolerance the given edges had, not the one the sewn edge states: the kernel's
            // SameParameter now states a sewn edge's distance itself (kernel decision 3633), so an edge lying past the
            // given tolerances states it already, and only the tolerance asked can accept or refuse it (decision 3635)
            // Per face: the given edges sewn into this one that lay on that face's given face (an edge given 0.06 on one
            // side and 2e-7 on the other lies within 0.06 of the first face only); the largest of all where none is found
            double allGiven = sources[e].Max(s => s.Tolerance);
            var givenOn = own.Select(f => givenOfFace.TryGetValue(f, out var gs)
                ? sources[e].Where(s => faceOfGiven.TryGetValue(s, out var gf) && gs.Any(g => g.IsSame(gf))).Select(s => s.Tolerance).DefaultIfEmpty(allGiven).Max()
                : allGiven).ToList();
            double given = givenOn.Min();
            double Near(Point3D p) => vertices.Where(v => v.Point.DistanceTo(p) <= v.Tolerance).Select(v => v.Tolerance).DefaultIfEmpty(0).Max();
            double Allowed(Point3D p) => Math.Max(Near(p), given);
            // A seam's face is listed twice: its second use is measured with the edge reversed, which reads the face's
            // other curve on it (review 2 of TRA: both uses read the same curve before)
            var used = new HashSet<Shape>(ShapeComparer.Same);
            var deviations = own.Select(f => SameParameter(used.Add(f) ? edge : edge.Reversed(), f)).ToList();
            var knots = deviations.SelectMany(d => d.Knots).Take(200_000).ToList();
            double Deviation(double t, Point3D p) => deviations.Max(d => d.Deviation(t, p));
            double Past(double t, Point3D p)
            {
                double near = Near(p), worst = double.NegativeInfinity;
                for (int i = 0; i < deviations.Count; i++)
                    worst = Math.Max(worst, deviations[i].Deviation(t, p) - Math.Max(near, givenOn[i]));
                return worst;
            }
            var (past, where, cut) = SewingGaps.Largest(edge, Past, knots);
            capped |= cut;
            if (!(past > 0))
                continue;
            // Off its faces past its tolerance: how far it lies anywhere along it, ends included, is what it must state
            var (distance, at2, cut2) = SewingGaps.Largest(edge, Deviation, knots);
            double raise = Margin * distance;
            // Past the tolerance asked, the deviation may be along the edge only: the sewing's curve on a face can trace the
            // 3D curve at another pace (a circle sewn to a rational network tube: the two 1e-14 apart as curves, 7.1e-6 at
            // the same parameter; decision 3632). That moves nothing from the faces given, so the edge is raised to state it
            // and not refused. Refused where the face's boundary and the 3D curve, as sets, are further apart than the
            // tolerance asked (a boundary off sideways, as on the 10 000-times torus patch)
            bool along = false;
            if (!cut2 && !(raise <= tolerance) && deviations.All(d => d.Boundary is not null) && edge.TryGetCurve(out var c3, out var r3) && c3 is not null)
            {
                // The face's boundary and the 3D curve compared as sets, both ways (review of SNT): each point of either
                // to the nearest point of the other near the same parameter
                double w = (r3.Maximum - r3.Minimum) / 1000;
                double Nearest(Func<double, Point3D> curve, double t, Point3D p)
                {
                    double lo = Math.Max(r3.Minimum, t - w), hi = Math.Min(r3.Maximum, t + w);
                    return GoldenMinimum(s => curve(s).DistanceTo(p), lo, hi);
                }
                double SetDistance(double t, Point3D p) => deviations.Max(d =>
                    Math.Max(Nearest(d.Boundary!, t, p), Nearest(c3.Evaluate, t, d.Boundary!(t))));
                var (apart, _, cut3) = SewingGaps.Largest(edge, SetDistance, knots);
                along = !cut3 && Margin * apart <= tolerance;
                alongApart = Math.Max(alongApart, along ? apart : 0);
            }
            if (along)
                alongCount++;
            else if (cut2 || !(raise <= tolerance))
            {
                double off = cut2 ? Math.Max(distance, past + Allowed(where)) : distance;
                var point = cut2 ? where : at2;
                throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.SewInconsistent, string.Create(CultureInfo.InvariantCulture,
                        $"The sewing made an edge {(cut2 ? "at least " : "")}{off:G3} mm from its own faces (at {Formatting.Point(point)}), past the {given:G3} the edges sewn into it had on its tightest face, {(cut2 ? "and it has too many spans to measure in full, so no tolerance known to cover it can be given" : $"and {Margin} times that is past the sewing tolerance of {tolerance:G3} mm asked, so its tolerance isn't raised to cover it")}: the result would understate its tolerance, so it isn't returned. It closed a gap of {gaps[e]:G3} there; give a smaller sewing tolerance to leave it open, or make the faces meet."))
                    .WithValue("distance", off).WithValue("tolerance", given).WithValue("gap", gaps[e]).WithValue("capped", cut2 ? 1 : 0)
                    .WithValue("x", point.X).WithValue("y", point.Y).WithValue("z", point.Z).WithShapes([e, .. own.Select(f => (Shape)f)])]);
            }
            raises.Add((edge, raise));
            if (!over.Any(o => o.IsSame(e)))
                raisedWithin++;
            farthest = Math.Max(farthest, distance);
        }
        if (over.Count == 0 && raises.Count == 0)
            return (null, raises);
        string raisedText = raises.Count == 0 ? "" : string.Create(CultureInfo.InvariantCulture,
            $" {raises.Count} sewn edge{(raises.Count == 1 ? "" : "s")} lay further from {(raises.Count == 1 ? "its" : "their")} own faces than the tolerances of the edges sewn into {(raises.Count == 1 ? "it" : "them")}, up to {farthest:G3} mm{(raisedWithin > 0 ? $" ({raisedWithin} of them sewn within the given edges' own tolerances)" : "")}{(alongCount > 0 ? $" ({alongCount} of them lying along their 3D curves within the tolerance asked, {alongApart:G3} mm at most, their curves on a face tracing the same curves at another pace)" : "")}: raised to state it ({Margin} times the distance, up to {raises.Max(r => r.Tolerance):G3} mm{(raises.Max(r => r.Tolerance) > tolerance ? $", past the {tolerance:G3} mm asked, {raises.Max(r => r.Tolerance) / tolerance:G3} times it" : "")}). A raised tolerance is a wider fuzz: later Booleans and checks treat anything within it of those edges as touching them, and features smaller than about ten times it near those edges may be lost.");
        string closedText = over.Count == 0
            ? "The sewing closed no gap past the faces' own tolerances."
            : string.Create(CultureInfo.InvariantCulture,
                $"The sewing closed gaps past the faces' own tolerances: {over.Count} edge{(over.Count == 1 ? " was" : "s were")} sewn across a gap of {(capped ? "at least" : "up to")} {largest:G3} mm (at {Formatting.Point(at)}), where the edges' own tolerances allow {allowedThere:G3}, so the result departs from the faces given by {(capped ? "at least" : "up to")} that, within the sewing tolerance of {tolerance:G3} mm asked.");
        var shown = over.Count > 0 ? over : [.. raises.Select(r => (Shape)r.Edge)];
        var place = over.Count > 0 ? at : raises.Select(r => r.Edge.Center()).First();
        return (Diagnostic.Warning(ModelingDiagnostics.SewToleranceRaised, string.Create(CultureInfo.InvariantCulture,
                $"{closedText}{raisedText} {(capped ? "An edge had too many spans to sample each fully, so the figure is a least value, and the sewn edges were measured against their faces only at the points sampled." : "Each sewn edge lies within its own tolerance of its faces (checked).")} Give a smaller sewing tolerance to leave such gaps open."))
            .WithValue("gap", largest).WithValue("tolerance", allowedThere).WithValue("count", over.Count).WithValue("capped", capped ? 1 : 0)
            .WithValue("raised", raises.Count).WithValue("along", alongCount).WithValue("past-asked", raises.Count == 0 ? 0 : raises.Max(r => r.Tolerance) / tolerance).WithValue("distance", farthest).WithValue("raised-tolerance", raises.Count == 0 ? 0 : raises.Max(r => r.Tolerance))
            .WithValue("x", place.X).WithValue("y", place.Y).WithValue("z", place.Z).WithShapes(shown), raises);
    }

    // How far an edge lies from a face, as the kernel's tolerance means it: its 3D curve against the face's surface through
    // its curve on the face at the same parameter (mapped linearly where the ranges differ), with that curve's knots as
    // parameters of the edge to sample at (decision 3713). Without a curve on the face, the surface's distance
    private static (Func<double, Point3D, double> Deviation, List<double> Knots, Func<double, Point3D>? Boundary) SameParameter(Edge edge, Face face)
    {
        if (edge.TryGetCurve(out var curve, out var range) && curve is not null && range.Maximum > range.Minimum
            && edge.CurveOnFace(face).TryGetValue(out var onFace) && onFace is { } on && face.ToSurface().TryGetValue(out var surface))
        {
            var (c2, r2) = on;
            double scale = (r2.Maximum - r2.Minimum) / (range.Maximum - range.Minimum);
            var knots = new List<double>();
            var basis = c2;
            while (basis is TrimmedCurve2D trimmed)
                basis = trimmed.BasisCurve;
            if (basis is BSplineCurve2D spline && scale != 0)
            {
                var inside = spline.Knots.Where(k => k > Math.Min(r2.Minimum, r2.Maximum) && k < Math.Max(r2.Minimum, r2.Maximum))
                    .Append(r2.Minimum).Append(r2.Maximum).Distinct().Order().ToList();
                for (int k = 0; k + 1 < inside.Count; k++)
                    for (int j = 0; j < 5; j++)
                        knots.Add(range.Minimum + (inside[k] + (inside[k + 1] - inside[k]) * j / 5 - r2.Minimum) / scale);
            }
            Point3D Boundary(double t)
            {
                var uv = c2.Evaluate(r2.Minimum + (t - range.Minimum) * scale);
                return surface.Evaluate(uv.X, uv.Y);
            }
            return ((t, p) => p.DistanceTo(Boundary(t)), knots, Boundary);
        }
        var d = SurfaceDistance(face);
        return ((_, p) => d(p), [], null);
    }

    // The least of f over [lo, hi] by golden section (a local least where f isn't unimodal there: never less than the
    // true least, so a distance from it never understates), the ends included
    private static double GoldenMinimum(Func<double, double> f, double lo, double hi)
    {
        const double g = 0.6180339887498949;
        double best = Math.Min(f(lo), f(hi));
        double x1 = hi - g * (hi - lo), x2 = lo + g * (hi - lo), f1 = f(x1), f2 = f(x2);
        for (int i = 0; i < 40 && hi - lo > 1e-15 * Math.Max(1, Math.Abs(hi)); i++)
        {
            if (f1 <= f2)
            {
                hi = x2;
                (x2, f2) = (x1, f1);
                x1 = hi - g * (hi - lo);
                f1 = f(x1);
            }
            else
            {
                lo = x1;
                (x1, f1) = (x2, f2);
                x2 = lo + g * (hi - lo);
                f2 = f(x2);
            }
        }
        return Math.Min(best, Math.Min(f1, f2));
    }

    // The margin a raised tolerance carries over the distance measured (decision 3428's, ACT's): the measure samples and
    // refines, so it can fall a little short of the true largest distance
    private const double Margin = 1.1;

    // The distance from a point to a face's surface (untrimmed): to its plane in closed form, else the surface's nearest
    // point by projection. Not the kernel's distance to the face: that counts the face's own boundary edges, so an edge's
    // points would always be at 0 from it (review 2); infinite where the projection finds nothing, which refuses
    internal static Func<Point3D, double> SurfaceDistance(Face face)
    {
        if (face.TryGetPlane(out var plane))
        {
            var o = plane.Origin;
            var n = plane.Axis.Direction;
            return p => Math.Abs((p - o).Dot(new Vector3D(n.X, n.Y, n.Z)));
        }
        if (face.TryGetSurface(out var surface))
            return p => surface.TryProjectNearest(p, out var nearest) ? nearest.Distance : double.PositiveInfinity;
        return _ => double.PositiveInfinity;
    }

    // The largest distance between the edges sewn into one, each from every other, and from the sewn edge to each, and where
    private static (double Gap, Point3D At, bool Capped) Gap(Edge sewnEdge, List<Edge> sources)
    {
        double largest = 0;
        bool capped = false;
        Point3D at = default;
        var all = sources.Any(s => s.IsSame(sewnEdge)) ? sources : [sewnEdge, .. sources];
        foreach (var from in all)
            foreach (var to in all)
            {
                if (from.IsSame(to))
                    continue;
                var (gap, where, cut) = Directed(from, to);
                capped |= cut;
                if (gap > largest)
                    (largest, at) = (gap, where);
            }
        return (largest, at, capped);
    }

    // The farthest a point of one edge is from another: for two lines, at an end of the first (the distance from a point
    // moving along a line to a segment is convex); otherwise measured
    private static (double, Point3D, bool) Directed(Edge from, Edge to)
    {
        if (from.GeometryKind == GeometryKind.Line && to.GeometryKind == GeometryKind.Line)
        {
            Point3D a = from.StartPoint(), b = from.EndPoint();
            double da = SewingGaps.DistanceTo(to, a), db = SewingGaps.DistanceTo(to, b);
            return da >= db ? (da, a, false) : (db, b, false);
        }
        var target = new SewingGaps.EdgeDistance(to);
        return SewingGaps.Largest(from, target.To);
    }

    // ---- Openings ----

    /// <summary>
    /// The free edges of <paramref name="sewn"/> grouped into openings, each in order round it, with its largest gap to the
    /// free edges of the other openings (decision 3613). Each edge is the given edge it was sewn from where the sewing
    /// kept it whole (a free edge is never merged with another, but may be rebuilt), so a pick on the faces given finds it.
    /// </summary>
    internal static List<Opening> Openings(Sewn sewn, List<Face> given)
    {
        var chains = Chains(sewn.Free, sewn.FacesOf);
        var position = new Dictionary<Shape, int>(ShapeComparer.Same);
        for (int k = 0; k < sewn.Free.Count; k++)
            position[sewn.Free[k]] = k;
        var index = new SewingGaps.EdgeIndex([.. sewn.Free.Select(e => (Edge)e)]);
        // Each sewn edge's sources among the given edges
        var from = new Dictionary<Shape, List<Edge>>(ShapeComparer.Same);
        var seen = new HashSet<Shape>(ShapeComparer.Same);
        foreach (var face in given)
            foreach (var edge in face.SubShapes<Edge>())
            {
                if (edge.IsDegenerate || !seen.Add(edge))
                    continue;
                var images = sewn.History.Modified(edge);
                foreach (var image in images.Count > 0 ? images : new[] { (Shape)edge })
                {
                    if (!from.TryGetValue(image, out var list))
                        from[image] = list = [];
                    list.Add(edge);
                }
            }
        Edge Given(Shape sewnEdge) =>
            from.TryGetValue(sewnEdge, out var sources) && sources.Count == 1 && sewn.History.Modified(sources[0]).Count <= 1 ? sources[0] : (Edge)sewnEdge;
        var openings = new List<Opening>(chains.Count);
        for (int i = 0; i < chains.Count; i++)
        {
            var (edges, closed) = chains[i];
            Wire? loop = null;
            if (closed && Wire.FromEdges(edges.Select(Given)).TryGetValue(out var wire))
                loop = wire;
            // The nearest other free edge: another opening's, or where there is none, this one's own others (a slit's far
            // side); each point's distance to it, its largest over the opening's edges measured (decision 3617)
            var mine = new HashSet<int>(edges.Select(e => position[e]));
            bool alone = chains.Count == 1;
            Figure? gap = null;
            Point3D? gapAt = null;
            if (!(alone && edges.Count == 1))
            {
                double largest = 0;
                bool capped = false;
                Point3D where = default;
                foreach (var edge in edges)
                {
                    int self = position[edge];
                    var (g, p, thinned) = SewingGaps.Largest((Edge)edge, q => index.Nearest(q, k => k == self || (!alone && mine.Contains(k))));
                    capped |= thinned;
                    if (g > largest || where == default)
                        (largest, where) = (g, p);
                }
                // Measured, raised by its rounding (decision 3515, of the opening's edges' extent), or at least where an
                // edge's sampling was capped (decisions 3620, 3483; the cap is the sewing's time bound, and the message says so)
                if (double.IsFinite(largest))
                    (gap, gapAt) = (capped ? new Figure(largest, FigureBasis.AtLeast) : Figure.Measured(largest, ToleranceSizes.Of(edges.Select(e => (Shape)(Edge)e)).Extent), where);
            }
            openings.Add(new Opening([.. edges.Select(Given)], loop, gap, gapAt));
        }
        return openings;
    }

    /// <summary>
    /// The free edges walked into chains, each in order: from an edge on to the one free edge at its end not yet taken;
    /// where more than one is there (two openings touching at a vertex), the one reached by turning about the vertex across
    /// the faces from the edge's own face. A chain that comes back to its start is closed; one that stops is open, walked
    /// back from its start too.
    /// </summary>
    internal static List<(List<Shape> Edges, bool Closed)> Chains(IReadOnlyList<Shape> free, Dictionary<Shape, List<Face>> facesOf)
    {
        var at = new Dictionary<Shape, List<Shape>>(ShapeComparer.Same);
        foreach (var edge in free)
            foreach (var v in Ends(edge))
            {
                if (!at.TryGetValue(v, out var list))
                    at[v] = list = [];
                if (!list.Any(e => e.IsSame(edge)))
                    list.Add(edge);
            }
        var used = new HashSet<Shape>(ShapeComparer.Same);
        var chains = new List<(List<Shape>, bool)>();
        foreach (var start in free)
        {
            if (!used.Add(start))
                continue;
            var (first, last) = EndVertices(start);
            if (first.IsSame(last))
            {
                chains.Add(([start], true));
                continue;
            }
            var chain = new List<Shape> { start };
            bool branched = false;
            bool closed = Walk(start, last, first, chain, used, at, facesOf, append: true, ref branched);
            if (!closed)
                Walk(start, first, last, chain, used, at, facesOf, append: false, ref branched);
            chains.Add((chain, closed && !branched));
        }
        return chains;
    }

    // Walks on from edge across vertex v until back at stop (closed: true) or no free edge goes on
    private static bool Walk(Shape edge, Shape v, Shape stop, List<Shape> chain, HashSet<Shape> used, Dictionary<Shape, List<Shape>> at,
                             Dictionary<Shape, List<Face>> facesOf, bool append, ref bool branched)
    {
        var current = edge;
        while (true)
        {
            if (v.IsSame(stop))
                return true;
            var candidates = at[v].Where(e => !used.Contains(e)).ToList();
            if (candidates.Count == 0)
                return false;
            Shape next;
            if (candidates.Count == 1)
                next = candidates[0];
            else if (Turned(current, v, facesOf, candidates) is { } turned)
                next = turned;
            else
            {
                // The faces don't say which way: taken in the order found, and the chain no one loop
                next = candidates[0];
                branched = true;
            }
            used.Add(next);
            if (append)
                chain.Add(next);
            else
                chain.Insert(0, next);
            var (a, b) = EndVertices(next);
            v = a.IsSame(v) ? b : a;
            current = next;
        }
    }

    // The free edge reached from edge by turning about v across the faces, from the edge's own face, or null where the faces
    // there don't make a fan (a seam, a face meeting v twice)
    private static Shape? Turned(Shape edge, Shape v, Dictionary<Shape, List<Face>> facesOf, List<Shape> candidates)
    {
        var e = edge;
        var face = facesOf[edge][0];
        for (int i = 0; i < 64; i++)
        {
            var others = face.SubShapes<Edge>().Where(x => !x.IsDegenerate && !x.IsSame(e) && Ends(x).Any(w => w.IsSame(v)))
                             .Select(x => (Shape)x).Distinct(ShapeComparer.Same).ToList();
            if (others.Count != 1)
                return null;
            var next = others[0];
            if (candidates.Any(c => c.IsSame(next)))
                return next;
            if (!facesOf.TryGetValue(next, out var faces))
                return null;
            var across = faces.Where(f => !f.IsSame(face)).ToList();
            if (across.Count != 1)
                return null;
            (e, face) = (next, across[0]);
        }
        return null;
    }

    private static IEnumerable<Shape> Ends(Shape edge) => edge.SubShapes<Vertex>().Select(v => (Shape)v);

    private static (Shape First, Shape Last) EndVertices(Shape edge)
    {
        var vertices = edge.SubShapes<Vertex>().ToList();
        return vertices.Count == 1 ? (vertices[0], vertices[0]) : (vertices[0], vertices[^1]);
    }

    // ---- Measuring ----

    /// <summary>Points along an edge at even steps of its curve's parameter, ends included.</summary>
    internal static IEnumerable<Point3D> Samples(Edge edge, int count)
    {
        if (!edge.TryGetCurve(out var curve, out var range) || curve is null)
            yield break;
        for (int i = 0; i < count; i++)
            yield return curve.Evaluate(range.Minimum + (range.Maximum - range.Minimum) * i / (count - 1));
    }
}

/// <summary>Runs of edges followed from one picked edge (decision 3615).</summary>
internal static class Chains
{
    /// <summary>
    /// The edges of <paramref name="shape"/> that carry on from <paramref name="picked"/> smoothly, in order: at each end the
    /// one edge there (other than those taken) whose tangent leaving the vertex is within <paramref name="tolerance"/>
    /// radians of the last edge's tangent arriving at it. It stops where no edge does or more than one does, or where it
    /// comes back to its start.
    /// </summary>
    internal static List<Edge> Tangent(Shape shape, Edge picked, double tolerance)
    {
        var at = new Dictionary<Shape, List<Edge>>(ShapeComparer.Same);
        foreach (var edge in shape.SubShapes<Edge>())
        {
            if (edge.IsDegenerate)
                continue;
            foreach (var v in edge.SubShapes<Vertex>())
            {
                if (!at.TryGetValue(v, out var list))
                    at[v] = list = [];
                if (!list.Any(e => e.IsSame(edge)))
                    list.Add(edge);
            }
        }
        // The picked edge as the shape holds it
        var start = at.Values.SelectMany(l => l).FirstOrDefault(e => e.IsSame(picked));
        if (start.IsDefault)
            return [picked];   // degenerate: a chain of itself
        var chain = new List<Edge> { start };
        var vertices = start.SubShapes<Vertex>().ToList();
        if (vertices.Count < 2)
            return chain;   // closed on itself
        var used = new HashSet<Shape>(ShapeComparer.Same) { start };
        var first = vertices[0];
        var last = vertices[^1];
        if (!On(start, last, first, chain, used, at, tolerance, append: true))
            On(start, first, last, chain, used, at, tolerance, append: false);
        return chain;
    }

    // Goes on from edge across v until back at stop (true) or no single smooth edge goes on
    private static bool On(Edge edge, Vertex v, Vertex stop, List<Edge> chain, HashSet<Shape> used, Dictionary<Shape, List<Edge>> at,
                           double tolerance, bool append)
    {
        var current = edge;
        while (true)
        {
            if (v.IsSame(stop))
                return true;
            if (Leaving(current, v) is not { } arriving)
                return false;
            arriving = -arriving;
            Edge? next = null;
            int smooth = 0;
            foreach (var candidate in at[v])
            {
                if (candidate.IsSame(current) || Leaving(candidate, v) is not { } leaving)
                    continue;
                if (arriving.AngleTo(leaving).Radians <= tolerance)
                {
                    smooth++;
                    next = candidate;
                }
            }
            if (smooth != 1 || next is not { } found || used.Contains(found))
                return false;
            used.Add(found);
            if (append)
                chain.Add(found);
            else
                chain.Insert(0, found);
            var ends = found.SubShapes<Vertex>().ToList();
            if (ends.Count < 2)
                return false;
            v = ends[0].IsSame(v) ? ends[^1] : ends[0];
            current = found;
        }
    }

    // The unit tangent of edge leaving vertex v, or null where it has none there
    private static Vector3D? Leaving(Edge edge, Vertex v)
    {
        if (!edge.TryGetCurve(out var curve, out var range) || curve is null)
            return null;
        var p = v.Point;
        double t0 = range.Minimum, t1 = range.Maximum;
        bool atStart = curve.Evaluate(t0).DistanceTo(p) <= curve.Evaluate(t1).DistanceTo(p);
        var d = curve.Derivative(atStart ? t0 : t1, 1);
        if (d.Magnitude < 1e-12)
            return null;
        return (atStart ? d : -d) / d.Magnitude;
    }
}
