using System.Collections.Immutable;
using Kerf.Construction;
using Kerf.Healing;

namespace Kerf.Modeling;

/// <summary>
/// The checks that suit any operation's result (the kernel's <see cref="ResultChecks"/>, its decisions 88201 to 88205), made once on what the
/// outermost step gives, against the objects that step took in: a step inside another isn't asked, as what it makes is only
/// on the way. What each found is on the result's assurance (<see cref="ShapeAssurance.Checks"/>,
/// <see cref="ShapeAssurance.NotChecked"/>), a warning on the result, or the refusal of it.
/// </summary>
internal static class GeneralChecks
{
    /// <summary>What the checks found of a result, <paramref name="Shape"/>: what its assurance lists, the warnings to add, and the error that refuses it, if any.</summary>
    /// <remarks>An object, not a struct: a step's collector holds it, published by one write.</remarks>
    internal sealed record Verdict(Shape Shape, ImmutableArray<AssuranceCheck> Passed, ImmutableArray<AssuranceNotChecked> NotMade,
                                            ImmutableArray<Diagnostic> Warnings, Diagnostic? Refusal);

    /// <summary>That a shape is right by construction (kernel decision 88207): why, and the least and the most of the sizes it was built to.</summary>
    internal sealed record Plain(string Reason, double Least, double Most)
    {
        internal Plain Scaled(double factor) => this with { Least = Least * factor, Most = Most * factor };
    }

    // Every check there is, in the order listed
    private static readonly ImmutableArray<string> Codes =
        [DiagnosticCode.OutlineOpen.Value, DiagnosticCode.ToleranceGrown.Value, DiagnosticCode.FacesCross.Value, Kerf.Meshing.MeshDiagnostics.VolumeMismatch.Value];

    // The warnings of operations that look at their own tolerances with more to go on: said, the general one isn't
    private static readonly ImmutableArray<DiagnosticCode> OwnToleranceWarnings =
        [Kerf.Booleans.BooleanDiagnostics.ToleranceGrown, Kerf.Offsets.OffsetDiagnostics.ToleranceGrown, ConstructionDiagnostics.ToleranceGrown,
         Kerf.Exchange.ExchangeDiagnostics.ToleranceGrown];

    /// <summary>Whether a check a step lists is one of these.</summary>
    internal static bool IsGeneral(string code) => Codes.Contains(code);

    /// <summary>None of them made, for one reason.</summary>
    internal static ImmutableArray<AssuranceNotChecked> NoneMade(string reason) =>
        [.. Codes.Select(code => new AssuranceNotChecked(code, NotCheckedKind.NotRun, reason))];

    /// <summary>None of them made, as no step of Kerf's made the shape.</summary>
    internal static ImmutableArray<AssuranceNotChecked> Unmade { get; } = NoneMade("no operation of Kerf's made the shape, so none has checked it");

    /// <summary>None of them made of what only holds other objects.</summary>
    internal static ImmutableArray<AssuranceNotChecked> Holding { get; } = NoneMade("it only holds objects made before it, and each says its own");

    private static readonly ImmutableArray<AssuranceNotChecked> NoFaces = NoneMade("it has no faces");

    // The mesh's volume can only be compared once there is a mesh, whose own warnings then say it
    private static readonly AssuranceNotChecked AtMeshing =
        new(Kerf.Meshing.MeshDiagnostics.VolumeMismatch.Value, NotCheckedKind.NotRun, "it is made when the shape is meshed, and said of the mesh");

    /// <summary>Whether an object's checks weren't needed, right by construction, and why; null for none.</summary>
    internal static Plain? ByConstruction(ShapeAssurance? held) => NotNeeded(held, DiagnosticCode.OutlineOpen);

    // Why an object's check of one kind wasn't needed; only a shape right by construction needs none of its outlines
    private static Plain? NotNeeded(ShapeAssurance? held, DiagnosticCode code) =>
        held?.NotChecked.FirstOrDefault(c => c.Kind == NotCheckedKind.NotNeeded && c.Code == code.Value)?.Plain;

    /// <summary>
    /// What is known of the checks of a shape scaled by <paramref name="factor"/>: the same, but that one right by construction is so only at
    /// the sizes its argument holds at.
    /// </summary>
    internal static ImmutableArray<AssuranceNotChecked> Scaled(ImmutableArray<AssuranceNotChecked> known, double factor)
    {
        if (!known.Any(static c => c.Plain is not null))
            return known;
        return [.. known.Select(c => c.Plain is not { } plain ? c
            : plain.Scaled(factor) is var scaled && ShapeBuilders.OrdinarySizes(scaled.Least, scaled.Most) ? c with { Plain = scaled }
            : new AssuranceNotChecked(c.Code, NotCheckedKind.NotRun, "it was scaled past the sizes at which how it was built shows it right"))];
    }

    // The checks not needed, with why: every one but the mesh's, which is of the mesh as much as of the shape
    private static Verdict NotNeeded(Shape shape, Plain plain) =>
        new(shape, [], [.. Codes.Where(c => c != AtMeshing.Code).Select(c => new AssuranceNotChecked(c, NotCheckedKind.NotNeeded, plain.Reason) { Plain = plain }), AtMeshing], [], null);

    private static readonly AsyncLocal<bool> SkipsNothing = new();

    /// <summary>
    /// Until disposed, the checks are made of a shape right by construction too: for the tests that show the argument for each skip
    /// holds, which nothing would otherwise show wrong.
    /// </summary>
    internal static IDisposable WithoutSkips() => new Everything();

    private sealed class Everything : IDisposable
    {
        private readonly bool _was = SkipsNothing.Value;

        internal Everything() => SkipsNothing.Value = true;

        public void Dispose() => SkipsNothing.Value = _was;
    }

    /// <summary>
    /// What is known of a shape made inside another step, where nothing is checked: that it needs none, if so. The outer
    /// step's result may be that very object.
    /// </summary>
    internal static Verdict? OnTheWay(Shape shape, WarningLog.Collector log) =>
        log.Stated?.ByConstruction is { } plain && !SkipsNothing.Value ? NotNeeded(shape, plain) : null;

    /// <summary>The checks of <paramref name="shape"/>, which the step that collected in <paramref name="log"/> made;
    /// <paramref name="held"/> is what the object made held of itself already, null for none.</summary>
    internal static Verdict Of(Shape shape, WarningLog.Collector log, ShapeAssurance? held = null)
    {
        if ((log.Stated?.ByConstruction ?? ByConstruction(held)) is { } plain && !SkipsNothing.Value)
            return NotNeeded(shape, plain);
        bool fromFile = log.Stated is { FromFile: true };
        // A file is its own input: what is wrong in it was so before, so it is said and never refused
        var inputs = fromFile ? [shape] : log.InputShapes;
        var uncrossed = SkipsNothing.Value ? null : log.Stated?.CannotCross ?? NotNeeded(held, DiagnosticCode.FacesCross);
        var asked = SkipsNothing.Value || uncrossed is not null ? null : Asked(shape, log);
        var checks = ResultChecks.CheckResult(shape, inputs, cannotCross: uncrossed is not null || asked is not null, Cancellation.Current);
        if (asked is not null)
            checks = [.. checks.Select(c => c.Code == DiagnosticCode.FacesCross ? asked : c)];
        if (checks.IsEmpty)
            return new(shape, [], NoFaces, [], null);
        var passed = ImmutableArray.CreateBuilder<AssuranceCheck>();
        var not = ImmutableArray.CreateBuilder<AssuranceNotChecked>();
        var warnings = ImmutableArray.CreateBuilder<Diagnostic>();
        Diagnostic? refusal = null;
        foreach (var check in checks)
        {
            if (fromFile && check.Outcome != CheckOutcome.NotRun && check.Code == DiagnosticCode.ToleranceGrown)
            {
                not.Add(new(check.Code.Value, NotCheckedKind.NotRun, "its tolerances are the file's own, warned of as it was read"));
                continue;
            }
            if (fromFile && check.Outcome == CheckOutcome.Passed && check.Code == DiagnosticCode.FacesCross)
            {
                // Every face is the file's own, and only those along an edge that divides neither were asked: a crossing there is said
                not.Add(new(check.Code.Value, NotCheckedKind.NotRun, "its faces are the file's own"));
                continue;
            }
            switch (check.Outcome)
            {
                case CheckOutcome.Passed:
                    passed.Add(new AssuranceCheck(check.Code.Value, check.Basis is FigureBasis.Exact or FigureBasis.Proved ? CheckBasis.Proved : CheckBasis.Sampled) { Note = check.Reason });
                    break;
                case CheckOutcome.Undecided:
                    not.Add(new(check.Code.Value, NotCheckedKind.Undecided, check.Reason));
                    break;
                case CheckOutcome.NotRun when uncrossed is not null && check.Code == DiagnosticCode.FacesCross:
                    not.Add(new(check.Code.Value, NotCheckedKind.NotNeeded, uncrossed.Reason) { Plain = uncrossed });
                    break;
                case CheckOutcome.NotRun:
                    not.Add(new(check.Code.Value, NotCheckedKind.NotRun, check.Reason));
                    break;
            }
            if (check.Diagnostic is not { } said)
                continue;
            if (said.IsError)
                refusal ??= said;
            else if (!IsSaid(said.Code, check.AlreadyInInput, log))
                warnings.Add(said);
        }
        not.Add(AtMeshing);
        return new(shape, passed.ToImmutable(), not.ToImmutable(), warnings.ToImmutable(), refusal);
    }

    // The step's own answer that no two faces cross, where it asked it of the solids it gives, and it gives nothing else; null otherwise. A solid is
    // known by its faces, all it is asked of: a clean-up that merges none gives a new solid of the same ones. Of several, the one least sure
    private static GeneralCheck? Asked(Shape shape, WarningLog.Collector log)
    {
        if (log.Stated?.Uncrossed is not { Count: > 0 } known)
            return null;
        GeneralCheck? least = null;
        int faces = 0;
        foreach (var solid in shape.Solids())
        {
            var own = Faces(solid);
            if (known.Find(k => own.SetEquals(Faces(k.Solid))).Passed is not { } passed)
                return null;
            faces += own.Count;
            if (least is null || passed.Basis > least.Basis)
                least = passed;
        }
        return faces == Faces(shape).Count ? least : null;

        static HashSet<Face> Faces(Shape of) => new(of.SubShapes<Face>(), ShapeComparer<Face>.Same);
    }

    // Whether the step's own warnings say it already, or its inputs' do: of a fault, only where it is the very one they had
    private static bool IsSaid(DiagnosticCode code, bool wasSo, WarningLog.Collector log) =>
        code == DiagnosticCode.ToleranceGrown && log.Raised.Any(d => OwnToleranceWarnings.Contains(d.Code))
        || (wasSo || code == DiagnosticCode.CrossingUndecided) && log.Inputs.Any(i => i.All().Any(d => d.Code == code));
}
