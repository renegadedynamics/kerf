using System.Collections.Immutable;
using Kerf.Construction;
using Kerf.Healing;

namespace Kerf.Modeling;

/// <summary>
/// The checks that suit any operation's result (the kernel's <see cref="ResultChecks"/>, its decisions 88201 to 88203), made once on what the
/// outermost step gives, against the objects that step took in: a step inside another isn't asked, as what it makes is only
/// on the way. What each found is on the result's assurance (<see cref="ShapeAssurance.Checks"/>,
/// <see cref="ShapeAssurance.NotChecked"/>), a warning on the result, or the refusal of it.
/// </summary>
internal static class GeneralChecks
{
    /// <summary>What the checks found of a result, <paramref name="Shape"/>: what its assurance lists, the warnings to add, and the error that refuses it, if any.</summary>
    internal readonly record struct Verdict(Shape Shape, ImmutableArray<AssuranceCheck> Passed, ImmutableArray<AssuranceNotChecked> NotMade,
                                            ImmutableArray<Diagnostic> Warnings, Diagnostic? Refusal);

    // Every check there is, in the order listed
    private static readonly ImmutableArray<string> Codes =
        [DiagnosticCode.InvalidResult.Value, DiagnosticCode.ToleranceGrown.Value];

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

    private static readonly ImmutableArray<AssuranceNotChecked> NoFaces = NoneMade("it has no faces");

    /// <summary>The checks of <paramref name="shape"/>, which the step that collected in <paramref name="log"/> made.</summary>
    internal static Verdict Of(Shape shape, WarningLog.Collector log)
    {
        bool fromFile = log.Stated is { FromFile: true };
        // A file is its own input: what is wrong in it was so before, so it is said and never refused
        var inputs = fromFile ? [shape] : log.InputShapes;
        var checks = ResultChecks.CheckResult(shape, inputs, Cancellation.Current);
        if (checks.IsEmpty)
            return new(shape, [], NoFaces, [], null);
        var passed = ImmutableArray.CreateBuilder<AssuranceCheck>();
        var not = ImmutableArray.CreateBuilder<AssuranceNotChecked>();
        var warnings = ImmutableArray.CreateBuilder<Diagnostic>();
        Diagnostic? refusal = null;
        foreach (var check in checks)
        {
            if (fromFile && check.Code == DiagnosticCode.ToleranceGrown)
            {
                not.Add(new(check.Code.Value, NotCheckedKind.NotRun, "its tolerances are the file's own, warned of as it was read"));
                continue;
            }
            switch (check.Outcome)
            {
                case CheckOutcome.Passed:
                    passed.Add(new AssuranceCheck(check.Code.Value, check.Basis is FigureBasis.Exact or FigureBasis.Proved ? CheckBasis.Proved : CheckBasis.Sampled));
                    break;
                case CheckOutcome.Undecided:
                    not.Add(new(check.Code.Value, NotCheckedKind.Undecided, check.Reason));
                    break;
                case CheckOutcome.NotRun:
                    not.Add(new(check.Code.Value, NotCheckedKind.NotRun, check.Reason));
                    break;
            }
            if (check.Diagnostic is not { } said)
                continue;
            if (said.IsError)
                refusal ??= said;
            else if (!IsSaid(said.Code, log))
                warnings.Add(said);
        }
        return new(shape, passed.ToImmutable(), not.ToImmutable(), warnings.ToImmutable(), refusal);
    }

    // Whether the step's own warnings say it already, or its inputs' do, whose fault it then is
    private static bool IsSaid(DiagnosticCode code, WarningLog.Collector log) =>
        code == DiagnosticCode.ToleranceGrown && log.Raised.Any(d => OwnToleranceWarnings.Contains(d.Code))
        || code == DiagnosticCode.InvalidResult && log.Inputs.Any(i => i.All().Any(d => d.Code == code));
}
