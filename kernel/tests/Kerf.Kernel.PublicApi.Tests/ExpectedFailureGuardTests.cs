// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Tests;

/// <summary>
/// No public member of the kernel throws an expected failure (batch A1b, unit A1b-K, decision 42003): a measure that
/// couldn't be confirmed, a point the classifier couldn't decide, a fit kept past its tolerance where nothing watched, a
/// point by length that can't be given. A member that can meet one returns a <see cref="Result{T}"/> and the failure is its
/// error; misuse, cancellation and bugs are what it throws. Read from the assemblies' IL (<see cref="ExpectedFailureEscapes"/>).
/// </summary>
public class ExpectedFailureGuardTests
{
    private static readonly Lazy<ExpectedFailureEscapes> Escapes = new(() => new ExpectedFailureEscapes(Kerf.Kernel.PublicApi.Tests.PublicApiBaselineTests.Assemblies()));

    private static readonly string[] Expected =
        [ExpectedFailureEscapes.Unconfirmed, ExpectedFailureEscapes.Undecided, ExpectedFailureEscapes.Unwatched, ExpectedFailureEscapes.PastEnd];

    [Fact]
    public void No_public_member_lets_an_expected_failure_escape()
    {
        var found = new List<string>();
        foreach ((string member, _, string[] escaping) in Escapes.Value.PublicMembers())
        {
            foreach (string kind in escaping.Intersect(Expected))
            {
                found.Add($"{member} lets {kind} escape:{Environment.NewLine}  {Escapes.Value.Why(member, kind)}");
            }
        }

        Assert.True(found.Count == 0, string.Join(Environment.NewLine, found));
    }

    // A box's size read where it isn't known is misuse, as Nullable<T>.Value is (decision 2679): ShapeBox.Box and Enclosure
    // throw it, each saying so, and inside the kernel only the measuring of boxes reads them, each after asking IsKnown or
    // Kind (MeasuredBoxes, checked by hand). A new reader is read and added here; none may be a member that returns a result
    [Fact]
    public void Only_the_box_measuring_reads_a_box_that_may_be_unknown()
    {
        string[] readers = [.. Escapes.Value.CallersOf("Kerf.Geometry.ShapeBox::get_Box(").Concat(Escapes.Value.CallersOf("Kerf.Geometry.ShapeBox::get_Enclosure("))
            .Distinct().Order(StringComparer.Ordinal)];
        Assert.Equal(
            [
                // The one Bounds reads the box by its kind: the box when known or measured, the enclosure when that is all
                // there is, a failed result when unknown (decision 60006)
                "Kerf.Measurement.MeasureOperations::Bounds(!!0, bool, bool)",
                "Kerf.Measurement.MeasuredBoxes::Of(Kerf.Topology.Shape, ref Kerf.Geometry.ShapeBox, bool, bool)",
                "Kerf.Measurement.MeasuredBoxes::OfFace(Kerf.Topology.Face, ref Kerf.Geometry.ShapeBox, bool)",
            ],
            readers);
    }

    // The analysis isn't blind: it sees each expected failure escape the engine's members that throw it, and sees an
    // operation's boundary catch it
    [Fact]
    public void The_reading_sees_each_failure_where_it_is_thrown_and_where_it_is_caught()
    {
        Assert.Contains(ExpectedFailureEscapes.Unconfirmed, Escapes.Value.EscapingFrom("Kerf.Measurement.MeasureOperations::IntegrateVolumeOrThrow("));
        Assert.Contains(ExpectedFailureEscapes.Undecided, Escapes.Value.EscapingFrom("Kerf.Engine.Classification.SClassifier::State("));
        Assert.Contains(ExpectedFailureEscapes.Unwatched, Escapes.Value.EscapingFrom("Kerf.InexactFits::Report("));
        Assert.Contains(ExpectedFailureEscapes.PastEnd, Escapes.Value.EscapingFrom("Kerf.Topology.CurveMeasures::ParameterAtLength("));
        Assert.Contains(ExpectedFailureEscapes.BoxUnknown, Escapes.Value.EscapingFrom("Kerf.Geometry.ShapeBox::get_Box("));
        // A throw of a local (throw undecided; after a loop of tries, review 1 of A1b-K)
        Assert.Contains(ExpectedFailureEscapes.Undecided, Escapes.Value.EscapingFrom("Kerf.Engine.Booleans.Tools.AlgoTools::ComputeState(ref Kerf.Topology.Face"));        Assert.Empty(Escapes.Value.EscapingFrom("Kerf.Measurement.MeasureOperations::IntegrateVolume(").Intersect(Expected));
        Assert.Empty(Escapes.Value.EscapingFrom("Kerf.InexactFits::Watched(").Intersect(Expected));
        Assert.Empty(Escapes.Value.EscapingFrom("Kerf.Booleans.BooleanVolumes::Check(").Intersect(Expected));
    }
}
