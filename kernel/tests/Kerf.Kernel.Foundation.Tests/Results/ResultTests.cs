// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

// Tests of Result<T>, Result, Diagnostic and DiagnosticCode (units 10F and 10M3; docs/api/README.md, section 2).

using System.Collections.Immutable;

namespace Kerf.Kernel.Foundation.Tests.Results;

public class DiagnosticCodeTests
{
    [Theory]
    [InlineData("kerf.invalid-input")]
    [InlineData("boolean.self-interfering-shape")]
    [InlineData("engine.not-done")]
    [InlineData("offset.c0-geometry")]
    [InlineData("fault")]
    public void WellFormedCodesAreAccepted(string text)
    {
        var code = new DiagnosticCode(text);
        Assert.Equal(text, code.Value);
        Assert.Equal(text, code.ToString());
        Assert.Equal(new DiagnosticCode(text), code);
    }

    [Theory]
    [InlineData("")]
    [InlineData("Input.Invalid")]
    [InlineData("input..invalid")]
    [InlineData(".input")]
    [InlineData("input.")]
    [InlineData("input invalid")]
    [InlineData("input.-invalid")]
    [InlineData("-input")]
    [InlineData("input-")]
    [InlineData("input--invalid")]
    [InlineData("input-.invalid")]
    [InlineData("é")]
    [InlineData("input_invalid")]
    public void MalformedCodesThrow(string text)
    {
        KernelAssert.Throws<ArgumentException>(() => new DiagnosticCode(text));
    }

    [Fact]
    public void ANullCodeThrows()
    {
        KernelAssert.Throws<ArgumentNullException>(() => new DiagnosticCode(null!));
    }

    [Fact]
    public void TheWellKnownCodes()
    {
        Assert.Equal("kerf.invalid-input", DiagnosticCode.InvalidInput.Value);
        Assert.Equal("kerf.not-converged", DiagnosticCode.NotConverged.Value);
        Assert.Equal("kerf.canceled", DiagnosticCode.Canceled.Value);
        Assert.Equal("kerf.uninitialized-result", DiagnosticCode.UninitializedResult.Value);
    }

    [Fact]
    public void TheDefaultCodeHasNoText()
    {
        Assert.Null(default(DiagnosticCode).Value);
        Assert.Equal("", default(DiagnosticCode).ToString());
    }
}

public class DiagnosticTests
{
    [Fact]
    public void ErrorsAndWarnings()
    {
        var error = Diagnostic.Error(DiagnosticCode.InvalidInput, "The radius is too large.");
        Assert.Equal(Severity.Error, error.Severity);
        Assert.True(error.IsError);
        Assert.Equal(DiagnosticCode.InvalidInput, error.Code);
        Assert.Equal("The radius is too large.", error.Message);
        Assert.Equal("error kerf.invalid-input: The radius is too large.", error.ToString());

        var warning = Diagnostic.Warning(DiagnosticCode.NotConverged, "Close enough.");
        Assert.False(warning.IsError);
        Assert.Equal("warning kerf.not-converged: Close enough.", warning.ToString());
    }

    [Fact]
    public void DiagnosticsCompareByValue()
    {
        Assert.Equal(Diagnostic.Error(DiagnosticCode.InvalidInput, "a"), Diagnostic.Error(DiagnosticCode.InvalidInput, "a"));
        Assert.NotEqual(Diagnostic.Error(DiagnosticCode.InvalidInput, "a"), Diagnostic.Warning(DiagnosticCode.InvalidInput, "a"));
        Assert.NotEqual(Diagnostic.Error(DiagnosticCode.InvalidInput, "a"), Diagnostic.Error(DiagnosticCode.InvalidInput, "b"));
    }

    [Fact]
    public void ADiagnosticNeedsACodeAndAMessage()
    {
        KernelAssert.Throws<ArgumentException>(() => Diagnostic.Error(default, "a"));
        KernelAssert.Throws<ArgumentNullException>(() => Diagnostic.Error(DiagnosticCode.InvalidInput, null!));
        KernelAssert.Throws<ArgumentOutOfRangeException>(() => new Diagnostic { Severity = (Severity)7, Code = DiagnosticCode.InvalidInput, Message = "a" });
    }

    [Fact]
    public void WithKeepsTheChecks()
    {
        var error = Diagnostic.Error(DiagnosticCode.InvalidInput, "a");
        Assert.Equal("b", (error with { Message = "b" }).Message);
        KernelAssert.Throws<ArgumentException>(() => error with { Code = default });
    }
}

/// <summary>
/// A diagnostic's named numbers (Swarf's request 14): the most a fillet can be, as a number a program reads, where it was
/// only in the message's words.
/// </summary>
public class DiagnosticValueTests
{
    private static readonly Diagnostic TooLarge = Diagnostic.Error(new DiagnosticCode("fillet.too-large"), "The fillet is too large: the most that fits is 10.");

    [Fact]
    public void A_diagnostic_carries_numbers_by_name()
    {
        // Before, a diagnostic had a code, a message and shapes: nowhere to put a number
        Assert.Empty(TooLarge.Values);
        Assert.False(TooLarge.TryGetValue(DiagnosticValue.Limit, out double none));
        Assert.Equal(0, none);

        var withLimit = TooLarge.WithValue(DiagnosticValue.Limit, 10);
        Assert.True(withLimit.TryGetValue("limit", out double most));
        Assert.Equal(10, most);
        Assert.Equal([new DiagnosticValue("limit", 10)], withLimit.Values.ToArray());
        // The diagnostic it came from is unchanged, and the rest is kept
        Assert.Empty(TooLarge.Values);
        Assert.Equal(TooLarge.Message, withLimit.Message);
        Assert.Equal(TooLarge.ToString(), withLimit.ToString());
    }

    [Fact]
    public void A_value_of_the_same_name_is_replaced_and_others_keep_their_order()
    {
        var d = TooLarge.WithValue(DiagnosticValue.Step, 2).WithValue(DiagnosticValue.Limit, 10).WithValue(DiagnosticValue.Step, 3);
        Assert.Equal([new DiagnosticValue("step", 3), new DiagnosticValue("limit", 10)], d.Values.ToArray());
        Assert.Equal("step = 3", d.Values[0].ToString());
        Assert.Equal(("step", 3.0), (d.Values[0].Name, d.Values[0].Value));
    }

    [Fact]
    public void Values_take_part_in_equality()
    {
        Assert.Equal(TooLarge.WithValue("limit", 10), TooLarge.WithValue("limit", 10));
        Assert.Equal(TooLarge.WithValue("limit", 10).GetHashCode(), TooLarge.WithValue("limit", 10).GetHashCode());
        Assert.NotEqual(TooLarge.WithValue("limit", 10), TooLarge.WithValue("limit", 9));
        Assert.NotEqual(TooLarge, TooLarge.WithValue("limit", 10));
        Assert.Equal(TooLarge, TooLarge with { Values = [] });
        Assert.True(TooLarge.Equals((object)(TooLarge with { Values = [] })));
        Assert.False(TooLarge.Equals(null));
        // Zero and minus zero are equal, as doubles are, so their hashes agree
        Assert.Equal(TooLarge.WithValue("limit", 0), TooLarge.WithValue("limit", -0.0));
        Assert.Equal(TooLarge.WithValue("limit", 0).GetHashCode(), TooLarge.WithValue("limit", -0.0).GetHashCode());
    }

    [Fact]
    public void The_hash_tells_values_apart()
    {
        // It took only the number of values, so every diagnostic of a code and message with one limit hashed alike
        int[] hashes = [.. Enumerable.Range(1, 50).Select(i => TooLarge.WithValue("limit", i).GetHashCode())];
        Assert.True(hashes.Distinct().Count() > 45);
        Assert.NotEqual(TooLarge.WithValue("limit", 1).GetHashCode(), TooLarge.WithValue("step", 1).GetHashCode());
        // A diagnostic without values hashes as one given an empty list
        Assert.Equal(TooLarge.GetHashCode(), (TooLarge with { Values = [] }).GetHashCode());
    }

    [Fact]
    public void A_diagnostic_names_what_it_concerns_by_id_in_order_and_ids_take_part_in_equality()
    {
        // Batch K4: a sketch's constraints and entities, the most concerned first
        Assert.Empty(TooLarge.Ids);
        var named = TooLarge.WithIds("e3", "e1", "e2");
        Assert.Equal(["e3", "e1", "e2"], named.Ids.ToArray());
        Assert.Equal(named, TooLarge.WithIds(new List<string> { "e3", "e1", "e2" }));
        Assert.Equal(named.GetHashCode(), TooLarge.WithIds(["e3", "e1", "e2"]).GetHashCode());
        Assert.NotEqual(named, TooLarge.WithIds("e1", "e2", "e3"));
        Assert.NotEqual(TooLarge, named);
        // No ids equals an empty list, and the rest is kept
        Assert.Equal(TooLarge, TooLarge with { Ids = [] });
        Assert.Equal(TooLarge.GetHashCode(), (TooLarge with { Ids = [] }).GetHashCode());
        Assert.Equal(TooLarge.Message, named.Message);
        Assert.Equal(["e1"], named.WithIds("e1").Ids.ToArray());
        // An id is never null or empty
        KernelAssert.Throws<ArgumentException>(() => TooLarge.WithIds("a", ""));
        KernelAssert.Throws<ArgumentException>(() => TooLarge with { Ids = [null!] });
        KernelAssert.Throws<ArgumentNullException>(() => TooLarge.WithIds((IEnumerable<string>)null!));
    }

    [Fact]
    public void A_name_has_a_codes_form_and_a_value_is_finite()
    {
        KernelAssert.Throws<ArgumentException>(() => new DiagnosticValue("Limit", 1));
        KernelAssert.Throws<ArgumentException>(() => new DiagnosticValue("", 1));
        KernelAssert.Throws<ArgumentNullException>(() => new DiagnosticValue(null!, 1));
        KernelAssert.Throws<ArgumentException>(() => new DiagnosticValue("limit", double.NaN));
        KernelAssert.Throws<ArgumentException>(() => TooLarge.WithValue("limit", double.PositiveInfinity));
        KernelAssert.Throws<ArgumentException>(() => TooLarge with { Values = [new DiagnosticValue("limit", 1), new DiagnosticValue("limit", 2)] });
        KernelAssert.Throws<ArgumentException>(() => TooLarge with { Values = [default] });
        KernelAssert.Throws<ArgumentNullException>(() => TooLarge.TryGetValue(null!, out _));
        Assert.Equal("a-b.c2", new DiagnosticValue("a-b.c2", -1.5).Name);
    }
}

public class ResultTests
{
    private static readonly Diagnostic Bad = Diagnostic.Error(DiagnosticCode.InvalidInput, "Bad input.");
    private static readonly Diagnostic Careful = Diagnostic.Warning(DiagnosticCode.NotConverged, "Careful.");

    [Fact]
    public void ASuccessHasItsValue()
    {
        var result = Result<int>.Success(42);
        Assert.True(result.IsSuccess);
        Assert.False(result.IsFailure);
        Assert.Equal(42, result.Value);
        Assert.Equal(42, result.Match(x => x, error => -1));
        Assert.Equal(42, result.GetValueOrDefault(7));
        Assert.True(result.TryGetValue(out var value));
        Assert.Equal(42, value);
        Assert.Null(result.Error);
        Assert.Empty(result.Diagnostics);
        Assert.Equal("Success: 42", result.ToString());
    }

    [Fact]
    public void AValueConvertsToASuccess()
    {
        Result<string> result = "made";
        Assert.True(result.IsSuccess);
        Assert.Equal("made", result.Value);
    }

    [Fact]
    public void ASuccessKeepsItsWarnings()
    {
        var result = Result<int>.Success(1, [Careful]);
        Assert.True(result.IsSuccess);
        Assert.Equal<Diagnostic>([Careful], result.Diagnostics);
        Assert.Null(result.Error);
    }

    [Fact]
    public void ASuccessCantCarryAnError()
    {
        KernelAssert.Throws<ArgumentException>(() => Result<int>.Success(1, [Bad]));
        KernelAssert.Throws<ArgumentException>(() => Result<int>.Success(1, [null!]));
    }

    [Fact]
    public void AFailureHasItsError()
    {
        var result = Result<int>.Failure(Bad, [Careful]);
        Assert.False(result.IsSuccess);
        Assert.True(result.IsFailure);
        Assert.Same(Bad, result.Error);
        Assert.Equal<Diagnostic>([Careful, Bad], result.Diagnostics);
        Assert.False(result.TryGetValue(out var value));
        Assert.Equal(0, value);
        Assert.Equal(7, result.GetValueOrDefault(7));
        Assert.Equal("Failure: error kerf.invalid-input: Bad input.", result.ToString());
    }

    [Fact]
    public void AFailedValueIsAProgrammersError()
    {
        // Reading a failure's value is misuse, as reading a null Nullable's is: the message gives the first error
        var result = Result<int>.Failure(Bad, [Careful]);
        var e = Assert.ThrowsAny<InvalidOperationException>(() => result.Value);
        // one period between the error and the advice, not two (review 1, N4)
        Assert.Contains("kerf.invalid-input: Bad input. Check IsSuccess", e.Message);
    }

    [Fact]
    public void AFailureNeedsAnError()
    {
        KernelAssert.Throws<ArgumentException>(() => Result<int>.Failure(Careful));
        KernelAssert.Throws<ArgumentNullException>(() => Result<int>.Failure((Diagnostic)null!));
        KernelAssert.Throws<ArgumentException>(() => Result<int>.Failure([Careful]));
        KernelAssert.Throws<ArgumentException>(() => Result<int>.Failure(ImmutableArray<Diagnostic>.Empty));
        KernelAssert.Throws<ArgumentException>(() => Result<int>.Failure(Bad, [Bad]));
    }

    [Fact]
    public void AFailureMayHaveSeveralErrors()
    {
        var other = Diagnostic.Error(new DiagnosticCode("boolean.self-interfering-shape"), "Self-interfering.");
        var result = Result<int>.Failure([Careful, Bad, other]);
        Assert.Same(Bad, result.Error);
        var e = Assert.ThrowsAny<InvalidOperationException>(() => result.Value);
        Assert.Contains("kerf.invalid-input: Bad input (and 1 more error). Check IsSuccess", e.Message);
    }

    [Fact]
    public void ADefaultResultIsAFailure()
    {
        var result = default(Result<int>);
        Assert.False(result.IsSuccess);
        Assert.Equal(DiagnosticCode.UninitializedResult, result.Error!.Code);
        Assert.Single(result.Diagnostics);
        Assert.Contains("kerf.uninitialized-result", Assert.ThrowsAny<InvalidOperationException>(() => result.Value).Message);
    }

    [Fact]
    public void MapKeepsTheWarnings()
    {
        var mapped = Result<int>.Success(2, [Careful]).Map(x => x * 1.5);
        Assert.Equal(3.0, mapped.Value);
        Assert.Equal<Diagnostic>([Careful], mapped.Diagnostics);
    }

    [Fact]
    public void MapKeepsAFailure()
    {
        bool called = false;
        var mapped = Result<int>.Failure(Bad, [Careful]).Map(x => { called = true; return x.ToString(); });
        Assert.False(called);
        Assert.False(mapped.IsSuccess);
        Assert.Equal<Diagnostic>([Careful, Bad], mapped.Diagnostics);
    }

    [Fact]
    public void BindPutsEarlierWarningsFirst()
    {
        var other = Diagnostic.Warning(new DiagnosticCode("other.warning"), "Other.");
        var bound = Result<int>.Success(2, [Careful]).Bind(x => Result<string>.Success(x.ToString(), [other]));
        Assert.Equal("2", bound.Value);
        Assert.Equal<Diagnostic>([Careful, other], bound.Diagnostics);

        var failed = Result<int>.Success(2, [Careful]).Bind(_ => Result<string>.Failure(Bad));
        Assert.False(failed.IsSuccess);
        Assert.Equal<Diagnostic>([Careful, Bad], failed.Diagnostics);
        Assert.Same(Bad, failed.Error);
    }

    [Fact]
    public void BindKeepsAFailure()
    {
        bool called = false;
        var bound = Result<int>.Failure(Bad).Bind(x => { called = true; return Result<int>.Success(x); });
        Assert.False(called);
        Assert.Same(Bad, bound.Error);
    }

    [Fact]
    public void MapAndBindRejectNull()
    {
        KernelAssert.Throws<ArgumentNullException>(() => Result<int>.Success(1).Map<int>(null!));
        KernelAssert.Throws<ArgumentNullException>(() => Result<int>.Success(1).Bind<int>(null!));
    }

    [Fact]
    public void AReferenceValueMayBeNull()
    {
        var result = Result<string?>.Success(null);
        Assert.True(result.IsSuccess);
        Assert.Null(result.Value);
    }
}

public class ResultWithoutValueTests
{
    private static readonly Diagnostic Bad = Diagnostic.Error(DiagnosticCode.InvalidInput, "Bad input.");
    private static readonly Diagnostic Careful = Diagnostic.Warning(DiagnosticCode.NotConverged, "Careful.");

    [Fact]
    public void SuccessAndFailure()
    {
        var success = Result.Success([Careful]);
        Assert.True(success.IsSuccess);
        Assert.Equal<Diagnostic>([Careful], success.Diagnostics);
        Assert.Null(success.Error);
        Assert.Equal("done", success.Match(() => "done", error => error.Message));
        Assert.Equal("Success", success.ToString());

        var failure = Result.Failure(Bad, [Careful]);
        Assert.True(failure.IsFailure);
        Assert.Same(Bad, failure.Error);
        Assert.Equal<Diagnostic>([Careful, Bad], failure.Diagnostics);
        Assert.Equal("Bad input.", failure.Match(() => "done", error => error.Message));
    }

    [Fact]
    public void TheChecks()
    {
        KernelAssert.Throws<ArgumentException>(() => Result.Success([Bad]));
        KernelAssert.Throws<ArgumentException>(() => Result.Failure(Careful));
        KernelAssert.Throws<ArgumentException>(() => Result.Failure([Careful]));
    }

    [Fact]
    public void ADefaultResultIsAFailure()
    {
        Assert.Equal(DiagnosticCode.UninitializedResult, default(Result).Error!.Code);
        Assert.Equal(DiagnosticCode.UninitializedResult, default(Result).Match(() => default, error => error.Code));
    }

    [Fact]
    public void MapAndBind()
    {
        var mapped = Result.Success([Careful]).Map(() => 5);
        Assert.Equal(5, mapped.Value);
        Assert.Equal<Diagnostic>([Careful], mapped.Diagnostics);
        Assert.Same(Bad, Result.Failure(Bad).Map(() => 5).Error);

        var other = Diagnostic.Warning(new DiagnosticCode("other.warning"), "Other.");
        var bound = Result.Success([Careful]).Bind(() => Result.Success([other]));
        Assert.True(bound.IsSuccess);
        Assert.Equal<Diagnostic>([Careful, other], bound.Diagnostics);
        var failed = Result.Success([Careful]).Bind(() => Result.Failure(Bad));
        Assert.Equal<Diagnostic>([Careful, Bad], failed.Diagnostics);
        Assert.Same(Bad, Result.Failure(Bad).Bind(() => Result.Success()).Error);
    }
}

public class ResultCombinatorTests
{
    private static readonly Diagnostic Bad = Diagnostic.Error(DiagnosticCode.InvalidInput, "Bad input.");
    private static readonly Diagnostic Careful = Diagnostic.Warning(DiagnosticCode.NotConverged, "Careful.");

    private static Result<double> Half(int x) => x % 2 == 0 ? x / 2.0 : Result<double>.Failure(Bad);

    [Fact]
    public void MatchGivesOneValueEitherWay()
    {
        Assert.Equal("4", Result<int>.Success(4).Match(x => x.ToString(), error => error.Message));
        Assert.Equal("Bad input.", Result<int>.Failure(Bad, [Careful]).Match(x => x.ToString(), error => error.Message));
        KernelAssert.Throws<ArgumentNullException>(() => Result<int>.Success(4).Match(null!, error => ""));
        KernelAssert.Throws<ArgumentNullException>(() => Result<int>.Success(4).Match(x => "", null!));
    }

    [Fact]
    public void QuerySyntaxChainsAndStopsAtTheFirstFailure()
    {
        // Select and SelectMany are Map and Bind under LINQ's names, so a chain of operations reads as a query
        var both = from a in Result<int>.Success(4, [Careful])
                   from b in Half(a)
                   select a + b;
        Assert.Equal(6.0, both.Value);
        Assert.Equal<Diagnostic>([Careful], both.Diagnostics);

        bool selected = false;
        double Selected(int a, double b)
        {
            selected = true;
            return a + b;
        }
        var failed = from a in Result<int>.Success(3)
                     from b in Half(a)
                     select Selected(a, b);
        Assert.False(selected);
        Assert.Same(Bad, failed.Error);

        var mapped = from a in Result<int>.Success(4) select a * 2;
        Assert.Equal(8, mapped.Value);
    }

    [Fact]
    public void A_failure_can_carry_what_was_made()
    {
        var invalid = Result<int>.Invalid(7, Bad, [Careful]);
        Assert.True(invalid.IsFailure);
        Assert.Same(Bad, invalid.Error);
        Assert.Equal<Diagnostic>([Careful, Bad], invalid.Diagnostics);
        Assert.ThrowsAny<InvalidOperationException>(() => invalid.Value);
        Assert.False(invalid.TryGetValue(out int value));
        Assert.Equal(0, value);
        Assert.Equal(3, invalid.GetValueOrDefault(3));
        Assert.True(invalid.TryGetInvalid(out int carried));
        Assert.Equal(7, carried);
        KernelAssert.Throws<ArgumentException>(() => Result<int>.Invalid(7, Careful));

        Assert.True(Result<int>.Invalid(7, [Careful, Bad]).TryGetInvalid(out carried));
        Assert.Equal(7, carried);
        KernelAssert.Throws<ArgumentException>(() => Result<int>.Invalid(7, [Careful]));
    }

    [Fact]
    public void Only_a_failure_that_says_so_carries_anything()
    {
        Assert.False(Result<int>.Success(4).TryGetInvalid(out _));
        Assert.False(Result<int>.Failure(Bad).TryGetInvalid(out _));
        Assert.False(default(Result<int>).TryGetInvalid(out _));
    }

    [Fact]
    public void The_combinators_do_not_pass_on_what_a_failure_carries()
    {
        var invalid = Result<int>.Invalid(7, Bad);
        Assert.False(invalid.Map(x => x + 1).TryGetInvalid(out _));
        Assert.False(invalid.Bind(x => Result<int>.Success(x)).TryGetInvalid(out _));
        Assert.Same(Bad, invalid.Map(x => x + 1).Error);
        Assert.Equal("kerf.invalid-result", DiagnosticCode.InvalidResult.Value);
    }
}
