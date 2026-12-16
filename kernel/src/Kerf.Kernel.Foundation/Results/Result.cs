// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Diagnostics.CodeAnalysis;

namespace Kerf;

/// <summary>
/// The result of an operation that can fail in a way the caller should expect (a fillet that can't be built, a file
/// that can't be read): a value, or the error that stopped it, with any warnings either way (phase10-plan.md 2.5).
/// Misuse, such as a null argument, throws .NET's exceptions instead, and cancellation throws
/// <see cref="OperationCanceledException"/>.
/// </summary>
/// <remarks>
/// <para>
/// <c>default(Result&lt;T&gt;)</c> is a failure whose error has the code <see cref="DiagnosticCode.UninitializedResult"/>.
/// </para>
/// <para>
/// A failure is read, not caught: check <see cref="IsSuccess"/>, or use <see cref="TryGetValue"/>, <see cref="Match{TOut}"/>,
/// <see cref="GetValueOrDefault"/> or the combinators (<see cref="Map{TOut}"/>, <see cref="Bind{TOut}"/>, and
/// <see cref="Select{TOut}"/> and <see cref="SelectMany{TNext, TOut}"/> for LINQ's query syntax), which carry a failure
/// through untouched. Reading <see cref="Value"/> of a failure is a programmer's error, as reading a null
/// <see cref="Nullable{T}"/>'s is: it throws <see cref="InvalidOperationException"/> (unit 10M3).
/// </para>
/// <para>
/// A failure may carry what the operation made when that isn't valid (<see cref="Invalid(T, Diagnostic, ImmutableArray{Diagnostic})"/>,
/// <c>kerf.invalid-result</c>): no operation reports success for an invalid result, and a caller who wants to look at it asks
/// for it with <see cref="TryGetInvalid"/>. It stays a failure in every other way: <see cref="Value"/> throws, and the
/// combinators don't pass it on.
/// </para>
/// </remarks>
public readonly struct Result<T>
{
    private readonly T _value;
    private readonly ImmutableArray<Diagnostic> _diagnostics;
    private readonly bool _carriesInvalid;

    private Result(bool isSuccess, T value, ImmutableArray<Diagnostic> diagnostics, bool carriesInvalid = false)
    {
        IsSuccess = isSuccess;
        _value = value;
        _diagnostics = diagnostics;
        _carriesInvalid = carriesInvalid;
    }

    /// <summary>Whether the operation succeeded.</summary>
    public bool IsSuccess { get; }

    /// <summary>Whether the operation failed.</summary>
    public bool IsFailure => !IsSuccess;

    /// <summary>
    /// The value of a success. Check <see cref="IsSuccess"/> first, or use <see cref="TryGetValue"/>,
    /// <see cref="Match{TOut}"/> or the combinators: a failure has no value.
    /// </summary>
    /// <exception cref="InvalidOperationException">
    /// The operation failed (a programmer's error); the message gives the first error's code and message. The exception
    /// carries the result's diagnostics, so <see cref="Diagnostic.Whose(Exception)"/> reads it as its error says:
    /// <see cref="Whose.Refusal"/>, or <see cref="Whose.Bug"/> for <c>kerf.engine-fault</c>; a default result's is
    /// <see cref="Whose.NotKerfs"/>. A failed result the caller made itself is read as its own error says, too.
    /// </exception>
    public T Value => IsSuccess ? _value : throw Diagnostic.NoValue(Diagnostics);

    /// <summary>The warnings, and on failure the error (or errors).</summary>
    public ImmutableArray<Diagnostic> Diagnostics => _diagnostics.IsDefault ? [Diagnostic.DefaultResult] : _diagnostics;

    /// <summary>The first error, or null on success.</summary>
    public Diagnostic? Error => IsSuccess ? null : Diagnostic.FirstError(Diagnostics);

    /// <summary>The value, if the operation succeeded.</summary>
    public bool TryGetValue([MaybeNullWhen(false)] out T value)
    {
        value = IsSuccess ? _value : default;
        return IsSuccess;
    }

    /// <summary>
    /// What a failed operation made that isn't valid, if it kept it (<see cref="Invalid(T, Diagnostic, ImmutableArray{Diagnostic})"/>):
    /// to look at, to draw or to repair, not to build on. <see cref="Error"/> says what's wrong with it.
    /// </summary>
    public bool TryGetInvalid([MaybeNullWhen(false)] out T invalid)
    {
        invalid = _carriesInvalid ? _value : default;
        return _carriesInvalid;
    }

    /// <summary>The value, or <paramref name="fallback"/> if the operation failed.</summary>
    public T GetValueOrDefault(T fallback) => IsSuccess ? _value : fallback;

    /// <summary>The value passed through <paramref name="map"/>, keeping the warnings; a failure stays one.</summary>
    public Result<TOut> Map<TOut>(Func<T, TOut> map)
    {
        KernelArgumentNullException.ThrowIfNull(map);
        return IsSuccess ? new(true, map(_value), _diagnostics) : Result<TOut>.Carry(Diagnostics);
    }

    /// <summary>
    /// The result of <paramref name="next"/> on the value, with this result's warnings before its own; a failure stays
    /// one, and <paramref name="next"/> isn't called.
    /// </summary>
    public Result<TOut> Bind<TOut>(Func<T, Result<TOut>> next)
    {
        KernelArgumentNullException.ThrowIfNull(next);
        if (!IsSuccess)
            return Result<TOut>.Carry(Diagnostics);
        var then = next(_value);
        return _diagnostics.IsEmpty ? then : then.After(_diagnostics);
    }

    /// <summary>
    /// <paramref name="success"/> of the value, or <paramref name="failure"/> of the first error: one value either way,
    /// as a cell shows a shape or an error.
    /// </summary>
    public TOut Match<TOut>(Func<T, TOut> success, Func<Diagnostic, TOut> failure)
    {
        KernelArgumentNullException.ThrowIfNull(success);
        KernelArgumentNullException.ThrowIfNull(failure);
        return IsSuccess ? success(_value) : failure(Error!);
    }

    /// <summary><see cref="Map{TOut}"/> under LINQ's name, for query syntax (<c>from part in … select …</c>).</summary>
    public Result<TOut> Select<TOut>(Func<T, TOut> selector) => Map(selector);

    /// <summary>
    /// <see cref="Bind{TOut}"/> then <see cref="Map{TOut}"/>, for query syntax with several <c>from</c> clauses:
    /// <c>from box in Fillet(…) from part in box.Subtract(hole) select part</c>. The first failure stops the query.
    /// </summary>
    public Result<TOut> SelectMany<TNext, TOut>(Func<T, Result<TNext>> next, Func<T, TNext, TOut> selector)
    {
        KernelArgumentNullException.ThrowIfNull(next);
        KernelArgumentNullException.ThrowIfNull(selector);
        return Bind(value => next(value).Map(nextValue => selector(value, nextValue)));
    }

    /// <summary>A success, with any warnings.</summary>
    /// <exception cref="ArgumentException">A diagnostic in <paramref name="warnings"/> is an error.</exception>
    public static Result<T> Success(T value, ImmutableArray<Diagnostic> warnings = default) =>
        new(true, value, Diagnostic.Check(warnings, success: true));

    /// <summary>A failure, with any warnings met before it.</summary>
    /// <exception cref="ArgumentException"><paramref name="error"/> isn't an error.</exception>
    public static Result<T> Failure(Diagnostic error, ImmutableArray<Diagnostic> warnings = default)
    {
        KernelArgumentNullException.ThrowIfNull(error);
        if (!error.IsError)
            throw new KernelArgumentException($"A failure needs an error, not a {error.Severity}", nameof(error));
        return new(false, default!, [.. Diagnostic.Check(warnings, success: true), error]);
    }

    /// <summary>A failure with several diagnostics, at least one of them an error.</summary>
    /// <exception cref="ArgumentException">None of <paramref name="diagnostics"/> is an error.</exception>
    public static Result<T> Failure(ImmutableArray<Diagnostic> diagnostics) =>
        new(false, default!, Diagnostic.Check(diagnostics, success: false));

    /// <summary>
    /// A failure that carries what the operation made, which isn't valid, for <see cref="TryGetInvalid"/>, with any
    /// warnings met before it.
    /// </summary>
    /// <exception cref="ArgumentException"><paramref name="error"/> isn't an error.</exception>
    public static Result<T> Invalid(T invalid, Diagnostic error, ImmutableArray<Diagnostic> warnings = default)
    {
        KernelArgumentNullException.ThrowIfNull(error);
        if (!error.IsError)
            throw new KernelArgumentException($"A failure needs an error, not a {error.Severity}", nameof(error));
        return new(false, invalid, [.. Diagnostic.Check(warnings, success: true), error], carriesInvalid: true);
    }

    /// <summary>A failure with several diagnostics, at least one of them an error, that carries what the operation made.</summary>
    /// <exception cref="ArgumentException">None of <paramref name="diagnostics"/> is an error.</exception>
    public static Result<T> Invalid(T invalid, ImmutableArray<Diagnostic> diagnostics) =>
        new(false, invalid, Diagnostic.Check(diagnostics, success: false), carriesInvalid: true);

    /// <summary>A success holding <paramref name="value"/>.</summary>
    public static implicit operator Result<T>(T value) => new(true, value, []);

    /// <summary>The value or the error, for debugging.</summary>
    public override string ToString() => IsSuccess ? $"Success: {_value}" : $"Failure: {Error}";

    // A failure's diagnostics carried into a result of another type (already checked)
    internal static Result<T> Carry(ImmutableArray<Diagnostic> diagnostics) => new(false, default!, diagnostics);

    /// <summary>
    /// The same result with <paramref name="warning"/> among its diagnostics: where one of the same code is there already
    /// (an operation run inside another warns of the same approximation as the outer does, decision 2797), the worse of
    /// the two, by its <c>largest</c> over its <c>tolerance</c> (one without <c>largest</c>, unproved, the worst), kept in
    /// its place; nothing for a failure that carries nothing for the warning to be about.
    /// </summary>
    internal Result<T> WithWarning(Diagnostic warning)
    {
        if (!IsSuccess && !_carriesInvalid)
        {
            return this;
        }

        ImmutableArray<Diagnostic> diagnostics = Diagnostics;
        int same = -1;
        for (int i = 0; i < diagnostics.Length && same < 0; i++)
        {
            if (diagnostics[i].Code == warning.Code && !diagnostics[i].IsError)
            {
                same = i;
            }
        }
        if (same >= 0)
        {
            return Severity(warning) > Severity(diagnostics[same])
                ? new(IsSuccess, _value, diagnostics.SetItem(same, warning), _carriesInvalid)
                : this;
        }
        return new(IsSuccess, _value, IsSuccess ? [.. diagnostics, warning] : [warning, .. diagnostics], _carriesInvalid);

        // how far past its tolerance a warning says the result may be
        static double Severity(Diagnostic d) =>
            !d.TryGetValue("largest", out double largest) ? double.PositiveInfinity
            : d.TryGetValue("tolerance", out double tolerance) && tolerance > 0 ? largest / tolerance : largest;
    }

    // This result with earlier warnings before its own diagnostics
    private Result<T> After(ImmutableArray<Diagnostic> warnings) => new(IsSuccess, _value, [.. warnings, .. Diagnostics], _carriesInvalid);
}

/// <summary>
/// The result of an operation that returns nothing but can fail as callers should expect (a writer): success, or the
/// error that stopped it, with any warnings either way. <c>default(Result)</c> is a failure, as for
/// <see cref="Result{T}"/>.
/// </summary>
public readonly struct Result
{
    private readonly ImmutableArray<Diagnostic> _diagnostics;

    private Result(bool isSuccess, ImmutableArray<Diagnostic> diagnostics)
    {
        IsSuccess = isSuccess;
        _diagnostics = diagnostics;
    }

    /// <summary>Whether the operation succeeded.</summary>
    public bool IsSuccess { get; }

    /// <summary>Whether the operation failed.</summary>
    public bool IsFailure => !IsSuccess;

    /// <summary>The warnings, and on failure the error (or errors).</summary>
    public ImmutableArray<Diagnostic> Diagnostics => _diagnostics.IsDefault ? [Diagnostic.DefaultResult] : _diagnostics;

    /// <summary>The first error, or null on success.</summary>
    public Diagnostic? Error => IsSuccess ? null : Diagnostic.FirstError(Diagnostics);

    /// <summary><paramref name="success"/>, or <paramref name="failure"/> of the first error.</summary>
    public TOut Match<TOut>(Func<TOut> success, Func<Diagnostic, TOut> failure)
    {
        KernelArgumentNullException.ThrowIfNull(success);
        KernelArgumentNullException.ThrowIfNull(failure);
        return IsSuccess ? success() : failure(Error!);
    }

    /// <summary>The value <paramref name="next"/> gives after a success, keeping the warnings; a failure stays one.</summary>
    public Result<T> Map<T>(Func<T> next)
    {
        KernelArgumentNullException.ThrowIfNull(next);
        return IsSuccess ? Result<T>.Success(next(), _diagnostics) : Result<T>.Carry(Diagnostics);
    }

    /// <summary>The result of <paramref name="next"/> after a success, with this result's warnings before its own.</summary>
    public Result Bind(Func<Result> next)
    {
        KernelArgumentNullException.ThrowIfNull(next);
        if (!IsSuccess)
            return this;
        var then = next();
        return _diagnostics.IsEmpty ? then : new(then.IsSuccess, [.. _diagnostics, .. then.Diagnostics]);
    }

    /// <summary>A success, with any warnings.</summary>
    /// <exception cref="ArgumentException">A diagnostic in <paramref name="warnings"/> is an error.</exception>
    public static Result Success(ImmutableArray<Diagnostic> warnings = default) =>
        new(true, Diagnostic.Check(warnings, success: true));

    /// <summary>A failure, with any warnings met before it.</summary>
    /// <exception cref="ArgumentException"><paramref name="error"/> isn't an error.</exception>
    public static Result Failure(Diagnostic error, ImmutableArray<Diagnostic> warnings = default)
    {
        KernelArgumentNullException.ThrowIfNull(error);
        if (!error.IsError)
            throw new KernelArgumentException($"A failure needs an error, not a {error.Severity}", nameof(error));
        return new(false, [.. Diagnostic.Check(warnings, success: true), error]);
    }

    /// <summary>A failure with several diagnostics, at least one of them an error.</summary>
    /// <exception cref="ArgumentException">None of <paramref name="diagnostics"/> is an error.</exception>
    public static Result Failure(ImmutableArray<Diagnostic> diagnostics) =>
        new(false, Diagnostic.Check(diagnostics, success: false));

    /// <summary>Success or the error, for debugging.</summary>
    public override string ToString() => IsSuccess ? "Success" : $"Failure: {Error}";
}
