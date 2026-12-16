// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

// One source, compiled into Kerf.Modeling and (linked) into Kerf.Sketching, so each layer has its own copy of these
// internal types: Diagnostic.Whose tells them by their exact names and assemblies (decision 91052).

using System.Diagnostics;
using System.Diagnostics.CodeAnalysis;
using System.Numerics;
using System.Runtime.CompilerServices;

namespace Kerf.Layers;

/// <summary>
/// An argument a layer over the kernel (Kerf.Modeling, Kerf.Sketching) refused, the caller's broken precondition: the mark
/// its three argument exceptions carry, as the kernel's carry <c>IKernelArgumentError</c>. Every argument exception the
/// layers' sources make is one of these (KERF0004 reports .NET's own), so <c>Diagnostic.Whose</c> says
/// <c>Whose.Caller</c> of it, in a trimmed or ahead-of-time build alike.
/// </summary>
/// <remarks>
/// Each is .NET's type of that name underneath, with the same message, parameter name and value, so a caller catching
/// <see cref="ArgumentException"/>, <see cref="ArgumentOutOfRangeException"/> or <see cref="ArgumentNullException"/>
/// catches it as before; only a test of the exact type (<c>e.GetType() == typeof(ArgumentException)</c>) sees the change.
/// </remarks>
internal interface ILayerArgumentError
{
}

/// <summary>A layer's <see cref="ArgumentException"/> (<see cref="ILayerArgumentError"/>).</summary>
internal sealed class LayerArgumentException : ArgumentException, ILayerArgumentError
{
    public LayerArgumentException()
    {
    }

    public LayerArgumentException(string? message) : base(message)
    {
    }

    public LayerArgumentException(string? message, Exception? innerException) : base(message, innerException)
    {
    }

    public LayerArgumentException(string? message, string? paramName) : base(message, paramName)
    {
    }

    public LayerArgumentException(string? message, string? paramName, Exception? innerException) : base(message, paramName, innerException)
    {
    }
}

/// <summary>A layer's <see cref="ArgumentOutOfRangeException"/> (<see cref="ILayerArgumentError"/>).</summary>
internal sealed class LayerArgumentOutOfRangeException : ArgumentOutOfRangeException, ILayerArgumentError
{
    private readonly string? _message;

    public LayerArgumentOutOfRangeException()
    {
    }

    public LayerArgumentOutOfRangeException(string? paramName) : base(paramName)
    {
    }

    public LayerArgumentOutOfRangeException(string? paramName, string? message) : base(paramName, message)
    {
    }

    public LayerArgumentOutOfRangeException(string? message, Exception? innerException) : base(message, innerException)
    {
    }

    public LayerArgumentOutOfRangeException(string? paramName, object? actualValue, string? message) : base(paramName, actualValue, message)
    {
    }

    private LayerArgumentOutOfRangeException(ArgumentOutOfRangeException copied) : base(copied.ParamName, copied.ActualValue, null) => _message = copied.Message;

    /// <inheritdoc/>
    public override string Message => _message ?? base.Message;

    /// <summary>As <see cref="ArgumentOutOfRangeException.ThrowIfNegative{T}"/>, throwing the layer's exception.</summary>
    public static new void ThrowIfNegative<T>(T value, [CallerArgumentExpression(nameof(value))] string? paramName = null)
        where T : INumberBase<T>
    {
        if (T.IsNegative(value))
            Copied(() => ArgumentOutOfRangeException.ThrowIfNegative(value, paramName));
    }

    /// <summary>As <see cref="ArgumentOutOfRangeException.ThrowIfNegativeOrZero{T}"/>, throwing the layer's exception.</summary>
    public static new void ThrowIfNegativeOrZero<T>(T value, [CallerArgumentExpression(nameof(value))] string? paramName = null)
        where T : INumberBase<T>
    {
        if (T.IsNegative(value) || T.IsZero(value))
            Copied(() => ArgumentOutOfRangeException.ThrowIfNegativeOrZero(value, paramName));
    }

    /// <summary>As <see cref="ArgumentOutOfRangeException.ThrowIfZero{T}"/>, throwing the layer's exception.</summary>
    public static new void ThrowIfZero<T>(T value, [CallerArgumentExpression(nameof(value))] string? paramName = null)
        where T : INumberBase<T>
    {
        if (T.IsZero(value))
            Copied(() => ArgumentOutOfRangeException.ThrowIfZero(value, paramName));
    }

    /// <summary>As <see cref="ArgumentOutOfRangeException.ThrowIfGreaterThan{T}"/>, throwing the layer's exception.</summary>
    public static new void ThrowIfGreaterThan<T>(T value, T other, [CallerArgumentExpression(nameof(value))] string? paramName = null)
        where T : IComparable<T>
    {
        if (value.CompareTo(other) > 0)
            Copied(() => ArgumentOutOfRangeException.ThrowIfGreaterThan(value, other, paramName));
    }

    /// <summary>As <see cref="ArgumentOutOfRangeException.ThrowIfGreaterThanOrEqual{T}"/>, throwing the layer's exception.</summary>
    public static new void ThrowIfGreaterThanOrEqual<T>(T value, T other, [CallerArgumentExpression(nameof(value))] string? paramName = null)
        where T : IComparable<T>
    {
        if (value.CompareTo(other) >= 0)
            Copied(() => ArgumentOutOfRangeException.ThrowIfGreaterThanOrEqual(value, other, paramName));
    }

    /// <summary>As <see cref="ArgumentOutOfRangeException.ThrowIfLessThan{T}"/>, throwing the layer's exception.</summary>
    public static new void ThrowIfLessThan<T>(T value, T other, [CallerArgumentExpression(nameof(value))] string? paramName = null)
        where T : IComparable<T>
    {
        if (value.CompareTo(other) < 0)
            Copied(() => ArgumentOutOfRangeException.ThrowIfLessThan(value, other, paramName));
    }

    /// <summary>As <see cref="ArgumentOutOfRangeException.ThrowIfLessThanOrEqual{T}"/>, throwing the layer's exception.</summary>
    public static new void ThrowIfLessThanOrEqual<T>(T value, T other, [CallerArgumentExpression(nameof(value))] string? paramName = null)
        where T : IComparable<T>
    {
        if (value.CompareTo(other) <= 0)
            Copied(() => ArgumentOutOfRangeException.ThrowIfLessThanOrEqual(value, other, paramName));
    }

    // The throw path runs .NET's own check, which fails, for its message, and throws the layer's copy of what it threw
    [DoesNotReturn, MethodImpl(MethodImplOptions.NoInlining)]
    private static void Copied(Action check)
    {
        try
        {
            check();
        }
        catch (ArgumentOutOfRangeException e)
        {
            throw new LayerArgumentOutOfRangeException(e);
        }
        throw new LayerFaultException("The check was to throw and didn't.");
    }
}

/// <summary>A layer's <see cref="ArgumentNullException"/> (<see cref="ILayerArgumentError"/>).</summary>
internal sealed class LayerArgumentNullException : ArgumentNullException, ILayerArgumentError
{
    public LayerArgumentNullException()
    {
    }

    public LayerArgumentNullException(string? paramName) : base(paramName)
    {
    }

    public LayerArgumentNullException(string? paramName, string? message) : base(paramName, message)
    {
    }

    public LayerArgumentNullException(string? message, Exception? innerException) : base(message, innerException)
    {
    }

    /// <summary>As <see cref="ArgumentNullException.ThrowIfNull(object?, string?)"/>, throwing the layer's exception.</summary>
    public static new void ThrowIfNull([NotNull] object? argument, [CallerArgumentExpression(nameof(argument))] string? paramName = null)
    {
        if (argument is null)
            Null(paramName);
    }

    [DoesNotReturn, MethodImpl(MethodImplOptions.NoInlining)]
    private static void Null(string? paramName) => throw new LayerArgumentNullException(paramName);
}

/// <summary>
/// A layer's broken internal invariant: a case its own code rules out was met (a switch's default over a closed set,
/// a value an earlier check refused). Kerf's bug, never the caller's: <c>Diagnostic.Whose</c> says <c>Whose.Bug</c> of it,
/// telling it by its exact name and assembly as it tells the argument types (decision 91062). An
/// <see cref="InvalidOperationException"/> underneath, as .NET's <see cref="UnreachableException"/> is (sealed, so not
/// its base), so a caller catching an <see cref="InvalidOperationException"/> catches it.
/// </summary>
internal sealed class LayerFaultException : InvalidOperationException
{
    public LayerFaultException()
    {
    }

    public LayerFaultException(string? message) : base(message)
    {
    }

    public LayerFaultException(string? message, Exception? innerException) : base(message, innerException)
    {
    }
}
