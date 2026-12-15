// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf;
using Xunit;

/// <summary>
/// Asserts a precondition Kerf checked and the caller broke: an exception that is .NET's <typeparamref name="T"/> to a caller
/// (Kerf's own type derived from exactly it: the kernel's or a layer's) and that <see cref="Diagnostic.Whose"/> says is
/// <see cref="Whose.Caller"/> (decision 91052). The layers' tests use it where xUnit's <c>Assert.Throws</c> would ask for
/// .NET's exact type; KernelAssert is the kernel's own form.
/// </summary>
internal static class KerfAssert
{
    /// <summary>The caller's broken precondition, as .NET's <typeparamref name="T"/>, that <paramref name="call"/> throws.</summary>
    public static T Throws<T>(Action call) where T : ArgumentException => Callers<T>(Record.Exception(call));

    /// <inheritdoc cref="Throws{T}(Action)"/>
    public static T Throws<T>(Func<object?> call) where T : ArgumentException => Callers<T>(Record.Exception(call));

    private static T Callers<T>(Exception? thrown) where T : ArgumentException
    {
        Assert.NotNull(thrown);
        Assert.True(Diagnostic.Whose(thrown) == Whose.Caller, $"{thrown.GetType()} isn't Kerf's checked precondition: {thrown.Message}");
        Assert.Equal(typeof(T), thrown.GetType().BaseType);
        return (T)thrown;
    }
}
