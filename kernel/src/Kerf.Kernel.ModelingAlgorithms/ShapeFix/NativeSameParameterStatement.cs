// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Healing.Fixes;

/// <summary>
/// For tests (decision 98101): while a scope is open, the execution flow's <c>EdgeFixer.FixSameParameter</c> states the curves it keeps as OCCT 8.0.1 does, by
/// ShapeAnalysis's 23 even points or BRepLib's figure, not by their measure on every knot span; so that a native recording
/// whose result differs only through the tolerances the healing states (and what the healing's later steps make of them)
/// can be shown to be the same without them. The stray bound stays. The setting flows as <see
/// cref="Kerf.Engine.Healing.Analysis.NativeHealingAtPoles"/>'s does (an <see cref="AsyncLocal{T}"/>), so tests running in
/// parallel don't affect each other. Never opened outside a test.
/// </summary>
internal static class NativeSameParameterStatement
{
    private static readonly AsyncLocal<bool> Native = new();

    /// <summary>Whether a scope is open on this flow.</summary>
    internal static bool IsNative => Native.Value;

    /// <summary>Opens a scope of OCCT 8.0.1's statement; dispose it to restore the previous setting.</summary>
    internal static IDisposable Scope()
    {
        bool previous = Native.Value;
        Native.Value = true;
        return new NativeScope(previous);
    }

    private sealed class NativeScope(bool thePrevious) : IDisposable
    {
        private bool _isDisposed;

        public void Dispose()
        {
            if (!_isDisposed)
            {
                Native.Value = thePrevious;
                _isDisposed = true;
            }
        }
    }
}
