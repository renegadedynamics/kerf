// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Offsets.Bisectors;

/// <summary>
/// For tests (decision 83306): while a scope is open, the execution flow's bisectors of two curves are OCCT 8.0.1's where it
/// takes one for empty by rounding, or sends the half-line that stands in for it to the other side of a corner, so that the
/// native recordings that meet these can be compared bit for bit. The setting flows as <c>NativeSampledRoots</c>'s does (an
/// <see cref="AsyncLocal{T}"/>), so tests running in parallel don't affect each other. Never opened outside a test.
/// </summary>
internal static class NativeBisectors
{
    private static readonly AsyncLocal<bool> Native = new();

    /// <summary>Whether a scope is open on this flow.</summary>
    internal static bool IsNative => Native.Value;

    /// <summary>Opens a scope of OCCT 8.0.1's behavior; dispose it to restore the previous setting.</summary>
    internal static IDisposable Scope()
    {
        bool previous = Native.Value;
        Native.Value = true;
        return new NativeScope(previous);
    }

    private sealed class NativeScope(bool previous) : IDisposable
    {
        private bool _isDisposed;

        public void Dispose()
        {
            if (!_isDisposed)
            {
                Native.Value = previous;
                _isDisposed = true;
            }
        }
    }
}
