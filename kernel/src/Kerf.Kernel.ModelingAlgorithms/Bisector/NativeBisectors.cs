// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Offsets.Bisectors;

/// <summary>
/// Decision 83306: while a scope is open, the execution flow's bisectors of two curves are OCCT 8.0.1's where it
/// takes one for empty by rounding, or sends the half-line that stands in for it to the other side of a corner, so that the
/// native recordings that meet these can be compared bit for bit. The setting flows as <c>NativeSampledRoots</c>'s does (an
/// <see cref="AsyncLocal{T}"/>), so flows running in parallel don't affect each other. <see cref="Scope"/> is for tests alone;
/// <see cref="HalfLines"/> is also an offset's second try (<c>OffsetWire.Perform</c>).
/// </summary>
internal static class NativeBisectors
{
    private static readonly AsyncLocal<bool> Native = new();
    private static readonly AsyncLocal<bool> Kept = new();

    /// <summary>Whether a scope is open on this flow.</summary>
    internal static bool IsNative => Native.Value;

    /// <summary>Whether the half-lines go OCCT's way on this flow.</summary>
    internal static bool KeepsHalfLines => Native.Value || Kept.Value;

    /// <summary>Opens a scope of OCCT 8.0.1's behavior; dispose it to restore the previous setting.</summary>
    internal static IDisposable Scope() => new NativeScope(Native);

    /// <summary>Opens a scope of OCCT 8.0.1's half-lines alone; dispose it to restore the previous setting.</summary>
    internal static IDisposable HalfLines() => new NativeScope(Kept);

    private sealed class NativeScope : IDisposable
    {
        private readonly AsyncLocal<bool> _setting;
        private readonly bool _previous;
        private bool _isDisposed;

        public NativeScope(AsyncLocal<bool> setting)
        {
            (_setting, _previous) = (setting, setting.Value);
            setting.Value = true;
        }

        public void Dispose()
        {
            if (!_isDisposed)
            {
                _setting.Value = _previous;
                _isDisposed = true;
            }
        }
    }
}
