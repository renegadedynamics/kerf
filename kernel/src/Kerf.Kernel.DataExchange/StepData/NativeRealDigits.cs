// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Exchange.Step.Data;

/// <summary>
/// For tests (decision 83019): while a scope is open, the execution flow's STEP writers write a real of 100,000 or more in
/// 13 digits, as OCCT 8.0.1 does, so that the native recordings of files with such coordinates can be compared bit for bit.
/// The setting flows as <c>NativeHealingAtPoles</c>'s does (an <see cref="AsyncLocal{T}"/>), so tests running in parallel
/// don't affect each other. Never opened outside a test.
/// </summary>
internal static class NativeRealDigits
{
    private static readonly AsyncLocal<bool> Native = new();

    /// <summary>Whether a scope is open on this flow.</summary>
    internal static bool IsNative => Native.Value;

    /// <summary>Opens a scope of OCCT 8.0.1's behaviour; dispose it to restore the previous setting.</summary>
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
