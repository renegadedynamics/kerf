// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Kernel.Foundation.Tests;

/// <summary>
/// A test that compares the port with the Windows C runtime (ucrtbase.dll), which only Windows has. Elsewhere it is
/// skipped, and the runner says so with the reason, rather than passing without having compared anything; on Windows it
/// runs, and can fail, as any other test.
/// </summary>
public sealed class WindowsFactAttribute : FactAttribute
{
    public WindowsFactAttribute()
    {
        if (!OperatingSystem.IsWindows())
        {
            Skip = "compares with the Windows C runtime (ucrtbase.dll), which this platform hasn't";
        }
    }
}
