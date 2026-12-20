// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

// Cancellation.Within's scopes keep nothing once ended (decision 97501; review 1 of lane TIM).

using System.Runtime.CompilerServices;

namespace Kerf.Kernel.Foundation.Tests.Results;

public class WithinScopeTests
{
    // Opens and ends scopes under the token in force, keeping only weak references to their limits' sources
    [MethodImpl(MethodImplOptions.NoInlining)]
    private static WeakReference[] Opened(int count)
    {
        var sources = new WeakReference[count];
        for (int i = 0; i < count; i++)
        {
            using Cancellation.Scope scope = Cancellation.Within(TimeSpan.FromMinutes(5));
            sources[i] = new WeakReference(scope.LimitSourceForTests ?? throw new InvalidOperationException("no limit"));
        }
        return sources;
    }

    [Fact]
    public void A_limit_under_a_long_lived_token_is_let_go_once_its_scope_ends()
    {
        // Each scope's source is joined to the token outside it, a registration on that token; it stayed there after the
        // scope ended (about 253 B a scope: 48 MB for 200,000 under an application's token). Measured on the scopes' own
        // sources, not the process's memory, so tests running beside it can't move it
        using var application = new CancellationTokenSource();
        WeakReference[] sources;
        using (Cancellation.Use(application.Token))
        {
            sources = Opened(1000);
            GC.Collect();
            GC.WaitForPendingFinalizers();
            GC.Collect();
            Assert.Equal(0, sources.Count(s => s.IsAlive));
        }
        Assert.False(application.IsCancellationRequested);
    }

    [Fact]
    public void A_limit_with_no_token_outside_is_let_go_too()
    {
        WeakReference[] sources = Opened(1000);
        GC.Collect();
        GC.WaitForPendingFinalizers();
        GC.Collect();
        Assert.Equal(0, sources.Count(s => s.IsAlive));
    }
}
