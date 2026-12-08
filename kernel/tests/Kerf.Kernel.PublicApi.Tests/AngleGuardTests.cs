// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Tests.Shared;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Every public angle of the kernel's four assemblies is a <c>Kerf.Geometry.Angle</c> (unit ANG, decision 41006): a number in a public angle's
/// place fails here, by its name or by its documentation's unit, unless kernel/docs/api/angle-guard-allow.txt names it with its reason.
/// </summary>
public class AngleGuardTests
{
    [Fact]
    public void Every_public_angle_is_an_Angle()
    {
        (IReadOnlyList<string> findings, IReadOnlyList<string> stale) = AngleGuard.Check(
            PublicApiBaselineTests.Assemblies(), Path.Combine(ApiSurface.RepositoryRoot(), "kernel", "docs", "api", "angle-guard-allow.txt"));
        Assert.True(findings.Count == 0, "Public angles that are numbers, not Angles (make them Angle, or allow one that isn't an angle with its reason):"
            + Environment.NewLine + string.Join(Environment.NewLine, findings));
        Assert.True(stale.Count == 0, "Allowed numbers that are gone or Angles now (remove them from the allow-list):"
            + Environment.NewLine + string.Join(Environment.NewLine, stale));
    }
}
