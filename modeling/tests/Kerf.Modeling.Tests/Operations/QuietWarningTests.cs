// What builds but is likely not what was meant is said, and ordinary models are not (GitHub issues 122 to 128, kernel
// decisions 83502 to 83511).
using Kerf.Construction;
using Kerf.Exchange;
using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public partial class QuietWarningTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    private static void Says<T>(DiagnosticCode code, Result<T> made)
    {
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Single(made.Diagnostics, d => d.Code == code);
    }

    private static T Quiet<T>(Result<T> made)
    {
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Empty(made.Diagnostics.Where(d => d.Severity != Severity.Info || d.Code.Value is "modeling.spline-end-stops" or "modeling.loft-surface-closed"));
        return made.Value;
    }

    private static void Fails<T>(DiagnosticCode code, Result<T> made)
    {
        Assert.False(made.IsSuccess);
        Assert.Equal(code, made.Error!.Code);
    }
}
