// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Tests.Shared;

namespace Kerf.Engine.GuardProbe
{
    /// <summary>A stand-in engine type, public in this test assembly only, for <c>EngineNamesProbeTests</c>.</summary>
    public class Leaked
    {
    }
}

namespace Kerf.Kernel.PublicApi.Tests.GuardProbe
{
    using Kerf.Engine.GuardProbe;

    public class ByBase : Leaked
    {
    }

    public class ByConstraint<T>
        where T : Leaked
    {
    }

    public static class ByMethod
    {
        public static void Constrained<T>()
            where T : Leaked
        {
        }

        public static IReadOnlyList<Leaked[]> GenericArgument() => [];

        public static void Parameter(in Leaked leaked)
        {
        }
    }
}

namespace Kerf.Kernel.PublicApi.Tests
{
    /// <summary>
    /// <see cref="ApiSurface.EngineNames"/> finds each way a public surface can show an engine type (decision 68001), so
    /// that its empty result on Kerf's assemblies proves something: run on this assembly, it names exactly the probes.
    /// </summary>
    public class EngineNamesProbeTests
    {
        [Fact]
        public void Each_way_of_showing_an_engine_type_is_found()
        {
            string[] found = [.. ApiSurface.EngineNames([typeof(EngineNamesProbeTests).Assembly]).Order(StringComparer.Ordinal)];
            string[] expected =
            [
                "Kerf.Engine.GuardProbe.Leaked: an engine type is public",
                "Kerf.Kernel.PublicApi.Tests.GuardProbe.ByBase: base: Kerf.Engine.GuardProbe.Leaked",
                "Kerf.Kernel.PublicApi.Tests.GuardProbe.ByConstraint`1[T]: constraint: Kerf.Engine.GuardProbe.Leaked",
                "Kerf.Kernel.PublicApi.Tests.GuardProbe.ByMethod.Constrained: Kerf.Engine.GuardProbe.Leaked",
                "Kerf.Kernel.PublicApi.Tests.GuardProbe.ByMethod.GenericArgument: System.Collections.Generic.IReadOnlyList`1[Kerf.Engine.GuardProbe.Leaked[]]",
                "Kerf.Kernel.PublicApi.Tests.GuardProbe.ByMethod.Parameter: Kerf.Engine.GuardProbe.Leaked&",
            ];
            Assert.Equal(expected.Order(StringComparer.Ordinal), found);
        }
    }
}
