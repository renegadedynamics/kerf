// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.CompilerServices;

namespace Kerf.Kernel.Oracle.Tests;

/// <summary>
/// Decision 90223: the oracle tests compare the port with native OCCT, so they run OCCT's algorithms at every
/// degree. Above degree 14 the port's default is the stable path (decisions 90220 and 90221), which departs from OCCT
/// by OCCT's own error there (1e-11 and up: three Bezier evaluation tests at degrees
/// 15 to 25); the exact tests in Kerf.Kernel.ModelingData.Tests judge it.
/// </summary>
internal static class OcctPath
{
    [ModuleInitializer]
    internal static void Follow() => global::Kerf.Engine.Geometry.Splines.BSplCLib.FollowOcctAtEveryDegree();
}
