// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.CompilerServices;
using Kerf.Offsets;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepOffset;

internal static class FacesThroughBudget
{
    // A move of 4 s alone took over 20 with the whole suite beside it: the tests ask what is made, not how fast (decision 88304)
    [ModuleInitializer]
    internal static void Widen() => MovedThrough.Budget.Most = TimeSpan.FromMinutes(5);
}
