// Port of: src/FoundationClasses/TKMath/CSLib/CSLib_DerivativeStatus.hxx
// Open CASCADE Technology V8_0_1 (b8f597c6). Copyright (c) 1991-1999 Matra Datavision; 1999-2026 OPEN CASCADE SAS.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Engine.Geometry;

/// <summary>The result of computing a surface normal from the first derivatives D1U and D1V.</summary>
internal enum DerivativeStatus
{
    /// <summary>Normal computed successfully.</summary>
    Done,
    /// <summary>D1U has null length: ||D1U|| &lt;= Resolution.</summary>
    D1uIsNull,
    /// <summary>D1V has null length: ||D1V|| &lt;= Resolution.</summary>
    D1vIsNull,
    /// <summary>Both derivatives are null.</summary>
    D1IsNull,
    /// <summary>D1U is negligible: ||D1U|| / ||D1V|| &lt;= RealEpsilon.</summary>
    D1uD1vRatioIsNull,
    /// <summary>D1V is negligible: ||D1V|| / ||D1U|| &lt;= RealEpsilon.</summary>
    D1vD1uRatioIsNull,
    /// <summary>D1U and D1V are parallel.</summary>
    D1uIsParallelD1v,
}
