// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).
//
// resultscan: a Roslyn analyzer for after a lane's recipe (a1bk-lane.py, unit A1b-K review 1). A member that returned a
// value now returns Result<T>, and the build passes wherever the result is used as an object: boxed, compared, formatted,
// discarded or made from a value. Each such use is RSCAN1, a warning the build lists; none is an error. A tool, never a
// reference of the product's projects: scan.sh adds it to one build only. See ../README.md.

using System.Collections.Immutable;
using System.Linq;
using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.Diagnostics;
using Microsoft.CodeAnalysis.Operations;

namespace Kerf.Tools.ResultScan;

/// <summary>Reports a <c>Kerf.Result</c> used as a plain value (RSCAN1).</summary>
[DiagnosticAnalyzer(LanguageNames.CSharp)]
public sealed class ResultScanAnalyzer : DiagnosticAnalyzer
{
    private static readonly DiagnosticDescriptor Rule = new("RSCAN1", "Result used as a plain value", "{0}", "Review",
        DiagnosticSeverity.Warning, isEnabledByDefault: true);

    // Generic methods whose type argument being a Result is suspect: asserts, equality, ordering, keys, sums
    private static readonly ImmutableHashSet<string> Suspect = ImmutableHashSet.Create(
        "OrderBy", "OrderByDescending", "ThenBy", "ThenByDescending", "Max", "Min", "MaxBy", "MinBy", "Distinct", "DistinctBy",
        "GroupBy", "ToDictionary", "ToHashSet", "Contains", "IndexOf", "Sum", "Average", "ToLookup", "Order", "OrderDescending",
        "Equals", "SequenceEqual", "Except", "Intersect", "Union", "Join");

    /// <inheritdoc/>
    public override ImmutableArray<DiagnosticDescriptor> SupportedDiagnostics => ImmutableArray.Create(Rule);

    private static bool IsResult(ITypeSymbol? type) =>
        type is INamedTypeSymbol named && named.Name == "Result" && named.ContainingNamespace?.ToDisplayString() == "Kerf";

    /// <inheritdoc/>
    public override void Initialize(AnalysisContext context)
    {
        context.ConfigureGeneratedCodeAnalysis(GeneratedCodeAnalysisFlags.None);
        context.EnableConcurrentExecution();
        context.RegisterOperationAction(Conversion, OperationKind.Conversion);
        context.RegisterOperationAction(a =>
        {
            var part = (IInterpolationOperation)a.Operation;
            if (IsResult(part.Expression.Type))
            {
                a.ReportDiagnostic(Diagnostic.Create(Rule, part.Syntax.GetLocation(), "interpolated"));
            }
        }, OperationKind.Interpolation);
        context.RegisterOperationAction(Invocation, OperationKind.Invocation);
        context.RegisterOperationAction(a =>
        {
            var binary = (IBinaryOperation)a.Operation;
            if (IsResult(binary.LeftOperand.Type) || IsResult(binary.RightOperand.Type))
            {
                a.ReportDiagnostic(Diagnostic.Create(Rule, binary.Syntax.GetLocation(), "binary operator on a Result"));
            }
        }, OperationKind.Binary);
        context.RegisterOperationAction(a =>
        {
            // A Result-returning call whose value is discarded: an Action lambda, an expression statement
            var statement = (IExpressionStatementOperation)a.Operation;
            if (statement.Operation is IInvocationOperation call && IsResult(call.Type))
            {
                a.ReportDiagnostic(Diagnostic.Create(Rule, statement.Syntax.GetLocation(), $"result of {call.TargetMethod.Name} discarded"));
            }
        }, OperationKind.ExpressionStatement);
    }

    private static void Conversion(OperationAnalysisContext a)
    {
        var conversion = (IConversionOperation)a.Operation;
        ITypeSymbol? from = conversion.Operand.Type, to = conversion.Type;
        if (IsResult(from) && to is not null && !IsResult(to)
            && (to.SpecialType is SpecialType.System_Object or SpecialType.System_ValueType || to.TypeKind == TypeKind.Interface))
        {
            a.ReportDiagnostic(Diagnostic.Create(Rule, conversion.Syntax.GetLocation(), $"boxed to {to.ToDisplayString()}"));
        }

        // A value made a Result where the type argument was inferred as one: Assert.Equal(value, result)
        if (conversion.IsImplicit && IsResult(to) && from is not null && !IsResult(from)
            && conversion.Parent is IArgumentOperation { Parent: IInvocationOperation call } && call.TargetMethod.IsGenericMethod
            && call.TargetMethod.TypeArguments.Any(IsResult))
        {
            a.ReportDiagnostic(Diagnostic.Create(Rule, conversion.Syntax.GetLocation(),
                $"value made a Result for {call.TargetMethod.ContainingType.Name}.{call.TargetMethod.Name}"));
        }
    }

    private static void Invocation(OperationAnalysisContext a)
    {
        var call = (IInvocationOperation)a.Operation;
        IMethodSymbol method = call.TargetMethod;
        if (IsResult(call.Instance?.Type) && method.Name is "ToString" or "Equals" or "GetHashCode")
        {
            a.ReportDiagnostic(Diagnostic.Create(Rule, call.Syntax.GetLocation(), $"Result.{method.Name}"));
        }

        if (method.IsGenericMethod && method.TypeArguments.Any(IsResult)
            && (method.ContainingType.Name == "Assert" || Suspect.Contains(method.Name)))
        {
            a.ReportDiagnostic(Diagnostic.Create(Rule, call.Syntax.GetLocation(),
                $"{method.ContainingType.Name}.{method.Name}<{string.Join(",", method.TypeArguments.Select(t => t.ToDisplayString()))}>"));
        }
    }
}
