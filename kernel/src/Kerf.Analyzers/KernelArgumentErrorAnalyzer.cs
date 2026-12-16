// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Microsoft.CodeAnalysis;
using Microsoft.CodeAnalysis.Diagnostics;
using Microsoft.CodeAnalysis.Operations;

namespace Kerf.Analyzers;

/// <summary>
/// Reports an argument exception Kerf makes as .NET's own type: in the kernel, a <c>new</c> of <c>ArgumentException</c> or
/// a type derived from it that isn't the kernel's (<c>Kerf.Engine.Foundation.IKernelArgumentError</c>), and a call of
/// .NET's throw helpers on those types (<c>ArgumentNullException.ThrowIfNull</c>,
/// <c>ArgumentOutOfRangeException.ThrowIfNegative</c>…); in the layers over it (Kerf.Modeling, Kerf.Sketching), the same
/// against the layers' own types (<c>Kerf.Layers.ILayerArgumentError</c>, decision 91052).
/// </summary>
/// <remarks>
/// The modelling layer tells the kernel's refusal of a value from its own misuse by the exception's type (decision 2028).
/// It once did by the assembly of the frame that threw, which the JIT's inlining changes once a call is hot, so the same
/// input gave a different exception: a kernel argument exception of .NET's type would bring that back. The kernel's own
/// types (<c>KernelArgumentException</c>, <c>KernelArgumentOutOfRangeException</c>, <c>KernelArgumentNullException</c>)
/// have the same constructors and throw helpers, and are exempt, as is the code inside them, which copies .NET's messages.
/// The layers' (<c>LayerArgumentException</c> and its two kin, one source compiled into each) are how
/// <c>Diagnostic.Whose</c> says a layer's argument exception is the caller's (<c>Whose.Caller</c>), so a layer's argument
/// exception of .NET's type would be read as no one's.
/// </remarks>
[DiagnosticAnalyzer(LanguageNames.CSharp)]
public sealed class KernelArgumentErrorAnalyzer : DiagnosticAnalyzer
{
    public const string DiagnosticId = "KERF0004";

    private static readonly DiagnosticDescriptor Rule = new(
        DiagnosticId,
        "Kernel argument exception of .NET's type",
        "'{0}' is .NET's argument exception; Kerf throws its own, {2}Argument{1}, so Diagnostic.Whose can tell the caller's broken precondition by its type",
        "Correctness",
        DiagnosticSeverity.Error,
        isEnabledByDefault: true,
        description: "Every argument exception Kerf makes is one of its own three types (the kernel's or the layers'), which Diagnostic.Whose tells by type (decisions 2028 and 91052).");

    private const string MarkerName = "Kerf.Engine.Foundation.IKernelArgumentError";
    private const string LayerMarkerName = "Kerf.Layers.ILayerArgumentError";

    public override ImmutableArray<DiagnosticDescriptor> SupportedDiagnostics => ImmutableArray.Create(Rule);

    public override void Initialize(AnalysisContext context)
    {
        context.ConfigureGeneratedCodeAnalysis(GeneratedCodeAnalysisFlags.None);
        context.EnableConcurrentExecution();
        context.RegisterCompilationStartAction(start =>
        {
            INamedTypeSymbol? argument = start.Compilation.GetTypeByMetadataName("System.ArgumentException");
            string? name = start.Compilation.AssemblyName;
            bool layer = IsLayerAssembly(name);
            if (argument is null || !IsKernelAssembly(name) && !layer)
            {
                return;
            }

            string prefix = layer ? "Layer" : "Kernel";
            start.RegisterOperationAction(c => AnalyzeCreation(c, argument, prefix), OperationKind.ObjectCreation);
            start.RegisterOperationAction(c => AnalyzeInvocation(c, argument, prefix), OperationKind.Invocation);
        });
    }

    private static void AnalyzeCreation(OperationAnalysisContext context, INamedTypeSymbol argument, string prefix)
    {
        var creation = (IObjectCreationOperation)context.Operation;
        if (creation.Type is INamedTypeSymbol type && IsForeignArgumentError(type, argument) && !InsideKernelType(context))
        {
            context.ReportDiagnostic(Diagnostic.Create(Rule, creation.Syntax.GetLocation(), type.Name, Suffix(type), prefix));
        }
    }

    private static void AnalyzeInvocation(OperationAnalysisContext context, INamedTypeSymbol argument, string prefix)
    {
        var invocation = (IInvocationOperation)context.Operation;
        INamedTypeSymbol type = invocation.TargetMethod.ContainingType;
        if (invocation.TargetMethod.IsStatic && invocation.TargetMethod.Name.StartsWith("ThrowIf", System.StringComparison.Ordinal)
            && IsForeignArgumentError(type, argument) && !InsideKernelType(context))
        {
            context.ReportDiagnostic(Diagnostic.Create(Rule, invocation.Syntax.GetLocation(), type.Name + "." + invocation.TargetMethod.Name, Suffix(type), prefix));
        }
    }

    // The kernel's own assemblies (Kerf.Kernel.Foundation and the rest): not the kernel's tests, tools and benchmarks,
    // which the analyzer reaches too
    private static bool IsKernelAssembly(string? name)
        => name is not null && name.StartsWith("Kerf.Kernel.", System.StringComparison.Ordinal)
           && !name.EndsWith(".Tests", System.StringComparison.Ordinal)
           && name is not ("Kerf.Kernel.DrawLite" or "Kerf.Kernel.Benchmarks");

    // The layers over the kernel, whose argument exceptions are the caller's broken preconditions too (decision 91052)
    private static bool IsLayerAssembly(string? name) => name is "Kerf.Modeling" or "Kerf.Sketching";

    // ArgumentException or a type derived from it, not marked as Kerf's
    private static bool IsForeignArgumentError(INamedTypeSymbol type, INamedTypeSymbol argument)
    {
        bool derived = false;
        for (INamedTypeSymbol? current = type; current is not null; current = current.BaseType)
        {
            if (SymbolEqualityComparer.Default.Equals(current, argument))
            {
                derived = true;
                break;
            }
        }

        return derived && !IsKernelType(type);
    }

    private static bool IsKernelType(INamedTypeSymbol type)
    {
        foreach (INamedTypeSymbol implemented in type.AllInterfaces)
        {
            if (implemented.ToDisplayString() is MarkerName or LayerMarkerName)
            {
                return true;
            }
        }

        return false;
    }

    // Kerf's types make .NET's exceptions to copy their messages
    private static bool InsideKernelType(OperationAnalysisContext context)
    {
        for (INamedTypeSymbol? type = context.ContainingSymbol.ContainingType; type is not null; type = type.ContainingType)
        {
            if (IsKernelType(type))
            {
                return true;
            }
        }

        return false;
    }

    // The kernel's type to use instead: KernelArgumentException for ArgumentException, and so on
    private static string Suffix(INamedTypeSymbol type) => type.Name switch
    {
        "ArgumentOutOfRangeException" => "OutOfRangeException",
        "ArgumentNullException" => "NullException",
        _ => "Exception",
    };
}
