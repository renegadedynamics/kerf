// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine;

namespace Kerf.Kernel.DrawLite;

/// <summary>
/// A Draw command written as OCCT writes it: <c>int f(Draw_Interpretor&amp; di, int n, const char** a)</c>, with
/// <c>di</c> the result being built and <c>a</c> the words (<c>a[0]</c> the command's name).
/// </summary>
public delegate int DrawCxxCommand(DrawInterpreter theInterpreter, DrawResult di, IReadOnlyList<string> a);

/// <summary>Registers Draw's C++ commands, run as Draw_Interpretor's CommandCmd runs them.</summary>
internal static class DrawCxx
{
    /// <summary>
    /// Registers a command: a non-zero return is a Tcl error whose message is the result built so far; an OCCT
    /// exception becomes "An exception was caught Type: message", as CommandCmd reports it.
    /// </summary>
    public static void Add(DrawInterpreter theInterpreter, string theName, DrawCxxCommand theCommand)
        => theInterpreter.Register(theName, (i, a) =>
        {
            // CommandCmd logs the command's words and then its result, except for dlog and decho (decision 437)
            bool aDoLog = i.DoLog && theName is not ("dlog" or "decho");
            if (aDoLog)
            {
                i.Output.Write(string.Concat(a.Select(w => w + " ")) + "\n");
            }

            var aResult = new DrawResult();
            int aStatus;
            string aText;
            try
            {
                // Kerf: a command runs the engine as OCCT's Draw does, which keeps an approximation past its tolerance
                // without a word; it watches for one (decision 5002), so a fit native keeps isn't refused here
                using InexactFits.Scope fits = InexactFits.Watch();
                aStatus = theCommand(i, aResult, a);
                aText = aResult.ToString();
            }
            catch (Exception aFailure) when (Refusal.IsFailure(aFailure))
            {
                aStatus = 1;
                aText = "An exception was caught " + Print(Refusal.Of(aFailure)!);
            }

            if (aDoLog && aText.Length > 0)
            {
                i.Output.Write(aText + "\n");
            }

            return aStatus == 0 ? aText : throw new DrawException(aText);
        });

    /// <summary>Standard_Failure::Print: the type, then ": " and the message when there is one.</summary>
    public static string Print(FailureException theFailure)
    {
        string aMessage = theFailure.GetMessageString();
        bool aHasMessage = aMessage.Length > 0 && !aMessage.StartsWith("Exception of type '", StringComparison.Ordinal);
        return aHasMessage ? $"{theFailure.OcctType}: {aMessage}" : theFailure.OcctType;
    }
}
