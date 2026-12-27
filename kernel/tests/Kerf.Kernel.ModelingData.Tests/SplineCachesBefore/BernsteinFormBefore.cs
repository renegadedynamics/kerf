// Kerf: a copy, for the tests only, of BernsteinForm.Evaluate as it was before decision 84207.
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Numerics;

namespace Kerf.Engine.Geometry.Splines;

internal static class BernsteinFormBefore
{
    public static void Evaluate(double t, double q, int m, ReadOnlySpan<double> scaledPoles, int width, Span<double> result)
    {
        bool fromTop = Math.Abs(t) <= Math.Abs(q);
        double r, scale;
        if (m == 0)
        {
            r = 0.0;
            scale = 1.0;
        }
        else if (fromTop)
        {
            r = t / q;
            scale = IntPower(q, m);
        }
        else
        {
            r = q / t;
            scale = IntPower(t, m);
        }
        // fromTop: rows m, m - 1, .. 0; else rows 0, 1, .. m
        int first = fromTop ? m * width : 0;
        int step = fromTop ? -width : width;
        int c = 0;
        if (Vector.IsHardwareAccelerated && width >= Vector<double>.Count)
        {
            int vw = Vector<double>.Count;
            var vr = new Vector<double>(r);
            for (; c <= width - vw; c += vw)
            {
                int at = first + c;
                var sum = new Vector<double>(scaledPoles.Slice(at, vw));
                for (int i = 1; i <= m; i++)
                {
                    at += step;
                    sum = sum * vr + new Vector<double>(scaledPoles.Slice(at, vw));
                }
                (sum * scale).CopyTo(result.Slice(c, vw));
            }
        }
        if (width - c == 3)
        {
            int at = first + c;
            double s0 = scaledPoles[at], s1 = scaledPoles[at + 1], s2 = scaledPoles[at + 2];
            for (int i = 1; i <= m; i++)
            {
                at += step;
                s0 = s0 * r + scaledPoles[at];
                s1 = s1 * r + scaledPoles[at + 1];
                s2 = s2 * r + scaledPoles[at + 2];
            }
            result[c] = s0 * scale;
            result[c + 1] = s1 * scale;
            result[c + 2] = s2 * scale;
            return;
        }
        for (; c < width; c++)
        {
            int at = first + c;
            double sum = scaledPoles[at];
            for (int i = 1; i <= m; i++)
            {
                at += step;
                sum = sum * r + scaledPoles[at];
            }
            result[c] = sum * scale;
        }
    }

    private static double IntPower(double x, int n)
    {
        double result = 1.0;
        while (n > 0)
        {
            if ((n & 1) != 0)
            {
                result *= x;
            }
            x *= x;
            n >>= 1;
        }
        return result;
    }
}
