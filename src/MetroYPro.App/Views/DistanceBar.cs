using System.Globalization;
using Avalonia;
using Avalonia.Controls;
using Avalonia.Media;
using MetroYPro.Core;

namespace MetroYPro.App.Views;

/// <summary>
/// Striscia verticale della distanza di scansione, come in Revo Metro: in alto lontano, in basso vicino;
/// verde = bene, giallo = al limite, rosso = troppo vicino / lontano. Accanto, la distribuzione delle profondita'
/// dei punti laser (una campana che sale e scende con la distanza), media nel tempo: non salta da un fotogramma all'altro.
/// </summary>
public sealed class DistanceBar : Control
{
    // ends of the bar and its zones (mm): those of the connected scanner model (ScannerModels.Distances)
    double Min = 150, Max = 450;
    double TooClose = 200, CloseOk = 250, FarOk = 350, TooFar = 400;

    const double BinMm = 2.5;
    int Bins = 120;
    const double Blend = 0.3;                           // peso del fotogramma nuovo nella media
    const double SigmaBins = 3;                         // sfocatura gaussiana (7,5 mm)

    double[] _hist = new double[120];
    readonly double[] _kernel;
    double _center = double.NaN;                        // distanza mostrata (mm), media nel tempo
    DateTime _seen = DateTime.MinValue;

    static readonly IBrush Red = new SolidColorBrush(Color.FromRgb(200, 60, 55));
    static readonly IBrush Yellow = new SolidColorBrush(Color.FromRgb(214, 170, 50));
    static readonly IBrush Green = new SolidColorBrush(Color.FromRgb(47, 182, 124));
    static readonly IBrush Muted = new SolidColorBrush(Color.FromRgb(154, 160, 174));
    static readonly IBrush CurveFill = new SolidColorBrush(Color.FromArgb(70, 255, 255, 255));
    static readonly IPen CurvePen = new Pen(Brushes.White, 1.5);

    public DistanceBar()
    {
        Width = 110;
        int r = (int)(SigmaBins * 3);
        _kernel = new double[2 * r + 1];
        for (int i = -r; i <= r; i++)
            _kernel[i + r] = Math.Exp(-0.5 * i * i / (SigmaBins * SigmaBins));
    }

    /// <summary>Range and zones of the connected scanner model.</summary>
    public void SetDistances(ScanDistances d)
    {
        (Min, Max, TooClose, CloseOk, FarOk, TooFar) = (d.Min, d.Max, d.TooClose, d.CloseOk, d.FarOk, d.TooFar);
        Bins = (int)((Max - Min) / BinMm);
        _hist = new double[Bins];
        _center = double.NaN;
        _seen = DateTime.MinValue;
        InvalidateVisual();
    }

    /// <summary>Profondita' (mm) dei punti laser del fotogramma appena elaborato.</summary>
    public void Push(float[] depths)
    {
        if (depths.Length == 0)
            return;
        var raw = new double[Bins];
        foreach (float d in depths)
            raw[Math.Clamp((int)((d - Min) / BinMm), 0, Bins - 1)]++;
        // sfocatura e normalizzazione (picco = 1): conta la forma, non quanti punti ci sono
        var sm = new double[Bins];
        int r = _kernel.Length / 2;
        double peak = 0;
        for (int i = 0; i < Bins; i++)
        {
            double s = 0;
            for (int k = -r; k <= r; k++)
                if (i + k >= 0 && i + k < Bins)
                    s += raw[i + k] * _kernel[k + r];
            sm[i] = s;
            peak = Math.Max(peak, s);
        }
        bool wasEmpty = (DateTime.UtcNow - _seen).TotalSeconds > 1.5;
        for (int i = 0; i < Bins; i++)
            _hist[i] = wasEmpty ? sm[i] / peak : (1 - Blend) * _hist[i] + Blend * sm[i] / peak;

        double c = Centre();
        _center = wasEmpty || double.IsNaN(_center) ? c : 0.8 * _center + 0.2 * c;
        _seen = DateTime.UtcNow;
        InvalidateVisual();
    }

    /// <summary>Ogni tanto senza dati: la curva svanisce.</summary>
    public void Tick()
    {
        if ((DateTime.UtcNow - _seen).TotalSeconds < 0.4)
            return;
        bool any = false;
        for (int i = 0; i < Bins; i++)
        {
            _hist[i] *= 0.8;
            any |= _hist[i] > 0.01;
        }
        if (!any && !double.IsNaN(_center))
            _center = double.NaN;
        InvalidateVisual();
    }

    public void Clear()
    {
        Array.Clear(_hist);
        _center = double.NaN;
        _seen = DateTime.MinValue;
        InvalidateVisual();
    }

    /// <summary>Baricentro della parte alta della campana (sopra meta' del picco).</summary>
    double Centre()
    {
        double peak = _hist.Max();
        if (peak <= 0)
            return double.NaN;
        double s = 0, w = 0;
        for (int i = 0; i < Bins; i++)
            if (_hist[i] >= 0.5 * peak)
            {
                s += _hist[i] * (Min + (i + 0.5) * BinMm);
                w += _hist[i];
            }
        return s / w;
    }

    string Verdict(double mm) =>
        double.IsNaN(mm) ? "—" :
        mm < TooClose ? "Too close" :
        mm < CloseOk ? "Close" :
        mm <= FarOk ? "Good" :
        mm <= TooFar ? "Far" : "Too far";

    static IBrush VerdictBrush(string v) => v == "Good" ? Green : v.StartsWith("Too") ? Red : Yellow;

    double Y(double mm, Rect bar) => bar.Bottom - (Math.Clamp(mm, Min, Max) - Min) / (Max - Min) * bar.Height;

    public override void Render(DrawingContext ctx)
    {
        var b = new Rect(Bounds.Size);
        var bar = new Rect(8, 62, 10, Math.Max(40, b.Height - 86));
        void Zone(double from, double to, IBrush br) =>
            ctx.FillRectangle(br, new Rect(bar.X, Y(to, bar), bar.Width, Y(from, bar) - Y(to, bar)));
        Zone(Min, TooClose, Red);
        Zone(TooClose, CloseOk, Yellow);
        Zone(CloseOk, FarOk, Green);
        Zone(FarOk, TooFar, Yellow);
        Zone(TooFar, Max, Red);

        // lettura in alto, ferma: niente testo che insegue la curva
        string v = Verdict(_center);
        Text(ctx, double.IsNaN(_center) ? "— cm" : (_center / 10).ToString("0", CultureInfo.InvariantCulture) + " cm",
            8, 4, 18, double.IsNaN(_center) ? Muted : Brushes.White);
        Text(ctx, v, 8, 30, 11, double.IsNaN(_center) ? Muted : VerdictBrush(v));
        Text(ctx, "far", 6, bar.Y - 14, 9, Muted);
        Text(ctx, "near", 6, bar.Bottom + 2, 9, Muted);

        // campana: ascissa = quanti punti a quella distanza
        double x0 = bar.Right + 3, w = b.Width - x0 - 6;
        if (w < 10 || _hist.All(h => h < 0.01))
            return;
        var g = new StreamGeometry();
        using (var c = g.Open())
        {
            c.BeginFigure(new Point(x0, Y(Min + Bins * BinMm, bar)), true);
            for (int i = Bins - 1; i >= 0; i--)
                c.LineTo(new Point(x0 + _hist[i] * w, Y(Min + (i + 0.5) * BinMm, bar)));
            c.LineTo(new Point(x0, Y(Min, bar)));
            c.EndFigure(true);
        }
        ctx.DrawGeometry(CurveFill, null, g);
        var line = new StreamGeometry();
        using (var c = line.Open())
        {
            c.BeginFigure(new Point(x0 + _hist[Bins - 1] * w, Y(Min + (Bins - 0.5) * BinMm, bar)), false);
            for (int i = Bins - 2; i >= 0; i--)
                c.LineTo(new Point(x0 + _hist[i] * w, Y(Min + (i + 0.5) * BinMm, bar)));
            c.EndFigure(false);
        }
        ctx.DrawGeometry(null, CurvePen, line);
        if (!double.IsNaN(_center))
        {
            double y = Y(_center, bar);
            ctx.FillRectangle(Brushes.White, new Rect(bar.X - 3, y - 1, bar.Width + 6, 2));
        }
    }

    static void Text(DrawingContext ctx, string s, double x, double y, double size, IBrush brush)
    {
        var ft = new FormattedText(s, CultureInfo.CurrentCulture, FlowDirection.LeftToRight, Typeface.Default, size, brush);
        ctx.DrawText(ft, new Point(x, y));
    }
}
