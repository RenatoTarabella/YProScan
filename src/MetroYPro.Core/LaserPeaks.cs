using System.Numerics;
using System.Runtime.CompilerServices;
using System.Runtime.Intrinsics;
using OpenCvSharp;

namespace MetroYPro.Core;

/// <summary>Un punto di linea laser trovato su una riga dell'immagine rettificata (x al subpixel).</summary>
public readonly record struct Peak(int Y, float X, byte Value);

/// <summary>
/// Trova i centri delle linee laser riga per riga: massimi stretti e chiari.
/// I marker (macchie tonde larghe) si scartano perche' restano chiari anche a qualche pixel di distanza.
/// </summary>
public static class LaserPeaks
{
    /// <summary>Centro della linea: baricentro su 7 px (vero) o parabola su 3 px (falso, di serie: misurati uguali sul rotolo).</summary>
    public static bool Centroid { get; set; } = Environment.GetEnvironmentVariable("METRO_PEAK") == "baricentro";

    /// <summary>Soglie del picco (prova: METRO_PEAK_MIN, METRO_PEAK_CONTRAST).</summary>
    public static int MinValue { get; set; } = int.TryParse(Environment.GetEnvironmentVariable("METRO_PEAK_MIN"), out int pm) ? pm : 40;
    public static int MinContrast { get; set; } = int.TryParse(Environment.GetEnvironmentVariable("METRO_PEAK_CONTRAST"), out int pc) ? pc : 18;

    /// <summary>
    /// Soglie per il tipo di oggetto: su Dark le linee sul nero escono deboli (luminosita' 20-40) e con 40/18 si
    /// perdevano; 25/12 sulla Canon nera: punti sull'oggetto da 248 mila a 520 mila, stesso aggancio. Le variabili
    /// d'ambiente, se ci sono, vincono.
    /// glossyDark ("Dark glossy / flat faces"): 14/4. Sulle facce piatte di un oggetto nero lucido la linea torna
    /// indietro solo di sbieco e resta sotto 25/12 (maniglia del 28/12/2026, 013151: facce piatte coperte dall'81 al
    /// 92%, dettagli dal 42 al 71%). Soglie cosi' basse lasciano passare anche il rumore: vanno SEMPRE insieme a
    /// <see cref="ScanSession.GlossyDarkWindows"/> momenti di conferma (con 3 la nuvola si riempie di punti sparsi);
    /// per questo si accendono solo da <see cref="FrameProcessor.ForObject"/>, con la sessione fatta da
    /// <see cref="ScanSession.ForGlossyDark"/>.
    /// </summary>
    public static void ForObject(bool dark, bool glossyDark = false)
    {
        MinValue = int.TryParse(Environment.GetEnvironmentVariable("METRO_PEAK_MIN"), out int pm) ? pm : glossyDark ? GlossyDarkMinValue : dark ? 25 : 40;
        MinContrast = int.TryParse(Environment.GetEnvironmentVariable("METRO_PEAK_CONTRAST"), out int pc) ? pc : glossyDark ? GlossyDarkMinContrast : dark ? 12 : 18;
    }

    public const int GlossyDarkMinValue = 14, GlossyDarkMinContrast = 4;

    public static List<Peak> Find(Mat rectified, int minValue = -1, int minContrast = -1, int halfWidth = 6)
    {
        Peak[]? buf = null;
        int n = FindInto(rectified, ref buf, minValue, minContrast, halfWidth);
        var list = new List<Peak>(n);
        list.AddRange(buf.AsSpan(0, n));
        return list;
    }

    /// <summary>
    /// Come <see cref="Find"/>, ma i punti finiscono in <paramref name="buf"/> (che cresce se serve e si riusa da un
    /// fotogramma all'altro: niente memoria nuova a ogni fotogramma). Torna quanti sono. Stessi punti, stesso ordine
    /// (riga per riga, x crescente).
    /// La riga si guarda 32 pixel alla volta (16 senza AVX2): quasi tutti i pixel non sono un massimo e si scartano
    /// insieme; il centro al subpixel si calcola solo per quelli che restano, con gli stessi conti di prima.
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public static unsafe int FindInto(Mat rectified, ref Peak[]? buf, int minValue = -1, int minContrast = -1, int halfWidth = 6)
    {
        if (minValue < 0) minValue = MinValue;
        if (minContrast < 0) minContrast = MinContrast;
        using var blur = new Mat();
        Cv2.GaussianBlur(rectified, blur, new Size(5, 5), 1.0);
        buf ??= new Peak[32768];
        int n = 0;
        int w = blur.Cols, rows = blur.Rows;
        bool centroid = Centroid;
        int x0 = halfWidth + 1, x1 = w - halfWidth - 1;                 // x0 <= x < x1
        // il confronto a blocchi vale con soglie da byte e contrasto positivo (sempre, salvo prove strane)
        bool simd = Vector128.IsHardwareAccelerated && minValue is >= 0 and <= 255 && minContrast is >= 1 and <= 255 && halfWidth >= 1;
        var minV256 = Vector256.Create((byte)Math.Clamp(minValue, 0, 255));
        var minC256 = Vector256.Create((byte)Math.Clamp(minContrast, 0, 255));
        var minV128 = minV256.GetLower();
        var minC128 = minC256.GetLower();

        for (int y = 0; y < rows; y++)
        {
            byte* row = (byte*)blur.Ptr(y);
            int x = x0;
            if (n + w > buf.Length)
                Array.Resize(ref buf, Math.Max(2 * buf.Length, n + w));
            if (simd && Vector256.IsHardwareAccelerated)
            {
                for (; x + 32 <= x1; x += 32)
                {
                    var v = Vector256.Load(row + x);
                    var ok = Vector256.Equals(Vector256.Max(v, minV256), v)
                        & Vector256.Equals(Vector256.Max(v, Vector256.Load(row + x - 1)), v)
                        & ~Vector256.Equals(Vector256.Min(v, Vector256.Load(row + x + 1)), v);
                    if (ok == Vector256<byte>.Zero)
                        continue;
                    var da = Vector256.SubtractSaturate(v, Vector256.Load(row + x - halfWidth));
                    var db = Vector256.SubtractSaturate(v, Vector256.Load(row + x + halfWidth));
                    ok &= Vector256.Equals(Vector256.Max(da, minC256), da) & Vector256.Equals(Vector256.Max(db, minC256), db);
                    for (uint bits = ok.ExtractMostSignificantBits(); bits != 0; bits &= bits - 1)
                        buf[n++] = Center(row, x + BitOperations.TrailingZeroCount(bits), y, halfWidth, centroid);
                }
            }
            else if (simd)
            {
                for (; x + 16 <= x1; x += 16)
                {
                    var v = Vector128.Load(row + x);
                    var ok = Vector128.Equals(Vector128.Max(v, minV128), v)
                        & Vector128.Equals(Vector128.Max(v, Vector128.Load(row + x - 1)), v)
                        & ~Vector128.Equals(Vector128.Min(v, Vector128.Load(row + x + 1)), v);
                    if (ok == Vector128<byte>.Zero)
                        continue;
                    var da = Vector128.SubtractSaturate(v, Vector128.Load(row + x - halfWidth));
                    var db = Vector128.SubtractSaturate(v, Vector128.Load(row + x + halfWidth));
                    ok &= Vector128.Equals(Vector128.Max(da, minC128), da) & Vector128.Equals(Vector128.Max(db, minC128), db);
                    for (uint bits = ok.ExtractMostSignificantBits(); bits != 0; bits &= bits - 1)
                        buf[n++] = Center(row, x + BitOperations.TrailingZeroCount(bits), y, halfWidth, centroid);
                }
            }
            for (; x < x1; x++)
            {
                byte v = row[x];
                if (v < minValue || v < row[x - 1] || v <= row[x + 1])
                    continue;
                // stretto: a halfWidth px da entrambi i lati l'immagine e' gia' scura
                if (v - row[x - halfWidth] < minContrast || v - row[x + halfWidth] < minContrast)
                    continue;
                buf[n++] = Center(row, x, y, halfWidth, centroid);
            }
        }
        return n;
    }

    /// <summary>Il punto del massimo in x della riga, col centro al subpixel.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    static unsafe Peak Center(byte* row, int x, int y, int halfWidth, bool centroid)
    {
        byte v = row[x];
        double dx;
        if (centroid)
        {
            // baricentro su 7 pixel sopra il fondo locale
            double bg = Math.Min(row[x - halfWidth], row[x + halfWidth]), sw = 0, sx = 0;
            for (int k = -3; k <= 3; k++)
            {
                double wgt = Math.Max(0, row[x + k] - bg);
                sw += wgt;
                sx += wgt * k;
            }
            dx = sw > 0 ? sx / sw : 0;
        }
        else
        {
            double a = row[x - 1], b = v, c = row[x + 1];
            double den = a - 2 * b + c;
            dx = den < 0 ? 0.5 * (a - c) / den : 0;
        }
        return new Peak(y, (float)(x + dx), v);
    }
}
