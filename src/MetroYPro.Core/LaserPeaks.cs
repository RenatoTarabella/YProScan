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
    /// POP 4: 25/12 for every object type. Its images have a black level of 16, and on a Normal scan of a dark
    /// controller 97% of the peaks at 30-40 (and 80% at 25-30) lay on continuous laser lines; with 40/18 the dark
    /// surfaces were lost (docs/pop4/wifi-streams.md).
    /// </summary>
    public static void ForObject(bool dark, ScannerModel model = ScannerModel.MetroYPro)
    {
        bool low = dark || model == ScannerModel.Pop4;
        MinValue = int.TryParse(Environment.GetEnvironmentVariable("METRO_PEAK_MIN"), out int pm) ? pm : low ? 25 : 40;
        MinContrast = int.TryParse(Environment.GetEnvironmentVariable("METRO_PEAK_CONTRAST"), out int pc) ? pc : low ? 12 : 18;
    }

    public static List<Peak> Find(Mat rectified, int minValue = -1, int minContrast = -1, int halfWidth = 6)
    {
        if (minValue < 0) minValue = MinValue;
        if (minContrast < 0) minContrast = MinContrast;
        using var blur = new Mat();
        Cv2.GaussianBlur(rectified, blur, new Size(5, 5), 1.0);
        var list = new List<Peak>();
        int w = blur.Cols;
        var row = new byte[w];

        for (int y = 0; y < blur.Rows; y++)
        {
            System.Runtime.InteropServices.Marshal.Copy(blur.Ptr(y), row, 0, w);
            for (int x = halfWidth + 1; x < w - halfWidth - 1; x++)
            {
                byte v = row[x];
                if (v < minValue || v < row[x - 1] || v <= row[x + 1])
                    continue;
                // stretto: a halfWidth px da entrambi i lati l'immagine e' gia' scura
                if (v - row[x - halfWidth] < minContrast || v - row[x + halfWidth] < minContrast)
                    continue;
                double dx;
                if (Centroid)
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
                list.Add(new Peak(y, (float)(x + dx), v));
            }
        }
        return list;
    }
}
