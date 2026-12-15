using System.Text.Json;

namespace MetroYPro.Core;

/// <summary>
/// I 34 piani laser (17+17, Cross Lines) in coordinate della camera sinistra rettificata (mm):
/// n·p + d = 0. Ricavati dalla taratura su tavola con marker (calib/laser_planes.json).
/// </summary>
public sealed class LaserPlanes
{
    public V3[] Normals { get; }
    public double[] D { get; }
    public int Count => D.Length;

    public LaserPlanes(string jsonPath)
    {
        using var doc = JsonDocument.Parse(File.ReadAllText(jsonPath));
        var planes = doc.RootElement.GetProperty("planes").EnumerateArray().ToList();
        Normals = planes.Select(p =>
        {
            var n = p.GetProperty("n").EnumerateArray().Select(e => e.GetDouble()).ToArray();
            return new V3(n[0], n[1], n[2]);
        }).ToArray();
        D = planes.Select(p => p.GetProperty("d").GetDouble()).ToArray();

        // correzione facoltativa della profondita' per pixel (i laser non sono piani perfetti)
        _corr = new double[Count][];
        if (doc.RootElement.TryGetProperty("depth_correction", out var dc) && Environment.GetEnvironmentVariable("METRO_NO_CURVE") != "1")
        {
            _degree = dc.GetProperty("degree").GetInt32();
            foreach (var kv in dc.GetProperty("coefficients").EnumerateObject())
                _corr[int.Parse(kv.Name)] = kv.Value.EnumerateArray().Select(e => e.GetDouble()).ToArray();
        }
    }

    readonly double[]?[] _corr;
    readonly int _degree;

    /// <summary>Correzione (mm) da sommare alla profondita' del piano k al raggio (u, v): polinomio u^i v^j.</summary>
    public double Correction(int k, double u, double v)
    {
        if (_corr[k] is not { } c)
            return 0;
        double s = 0;
        int n = 0;
        double ui = 1;
        for (int i = 0; i <= _degree; i++, ui *= u)
        {
            double vj = 1;
            for (int j = 0; j <= _degree - i; j++, vj *= v)
                s += c[n++] * ui * vj;
        }
        return s;
    }

    /// <summary>Profondita' Z del punto del piano k sul raggio (u, v, 1) della camera sinistra.</summary>
    public double DepthOnRay(int k, double u, double v)
    {
        var n = Normals[k];
        double den = n.X * u + n.Y * v + n.Z;
        return Math.Abs(den) < 1e-9 ? double.NaN : -D[k] / den + Correction(k, u, v);
    }
}
