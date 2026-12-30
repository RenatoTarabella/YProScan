using System.Runtime.Intrinsics;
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

        // gli stessi numeri messi in colonna (un vettore per grandezza, lunghezza a multipli di 8) per DepthsOnRay
        PaddedCount = (Count + 7) & ~7;
        _nx = new double[PaddedCount];
        _ny = new double[PaddedCount];
        _nz = new double[PaddedCount];
        _negD = new double[PaddedCount];
        for (int k = 0; k < Count; k++)
        {
            _nx[k] = Normals[k].X;
            _ny[k] = Normals[k].Y;
            _nz[k] = Normals[k].Z;
            _negD[k] = -D[k];
        }
        _terms = (_degree + 1) * (_degree + 2) / 2;
        _coef = new double[_terms * PaddedCount];
        for (int k = 0; k < Count; k++)
            if (_corr[k] is { } c)
                for (int n = 0; n < Math.Min(_terms, c.Length); n++)
                    _coef[n * PaddedCount + k] = c[n];
    }

    /// <summary>Lunghezza dei vettori per <see cref="DepthsOnRay(double, double, Span{double})"/>: il numero dei piani portato a un multiplo di 8.</summary>
    public int PaddedCount { get; }
    readonly double[] _nx, _ny, _nz, _negD, _coef;      // _coef[termine * PaddedCount + piano], 0 dove non c'e' correzione
    readonly int _terms;                                // termini del polinomio: (grado + 1)(grado + 2) / 2

    /// <summary>Vero se <see cref="DepthsOnRay(double, double, Span{double})"/> lavora a blocchi (AVX2 o AVX-512); se no fa un piano alla volta.</summary>
    public static bool Vectorized => Vector256.IsHardwareAccelerated;

    /// <summary>
    /// <see cref="DepthOnRay"/> per tutti i piani insieme sul raggio (u, v): z[k] per k &lt; Count (z lungo almeno
    /// <see cref="PaddedCount"/>; oltre Count c'e' NaN). Stesse operazioni nello stesso ordine di DepthOnRay, fatte su
    /// 8 (AVX-512) o 4 (AVX2) piani alla volta: i risultati sono gli stessi bit per bit (somme e prodotti separati,
    /// niente FMA; un piano senza correzione somma 0 come prima).
    /// </summary>
    public unsafe void DepthsOnRay(double u, double v, Span<double> z)
    {
        int pc = PaddedCount;
        if (z.Length < pc)
            throw new ArgumentException("z troppo corto");
        if (!Vectorized)
        {
            for (int k = 0; k < Count; k++)
                z[k] = DepthOnRay(k, u, v);
            for (int k = Count; k < pc; k++)
                z[k] = double.NaN;
            return;
        }
        fixed (double* nx = _nx, ny = _ny, nz = _nz, nd = _negD, cf = _coef, zp = z)
            Eval(nx, ny, nz, nd, cf, pc, _degree, u, v, zp);
    }

    /// <summary>Alcuni piani scelti (al massimo 8), pronti per <see cref="DepthsOnRay(Selection, double, double, Span{double})"/>.</summary>
    public sealed class Selection
    {
        internal readonly double[] Nx = new double[8], Ny = new double[8], Nz = new double[8], NegD = new double[8];
        internal double[] Coef = [];
        internal int[] Planes = new int[8];
        internal int Count;
    }

    /// <summary>Prepara in <paramref name="sel"/> i piani <paramref name="ks"/> (al massimo 8).</summary>
    public void Select(ReadOnlySpan<int> ks, Selection sel)
    {
        if (sel.Coef.Length < _terms * 8)
            sel.Coef = new double[_terms * 8];
        sel.Count = ks.Length;
        for (int q = 0; q < 8; q++)
        {
            bool on = q < ks.Length;
            int k = on ? ks[q] : 0;
            sel.Planes[q] = k;
            sel.Nx[q] = on ? _nx[k] : 0;
            sel.Ny[q] = on ? _ny[k] : 0;
            sel.Nz[q] = on ? _nz[k] : 0;
            sel.NegD[q] = on ? _negD[k] : 0;
            for (int n = 0; n < _terms; n++)
                sel.Coef[n * 8 + q] = on ? _coef[n * PaddedCount + k] : 0;
        }
    }

    /// <summary>Come <see cref="DepthOnRay"/> per i piani scelti: z[q] e' la profondita' del piano q-esimo della scelta (z lungo almeno 8).</summary>
    public unsafe void DepthsOnRay(Selection sel, double u, double v, Span<double> z)
    {
        if (z.Length < 8)
            throw new ArgumentException("z troppo corto");
        if (!Vectorized)
        {
            for (int q = 0; q < sel.Count; q++)
                z[q] = DepthOnRay(sel.Planes[q], u, v);
            return;
        }
        fixed (double* nx = sel.Nx, ny = sel.Ny, nz = sel.Nz, nd = sel.NegD, cf = sel.Coef, zp = z)
            Eval(nx, ny, nz, nd, cf, 8, _degree, u, v, zp);
    }

    /// <summary>
    /// Il conto vero: pc piani (multiplo di 8) coi numeri in colonna, cf[termine * pc + piano]. I termini vanno
    /// nell'ordine di <see cref="Correction"/> (u^i v^j, i crescente e dentro j crescente), ogni piano fa la sua somma
    /// s = s + (c * u^i) * v^j come li'.
    /// </summary>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveOptimization)]
    static unsafe void Eval(double* nx, double* ny, double* nz, double* nd, double* cf, int pc, int degree, double u, double v, double* z)
    {
        // potenze come in Correction: 1, u, u*u, ... per moltiplicazioni successive
        double* pu = stackalloc double[degree + 1], pv = stackalloc double[degree + 1];
        pu[0] = pv[0] = 1;
        for (int i = 1; i <= degree; i++)
        {
            pu[i] = pu[i - 1] * u;
            pv[i] = pv[i - 1] * v;
        }
        if (Vector512.IsHardwareAccelerated)
        {
                var vu = Vector512.Create(u);
                var vv = Vector512.Create(v);
                var eps = Vector512.Create(1e-9);
                var nan = Vector512.Create(double.NaN);
                int k = 0;
                // tre blocchi di piani alla volta: le tre somme avanzano insieme invece di aspettarsi
                for (; k + 24 <= pc; k += 24)
                {
                    Vector512<double> s0 = Vector512<double>.Zero, s1 = s0, s2 = s0;
                    double* c = cf + k;
                    for (int i = 0; i <= degree; i++)
                    {
                        var a = Vector512.Create(pu[i]);
                        for (int j = 0; j <= degree - i; j++, c += pc)
                        {
                            var b = Vector512.Create(pv[j]);
                            s0 += Vector512.Load(c) * a * b;
                            s1 += Vector512.Load(c + 8) * a * b;
                            s2 += Vector512.Load(c + 16) * a * b;
                        }
                    }
                    var d0 = Vector512.Load(nx + k) * vu + Vector512.Load(ny + k) * vv + Vector512.Load(nz + k);
                    var d1 = Vector512.Load(nx + k + 8) * vu + Vector512.Load(ny + k + 8) * vv + Vector512.Load(nz + k + 8);
                    var d2 = Vector512.Load(nx + k + 16) * vu + Vector512.Load(ny + k + 16) * vv + Vector512.Load(nz + k + 16);
                    Vector512.ConditionalSelect(Vector512.LessThan(Vector512.Abs(d0), eps), nan, Vector512.Load(nd + k) / d0 + s0).Store(z + k);
                    Vector512.ConditionalSelect(Vector512.LessThan(Vector512.Abs(d1), eps), nan, Vector512.Load(nd + k + 8) / d1 + s1).Store(z + k + 8);
                    Vector512.ConditionalSelect(Vector512.LessThan(Vector512.Abs(d2), eps), nan, Vector512.Load(nd + k + 16) / d2 + s2).Store(z + k + 16);
                }
                for (; k < pc; k += 8)
                {
                    var den = Vector512.Load(nx + k) * vu + Vector512.Load(ny + k) * vv + Vector512.Load(nz + k);
                    var s = Vector512<double>.Zero;
                    double* c = cf + k;
                    for (int i = 0; i <= degree; i++)
                    {
                        var a = Vector512.Create(pu[i]);
                        for (int j = 0; j <= degree - i; j++, c += pc)
                            s += Vector512.Load(c) * a * Vector512.Create(pv[j]);
                    }
                    Vector512.ConditionalSelect(Vector512.LessThan(Vector512.Abs(den), eps), nan, Vector512.Load(nd + k) / den + s).Store(z + k);
                }
        }
        else
        {
                var vu = Vector256.Create(u);
                var vv = Vector256.Create(v);
                var eps = Vector256.Create(1e-9);
                var nan = Vector256.Create(double.NaN);
                int k = 0;
                // tre blocchi di piani alla volta: le tre somme avanzano insieme invece di aspettarsi
                for (; k + 12 <= pc; k += 12)
                {
                    Vector256<double> s0 = Vector256<double>.Zero, s1 = s0, s2 = s0;
                    double* c = cf + k;
                    for (int i = 0; i <= degree; i++)
                    {
                        var a = Vector256.Create(pu[i]);
                        for (int j = 0; j <= degree - i; j++, c += pc)
                        {
                            var b = Vector256.Create(pv[j]);
                            s0 += Vector256.Load(c) * a * b;
                            s1 += Vector256.Load(c + 4) * a * b;
                            s2 += Vector256.Load(c + 8) * a * b;
                        }
                    }
                    var d0 = Vector256.Load(nx + k) * vu + Vector256.Load(ny + k) * vv + Vector256.Load(nz + k);
                    var d1 = Vector256.Load(nx + k + 4) * vu + Vector256.Load(ny + k + 4) * vv + Vector256.Load(nz + k + 4);
                    var d2 = Vector256.Load(nx + k + 8) * vu + Vector256.Load(ny + k + 8) * vv + Vector256.Load(nz + k + 8);
                    Vector256.ConditionalSelect(Vector256.LessThan(Vector256.Abs(d0), eps), nan, Vector256.Load(nd + k) / d0 + s0).Store(z + k);
                    Vector256.ConditionalSelect(Vector256.LessThan(Vector256.Abs(d1), eps), nan, Vector256.Load(nd + k + 4) / d1 + s1).Store(z + k + 4);
                    Vector256.ConditionalSelect(Vector256.LessThan(Vector256.Abs(d2), eps), nan, Vector256.Load(nd + k + 8) / d2 + s2).Store(z + k + 8);
                }
                for (; k < pc; k += 4)
                {
                    var den = Vector256.Load(nx + k) * vu + Vector256.Load(ny + k) * vv + Vector256.Load(nz + k);
                    var s = Vector256<double>.Zero;
                    double* c = cf + k;
                    for (int i = 0; i <= degree; i++)
                    {
                        var a = Vector256.Create(pu[i]);
                        for (int j = 0; j <= degree - i; j++, c += pc)
                            s += Vector256.Load(c) * a * Vector256.Create(pv[j]);
                    }
                    Vector256.ConditionalSelect(Vector256.LessThan(Vector256.Abs(den), eps), nan, Vector256.Load(nd + k) / den + s).Store(z + k);
                }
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
