using System.Globalization;
using System.Text;
using System.Text.Unicode;

namespace MetroYPro.Core;

/// <summary>
/// Allineamento di due nuvole della stessa cosa senza marker in comune (es. oggetto rigirato):
/// 1. sgrossatura: baricentri e assi principali, 24 orientamenti possibili (assi scambiati e girati);
/// 2. per ciascuno ICP punto-punto su un campione (coppie entro una distanza che si stringe);
/// 3. il migliore (piu' punti sovrapposti) rifinito con ICP piu' fitto.
/// Funziona se le due scansioni si sovrappongono per una buona parte (almeno un terzo).
/// </summary>
public static class CloudAlign
{
    public sealed record Result(Pose Pose, double Rms, double Overlap);

    public static Result Align(float[] src, float[] dst, IProgress<string>? log = null)
    {
        var s = Sample(src, 3.0);
        var d = Sample(dst, 3.0);
        var dGrid = new NearGrid(d, 8.0);
        var (cs, fs) = Frame(s);
        var (cd, fd) = Frame(d);

        int[][] perms = [[0, 1, 2], [0, 2, 1], [1, 0, 2], [1, 2, 0], [2, 0, 1], [2, 1, 0]];
        var starts = new List<Pose>();
        foreach (var p in perms)
            for (int sg = 0; sg < 8; sg++)
            {
                // R = Fd^T * P * Fs con segni: l'asse p[k] di src va sull'asse k di dst
                var r = new double[9];
                double[] sign = [(sg & 1) != 0 ? -1 : 1, (sg & 2) != 0 ? -1 : 1, (sg & 4) != 0 ? -1 : 1];
                for (int i = 0; i < 3; i++)
                    for (int j = 0; j < 3; j++)
                    {
                        double v = 0;
                        for (int k = 0; k < 3; k++)
                            v += fd[k][i] * sign[k] * fs[p[k]][j];
                        r[3 * i + j] = v;
                    }
                if (Det(r) < 0)
                    continue;       // solo rotazioni vere: 24 su 48
                starts.Add(new Pose(r, cd - Rot(r, cs)));
            }
        var results = new Result[starts.Count];
        Parallel.For(0, starts.Count, Par.Options,
            i => results[i] = Icp(s, d, dGrid, starts[i], 15, 8.0, 2.5));
        var best = results.MaxBy(r => r.Overlap)!;
        log?.Report($"alignment: rough overlap {best.Overlap:P0}");
        // rifinitura con campioni piu' fitti
        var s1 = Sample(src, 1.0);
        var d1 = Sample(dst, 1.0);
        var grid1 = new NearGrid(d1, 3.0);
        var fine = Icp(s1, d1, grid1, best.Pose, 30, 3.0, 1.0);
        log?.Report($"alignment: overlap {fine.Overlap:P0}, rms {fine.Rms:0.000} mm");
        return fine;
    }

    /// <summary>
    /// Allineamento a mano: <see cref="Picked"/> e' la posa dalle sole coppie di punti scelte (scarto delle coppie in
    /// <see cref="PickRms"/> e <see cref="PickMax"/>, sovrapposizione delle nuvole in <see cref="PickedScore"/>);
    /// <see cref="Refined"/> e' la stessa dopo l'ICP sulla parte sovrapposta (<see cref="PickRmsRefined"/>: quanto
    /// distano le coppie dopo). <see cref="RefineRejected"/>: l'ICP si e' allontanato dalle coppie o non ha trovato
    /// sovrapposizione, meglio tenere la posa delle coppie.
    /// </summary>
    public sealed record ManualResult(Pose Picked, double PickRms, double PickMax, Result PickedScore, Result Refined,
        double PickRmsRefined, bool RefineRejected)
    {
        /// <summary>La posa consigliata.</summary>
        public Pose Best => RefineRejected ? Picked : Refined.Pose;
    }

    /// <summary>
    /// Allinea src su dst partendo da coppie di punti corrispondenti scelte a mano (almeno 3, non in fila):
    /// posa rigida ai minimi quadrati sulle coppie, poi ICP solo sulla parte sovrapposta (coppie reciproche di punti
    /// vicini, entro una distanza che parte dall'errore delle scelte e si stringe fino a 1 mm; prima punto-punto,
    /// poi punto-piano). Va bene anche con poca sovrapposizione
    /// o con oggetti simmetrici, dove la sgrossatura automatica sbaglia.
    /// </summary>
    public static ManualResult AlignFromPairs(float[] src, float[] dst, IReadOnlyList<V3> srcPicks, IReadOnlyList<V3> dstPicks,
        IProgress<string>? log = null)
    {
        if (srcPicks.Count != dstPicks.Count || srcPicks.Count < 3)
            throw new ArgumentException("At least 3 point pairs are needed.");
        if (Spread(srcPicks) < 3.0 || Spread(dstPicks) < 3.0)
            throw new ArgumentException("The picked points are almost on one line: add a pair away from the others.");
        var picked = Pose.Fit(srcPicks, dstPicks);
        var (rms0, max0) = PairResidual(picked, srcPicks, dstPicks);
        log?.Report($"manual alignment: {srcPicks.Count} pairs, residual rms {rms0:0.00} mm, max {max0:0.00} mm");

        // sgrossatura: campione rado, coppie entro una distanza che copre l'errore delle scelte
        var s = Sample(src, 3.0);
        var d = Sample(dst, 3.0);
        var dGrid = new NearGrid(d, 8.0);
        double start = Math.Clamp(2 * max0 + 3, 4, 10);
        var rough = Icp(s, d, dGrid, picked, 20, start, 2.5, new NearGrid(s, 8.0), 4.5);
        // rifinitura con campioni piu' fitti (come l'allineamento automatico)
        var s1 = Sample(src, 1.0);
        var d1 = Sample(dst, 1.0);
        var grid1 = new NearGrid(d1, 3.0);
        var back1 = new NearGrid(s1, 3.0);
        var fine = Icp(s1, d1, grid1, rough.Pose, 30, 3.0, 1.0, back1, 1.5);
        // ultimo passo punto-piano: sulle superfici lisce il punto-punto si ferma prima (scorre piano lungo la superficie)
        // e con una fascia comune stretta resta tirato dai bordi; contro il piano conta solo la distanza dalla superficie
        var flat = new float[d1.Count * 3];
        for (int i = 0; i < d1.Count; i++)
        {
            flat[3 * i] = (float)d1[i].X; flat[3 * i + 1] = (float)d1[i].Y; flat[3 * i + 2] = (float)d1[i].Z;
        }
        var plane = IcpPlane(s1, d1, EditableCloud.EstimateNormals(flat, 2.5), grid1, fine.Pose, 40, 2.0, 1.0, back1, 1.5);
        // si tiene quello che combacia meglio: su nuvole rade o quasi tutte piane (il piatto) il punto-piano lascia
        // libero lo scorrimento sul piano e fa peggio del punto-punto
        if (!double.IsNaN(plane.Rms) && plane.Rms < fine.Rms && plane.Overlap >= 0.7 * fine.Overlap)
            fine = plane;
        var pickedScore = Score(s1, d1, grid1, picked, 1.0);
        var (rms1, _) = PairResidual(fine.Pose, srcPicks, dstPicks);
        // l'ICP puo' scivolare (superfici lisce o simmetriche): se porta le coppie scelte lontano, non ci si fida
        bool rejected = double.IsNaN(fine.Rms) || fine.Overlap < 0.02 || rms1 > Math.Max(2 * rms0, rms0 + 3);
        log?.Report($"manual alignment: after ICP overlap {fine.Overlap:P0}, rms {fine.Rms:0.000} mm, pairs at {rms1:0.00} mm"
            + (rejected ? " (refinement rejected)" : ""));
        return new ManualResult(picked, rms0, max0, pickedScore, fine, rms1, rejected);
    }

    /// <summary>Scarto (rms e massimo, mm) tra le coppie dopo la posa.</summary>
    public static (double Rms, double Max) PairResidual(Pose pose, IReadOnlyList<V3> a, IReadOnlyList<V3> b)
    {
        double sum = 0, max = 0;
        for (int i = 0; i < a.Count; i++)
        {
            double e = pose.Apply(a[i]).DistanceTo(b[i]);
            sum += e * e;
            max = Math.Max(max, e);
        }
        return (Math.Sqrt(sum / Math.Max(1, a.Count)), max);
    }

    /// <summary>
    /// Quanto i punti escono dalla retta: la distanza massima dalla retta per i due punti piu' lontani tra loro
    /// (0 = tutti in fila, la rotazione attorno alla retta resterebbe libera).
    /// </summary>
    static double Spread(IReadOnlyList<V3> p)
    {
        int ia = 0, ib = 1;
        double far = -1;
        for (int i = 0; i < p.Count; i++)
            for (int j = i + 1; j < p.Count; j++)
                if (p[i].DistanceTo(p[j]) is var dd && dd > far)
                    (far, ia, ib) = (dd, i, j);
        if (far < 1e-9)
            return 0;
        var u = (p[ib] - p[ia]) * (1 / far);
        double best = 0;
        foreach (var q in p)
            best = Math.Max(best, (q - p[ia]).Cross(u).Length);
        return best;
    }

    /// <summary>
    /// Diagnostica: dopo l'allineamento rigido, la scala che fa combaciare meglio le due nuvole (Umeyama sulle coppie
    /// entro 1 mm, 5 giri). Una scala diversa da 1 vuol dire che le due tarature non misurano uguale.
    /// </summary>
    public static (double Scale, double RmsBefore, double RmsAfter) ScaleCheck(float[] src, float[] dst, Pose pose)
    {
        var s = Sample(src, 0.5).Select(pose.Apply).ToList();
        var d = Sample(dst, 0.5);
        var grid = new NearGrid(d, 1.0);
        double total = 1, rms0 = double.NaN, rms = double.NaN;
        for (int it = 0; it < 5; it++)
        {
            var a = new List<V3>();
            var b = new List<V3>();
            foreach (var p in s)
                if (grid.Nearest(p, 1.0) is { } j)
                {
                    a.Add(p);
                    b.Add(d[j]);
                }
            if (a.Count < 50)
                break;
            rms = Math.Sqrt(a.Zip(b, (x, y) => (x - y).Dot(x - y)).Average());
            if (it == 0)
                rms0 = rms;
            V3 ca = default, cb = default;
            for (int i = 0; i < a.Count; i++) { ca += a[i]; cb += b[i]; }
            ca *= 1.0 / a.Count;
            cb *= 1.0 / a.Count;
            var rp = Pose.Fit(a, b);
            // scala: sum (b-cb).R(a-ca) / sum |a-ca|^2
            double num = 0, den = 0;
            for (int i = 0; i < a.Count; i++)
            {
                var ra = Rot(rp.R, a[i] - ca);
                num += ra.Dot(b[i] - cb);
                den += (a[i] - ca).Dot(a[i] - ca);
            }
            double sc = num / den;
            total *= sc;
            s = s.Select(p => Rot(rp.R, p - ca) * sc + cb).ToList();
        }
        return (total, rms0, rms);
    }

    /// <summary>
    /// ICP punto-punto: coppie entro maxDist (che scende fino a minDist), Kabsch sulle coppie.
    /// Con <paramref name="back"/> (griglia su src) si tengono solo le coppie reciproche: il punto di dst deve avere a
    /// sua volta come vicino in src lo stesso punto, o uno entro <paramref name="recip"/> mm. Serve quando le due
    /// nuvole si sovrappongono poco: senza, i punti fuori dalla parte comune si attaccano tutti al bordo dell'altra
    /// nuvola e tirano le due meta' una dentro l'altra.
    /// </summary>
    static Result Icp(List<V3> src, List<V3> dst, NearGrid grid, Pose pose, int iters, double maxDist, double minDist,
        NearGrid? back = null, double recip = 0)
    {
        var a = new List<V3>(src.Count);
        var b = new List<V3>(src.Count);
        double dist = maxDist;
        for (int it = 0; it < iters; it++)
        {
            a.Clear();
            b.Clear();
            var inv = pose.Inverse();
            foreach (var p in src)
            {
                var q = pose.Apply(p);
                if (grid.Nearest(q, dist) is { } j)
                {
                    if (back is not null && !(back.Nearest(inv.Apply(dst[j]), dist) is { } k && src[k].DistanceTo(p) <= recip))
                        continue;
                    a.Add(p);
                    b.Add(dst[j]);
                }
            }
            if (a.Count < 10)
                break;
            pose = Pose.Fit(a, b);
            dist = Math.Max(minDist, dist * 0.8);
        }
        return Score(src, dst, grid, pose, minDist);
    }

    /// <summary>
    /// ICP punto-piano (linearizzato, piccole rotazioni a ogni giro): si riduce la distanza di ogni punto di src dal
    /// piano tangente del suo vicino in dst (normali in <paramref name="dstN"/>). Coppie reciproche come in
    /// <see cref="Icp"/>; si ferma quando la posa non si muove piu'. Parte da una posa gia' vicina.
    /// </summary>
    static Result IcpPlane(List<V3> src, List<V3> dst, float[] dstN, NearGrid grid, Pose pose, int iters, double maxDist,
        double minDist, NearGrid back, double recip)
    {
        double dist = maxDist;
        var m = new double[6, 7];
        Span<double> row = stackalloc double[6];
        for (int it = 0; it < iters; it++)
        {
            Array.Clear(m);
            var inv = pose.Inverse();
            int used = 0;
            foreach (var p in src)
            {
                var q = pose.Apply(p);
                if (grid.Nearest(q, dist) is not { } j)
                    continue;
                var n = new V3(dstN[3 * j], dstN[3 * j + 1], dstN[3 * j + 2]);
                if (n.Dot(n) < 0.5)
                    continue;               // vicino senza normale (punto isolato)
                if (!(back.Nearest(inv.Apply(dst[j]), dist) is { } k && src[k].DistanceTo(p) <= recip))
                    continue;
                // (q + w x q + t - d) . n = 0  ->  [q x n, n] . [w, t] = -(q - d) . n
                var c = q.Cross(n);
                row[0] = c.X; row[1] = c.Y; row[2] = c.Z; row[3] = n.X; row[4] = n.Y; row[5] = n.Z;
                double r = -(q - dst[j]).Dot(n);
                for (int a = 0; a < 6; a++)
                {
                    for (int b = 0; b < 6; b++)
                        m[a, b] += row[a] * row[b];
                    m[a, 6] += row[a] * r;
                }
                used++;
            }
            if (used < 30)
                break;
            // un filo di smorzamento: una direzione libera (oggetto simmetrico) resta ferma invece di scappare
            for (int a = 0; a < 6; a++)
                m[a, a] += 1e-6 * used * (a < 3 ? 1e4 : 1);
            if (!Solve6(m, out var x))
                break;
            var w = new V3(x[0], x[1], x[2]);
            var t = new V3(x[3], x[4], x[5]);
            double ang = w.Length;
            double[] rot = ang < 1e-12 ? [1, 0, 0, 0, 1, 0, 0, 0, 1] : AxisAngle(w * (1 / ang), ang);
            pose = new Pose(rot, t).Then(pose);
            dist = Math.Max(minDist, dist * 0.8);
            if (ang < 2e-6 && t.Length < 2e-4 && dist <= minDist)
                break;
        }
        return Score(src, dst, grid, pose, minDist);
    }

    /// <summary>Sistema 6x6 (matrice aumentata 6x7) con eliminazione di Gauss e scambio delle righe.</summary>
    static bool Solve6(double[,] m, out double[] x)
    {
        x = new double[6];
        for (int c = 0; c < 6; c++)
        {
            int piv = c;
            for (int r = c + 1; r < 6; r++)
                if (Math.Abs(m[r, c]) > Math.Abs(m[piv, c]))
                    piv = r;
            if (Math.Abs(m[piv, c]) < 1e-12)
                return false;
            if (piv != c)
                for (int k = 0; k < 7; k++)
                    (m[c, k], m[piv, k]) = (m[piv, k], m[c, k]);
            for (int r = c + 1; r < 6; r++)
            {
                double f = m[r, c] / m[c, c];
                for (int k = c; k < 7; k++)
                    m[r, k] -= f * m[c, k];
            }
        }
        for (int r = 5; r >= 0; r--)
        {
            double v = m[r, 6];
            for (int k = r + 1; k < 6; k++)
                v -= m[r, k] * x[k];
            x[r] = v / m[r, r];
        }
        return true;
    }

    /// <summary>Rotazione di un angolo attorno a un asse di lunghezza 1 (per righe).</summary>
    static double[] AxisAngle(V3 k, double angle)
    {
        double c = Math.Cos(angle), s = Math.Sin(angle), t = 1 - c;
        return
        [
            c + k.X * k.X * t, k.X * k.Y * t - k.Z * s, k.X * k.Z * t + k.Y * s,
            k.Y * k.X * t + k.Z * s, c + k.Y * k.Y * t, k.Y * k.Z * t - k.X * s,
            k.Z * k.X * t - k.Y * s, k.Z * k.Y * t + k.X * s, c + k.Z * k.Z * t,
        ];
    }

    /// <summary>Punteggio di una posa: quanti punti hanno un vicino entro minDist, e lo scarto di quelli.</summary>
    static Result Score(List<V3> src, List<V3> dst, NearGrid grid, Pose pose, double minDist)
    {
        int ok = 0;
        double sum = 0;
        foreach (var p in src)
        {
            var q = pose.Apply(p);
            if (grid.Nearest(q, minDist) is { } j)
            {
                ok++;
                sum += (q - dst[j]).Dot(q - dst[j]);
            }
        }
        return new Result(pose, ok > 0 ? Math.Sqrt(sum / ok) : double.NaN, (double)ok / Math.Max(1, src.Count));
    }

    /// <summary>Un punto per cubetto di lato cell (il primo che ci cade).</summary>
    static List<V3> Sample(float[] xyz, double cell)
    {
        var seen = new HashSet<(int, int, int)>();
        var list = new List<V3>();
        for (int i = 0; i < xyz.Length / 3; i++)
        {
            var k = ((int)Math.Floor(xyz[3 * i] / cell), (int)Math.Floor(xyz[3 * i + 1] / cell), (int)Math.Floor(xyz[3 * i + 2] / cell));
            if (seen.Add(k))
                list.Add(new V3(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]));
        }
        return list;
    }

    /// <summary>Baricentro e assi principali (righe, dal piu' lungo al piu' corto).</summary>
    static (V3 C, double[][] Axes) Frame(List<V3> pts)
    {
        V3 c = default;
        foreach (var p in pts)
            c += p;
        c *= 1.0 / pts.Count;
        var cov = new double[3, 3];
        foreach (var p0 in pts)
        {
            var p = p0 - c;
            double[] v = [p.X, p.Y, p.Z];
            for (int i = 0; i < 3; i++)
                for (int j = 0; j < 3; j++)
                    cov[i, j] += v[i] * v[j];
        }
        using var m = OpenCvSharp.Mat.FromArray(cov);
        using var vals = new OpenCvSharp.Mat();
        using var vecs = new OpenCvSharp.Mat();
        OpenCvSharp.Cv2.Eigen(m, vals, vecs);        // autovalori decrescenti, autovettori sulle righe
        var axes = new double[3][];
        for (int i = 0; i < 3; i++)
            axes[i] = [vecs.At<double>(i, 0), vecs.At<double>(i, 1), vecs.At<double>(i, 2)];
        return (c, axes);
    }

    static double Det(double[] r) =>
        r[0] * (r[4] * r[8] - r[5] * r[7]) - r[1] * (r[3] * r[8] - r[5] * r[6]) + r[2] * (r[3] * r[7] - r[4] * r[6]);

    static V3 Rot(double[] r, V3 p) => new(r[0] * p.X + r[1] * p.Y + r[2] * p.Z, r[3] * p.X + r[4] * p.Y + r[5] * p.Z, r[6] * p.X + r[7] * p.Y + r[8] * p.Z);

    /// <summary>Punti con posa applicata (e normali solo girate).</summary>
    public static (float[] Xyz, float[] Nrm) Transform(float[] xyz, float[] nrm, Pose pose)
    {
        var x = new float[xyz.Length];
        var n = new float[nrm.Length];
        for (int i = 0; i < xyz.Length / 3; i++)
        {
            var q = pose.Apply(new V3(xyz[3 * i], xyz[3 * i + 1], xyz[3 * i + 2]));
            x[3 * i] = (float)q.X; x[3 * i + 1] = (float)q.Y; x[3 * i + 2] = (float)q.Z;
            if (nrm.Length == xyz.Length)
            {
                var m = Rot(pose.R, new V3(nrm[3 * i], nrm[3 * i + 1], nrm[3 * i + 2]));
                n[3 * i] = (float)m.X; n[3 * i + 1] = (float)m.Y; n[3 * i + 2] = (float)m.Z;
            }
        }
        return (x, n);
    }

    /// <summary>Vicino piu' prossimo in una griglia di celle (entro una cella in ogni direzione).</summary>
    sealed class NearGrid
    {
        readonly Dictionary<(int, int, int), List<int>> _cells = new();
        readonly List<V3> _pts;
        readonly double _cell;

        public NearGrid(List<V3> pts, double cell)
        {
            _pts = pts;
            _cell = cell;
            for (int i = 0; i < pts.Count; i++)
            {
                var k = Key(pts[i]);
                if (!_cells.TryGetValue(k, out var l))
                    _cells[k] = l = [];
                l.Add(i);
            }
        }

        (int, int, int) Key(V3 p) => ((int)Math.Floor(p.X / _cell), (int)Math.Floor(p.Y / _cell), (int)Math.Floor(p.Z / _cell));

        public int? Nearest(V3 p, double maxDist)
        {
            var (kx, ky, kz) = Key(p);
            int reach = (int)Math.Ceiling(maxDist / _cell);
            double best = maxDist * maxDist;
            int? bi = null;
            for (int dx = -reach; dx <= reach; dx++)
                for (int dy = -reach; dy <= reach; dy++)
                    for (int dz = -reach; dz <= reach; dz++)
                        if (_cells.TryGetValue((kx + dx, ky + dy, kz + dz), out var l))
                            foreach (int j in l)
                            {
                                var d = _pts[j] - p;
                                double d2 = d.Dot(d);
                                if (d2 < best)
                                {
                                    best = d2;
                                    bi = j;
                                }
                            }
            return bi;
        }
    }
}

/// <summary>PLY: scrittura ASCII con normali; lettura ASCII e binaria little endian (float/double).</summary>
public static class Ply
{
    public static void Save(string path, float[] xyz, float[]? nrm)
    {
        bool hasN = nrm is not null && nrm.Length == xyz.Length;
        using var w = new Utf8LineWriter(path, 384);
        int n = xyz.Length / 3;
        var inv = CultureInfo.InvariantCulture;
        w.Write(Encoding.ASCII.GetBytes($"ply\nformat ascii 1.0\nelement vertex {n}\nproperty float x\nproperty float y\nproperty float z\n"));
        if (hasN)
            w.Write("property float nx\nproperty float ny\nproperty float nz\n"u8);
        w.Write("end_header\n"u8);
        // righe scritte direttamente in byte e su piu' thread (stesso file di prima): una nuvola da 2 milioni di punti
        // era 2 milioni di stringhe su un thread solo
        if (hasN)
            w.WriteLines(n, (int i, Span<byte> dest, out int k) =>
                Utf8.TryWrite(dest, inv, $"{xyz[3 * i]:0.###} {xyz[3 * i + 1]:0.###} {xyz[3 * i + 2]:0.###} {nrm![3 * i]:0.####} {nrm[3 * i + 1]:0.####} {nrm[3 * i + 2]:0.####}\n", out k));
        else
            w.WriteLines(n, (int i, Span<byte> dest, out int k) =>
                Utf8.TryWrite(dest, inv, $"{xyz[3 * i]:0.###} {xyz[3 * i + 1]:0.###} {xyz[3 * i + 2]:0.###}\n", out k));
    }

    public static (float[] Xyz, float[]? Nrm) Load(string path)
    {
        using var fs = File.OpenRead(path);
        // intestazione riga per riga (ASCII)
        var props = new List<(string Type, string Name)>();
        string format = "";
        int count = 0;
        bool inVertex = false;
        while (true)
        {
            string line = ReadLine(fs).Trim();
            if (line == "end_header")
                break;
            var p = line.Split(' ', StringSplitOptions.RemoveEmptyEntries);
            if (p.Length == 0)
                continue;
            if (p[0] == "format")
                format = p[1];
            else if (p[0] == "element")
            {
                inVertex = p[1] == "vertex";
                if (inVertex)
                    count = int.Parse(p[2], CultureInfo.InvariantCulture);
            }
            else if (p[0] == "property" && inVertex)
                props.Add((p[1], p[^1]));
        }
        int ix = props.FindIndex(p => p.Name == "x"), inx = props.FindIndex(p => p.Name == "nx");
        if (ix < 0)
            throw new InvalidDataException("PLY without x y z");
        var xyz = new float[count * 3];
        var nrm = inx >= 0 ? new float[count * 3] : null;
        var vals = new double[props.Count];
        if (format == "ascii")
        {
            using var r = new StreamReader(fs, Encoding.UTF8, true, 1 << 16);
            for (int i = 0; i < count; i++)
            {
                // i numeri della riga letti sul posto (prima: un vettore di stringhe per riga)
                var line = (r.ReadLine() ?? "").AsSpan();
                for (int k = 0, pos = 0; k < props.Count; k++)
                {
                    while (pos < line.Length && line[pos] == ' ')
                        pos++;
                    if (pos >= line.Length)
                        break;
                    int end = pos;
                    while (end < line.Length && line[end] != ' ')
                        end++;
                    vals[k] = double.Parse(line[pos..end], NumberStyles.Float | NumberStyles.AllowThousands, CultureInfo.InvariantCulture);
                    pos = end;
                }
                Put(i);
            }
        }
        else if (format == "binary_little_endian")
        {
            using var br = new BinaryReader(fs);
            for (int i = 0; i < count; i++)
            {
                for (int k = 0; k < props.Count; k++)
                    vals[k] = props[k].Type switch
                    {
                        "float" or "float32" => br.ReadSingle(),
                        "double" or "float64" => br.ReadDouble(),
                        "uchar" or "uint8" => br.ReadByte(),
                        "int" or "int32" => br.ReadInt32(),
                        "uint" or "uint32" => br.ReadUInt32(),
                        "short" or "int16" => br.ReadInt16(),
                        "ushort" or "uint16" => br.ReadUInt16(),
                        _ => throw new InvalidDataException("PLY property type " + props[k].Type),
                    };
                Put(i);
            }
        }
        else
            throw new InvalidDataException("PLY format not supported: " + format);
        return (xyz, nrm);

        void Put(int i)
        {
            for (int a = 0; a < 3; a++)
            {
                xyz[3 * i + a] = (float)vals[ix + a];
                if (nrm is not null)
                    nrm[3 * i + a] = (float)vals[inx + a];
            }
        }
    }

    static string ReadLine(Stream s)
    {
        var sb = new StringBuilder();
        int c;
        while ((c = s.ReadByte()) >= 0 && c != '\n')
            sb.Append((char)c);
        return sb.ToString();
    }
}
