using System.Globalization;
using System.Text.Json;
using OpenCvSharp;

namespace MetroYPro.Core;

/// <summary>
/// Taratura dei piani laser sulla mattonella di ceramica (cerchi neri su bianco) in dotazione allo scanner.
/// 1. Per ogni fotogramma: i cerchi visti dalle due camere danno il piano della mattonella; ogni punto di linea laser
///    della camera sinistra, incrociato con quel piano e confermato nella destra, e' un punto 3D sul foglio di luce.
/// 2. I laser di una famiglia stanno a ventaglio attorno a un asse comune: attorno a quell'asse i punti fanno un picco
///    per ogni laser; per ogni picco un piano ai minimi quadrati. L'asse si prende dai piani di partenza (quelli di
///    uno scanner gia' tarato) e poi si rifa' dai piani trovati.
/// 3. I laser non sono piani perfetti: per ognuno una correzione della profondita', polinomio in (u, v), a giri.
/// Stesso metodo degli script del 05-06/11/2026 (tools/cross_fan_fit.py, fit_depth_correction_iter.py).
/// </summary>
public sealed class LaserCalibrator(StereoCalibration cal, double[]? distanceEdges = null)
{
    readonly record struct Pt(int Frame, float U, float V, float X, float Y, float Z);

    readonly List<Pt> _pts = [];
    readonly List<double> _pitch = [];
    // distance bands (mm) to cover: the connected model's (ScannerModels.Distances); the MetroY Pro's by default
    static readonly double[] DefaultEdges = [180, 240, 300, 360, 420, 500];
    readonly double[] DistEdges = distanceEdges ?? DefaultEdges;
    readonly int[] _distBins = new int[(distanceEdges ?? DefaultEdges).Length - 1];
    readonly int[] _tiltBins = new int[3];
    int _frame;

    const int BinTarget = 25;
    const int MaxPoints = 6_000_000;
    /// <summary>
    /// Un picco conta se supera questa frazione del picco piu' alto. I laser ai bordi del ventaglio sono molto piu'
    /// deboli di quelli centrali: con 0,1 se ne perdeva uno per famiglia.
    /// </summary>
    static readonly double PeakFraction = double.TryParse(Environment.GetEnvironmentVariable("METRO_CAL_PEAK"),
        CultureInfo.InvariantCulture, out double pk) ? pk : 0.03;
    static readonly int PerFrame = int.TryParse(Environment.GetEnvironmentVariable("METRO_CAL_PERFRAME"), out int pf) ? pf : 2500;

    /// <summary>Fotogrammi visti e fotogrammi in cui la mattonella e' stata riconosciuta.</summary>
    public int Frames => _frame;
    public int BoardFrames { get; private set; }
    public int Points => _pts.Count;
    /// <summary>Distanza (mm) e inclinazione (gradi) della mattonella nell'ultimo fotogramma buono.</summary>
    public double LastDistance { get; private set; } = double.NaN;
    public double LastTilt { get; private set; } = double.NaN;

    /// <summary>
    /// Quanto e' coperto l'intervallo di distanze (5 fasce tra 18 e 50 cm) e di inclinazioni (3 fasce): 0..1.
    /// Servono distanze diverse perche' un piano laser si fissa solo se la mattonella lo taglia in posti diversi.
    /// </summary>
    public double Coverage
    {
        get
        {
            double s = 0;
            foreach (int c in _distBins)
                s += Math.Min(c, BinTarget) / (double)BinTarget;
            double t = 0;
            foreach (int c in _tiltBins)
                t += Math.Min(c, BinTarget) / (double)BinTarget;
            return 0.75 * s / _distBins.Length + 0.25 * t / _tiltBins.Length;
        }
    }

    /// <summary>Fasce di distanza gia' coperte (per la guida a schermo): vero = abbastanza fotogrammi.</summary>
    public bool[] DistanceBinsDone => _distBins.Select(c => c >= BinTarget).ToArray();

    /// <summary>Un fotogramma JPEG dello scanner (1600x2400). Ritorna vero se la mattonella e' stata riconosciuta.</summary>
    public bool AddFrame(byte[] jpeg)
    {
        int fi = _frame++;
        using var im = Cv2.ImDecode(jpeg, ImreadModes.Grayscale);
        if (im.Empty())
            return false;
        var (lm, rm) = cal.Rectify(im);
        using (lm)
        using (rm)
        {
            double f = cal.F, b = cal.Baseline, cx = cal.P1.At<double>(0, 2), cy = cal.P1.At<double>(1, 2), dcx = cal.DeltaCx;
            bool DispOk(double dx)
            {
                double d = dx + dcx;
                return d > f * b / 1000 && d < f * b / 120;
            }
            var pairs = Markers.Match(Markers.FindDark(lm), Markers.FindDark(rm), 1.5, DispOk);
            var dots = pairs.Select(p =>
            {
                double z = f * b / (p.L.X - p.R.X + dcx);
                return new Vec3d((p.L.X - cx) * z / f, (p.L.Y - cy) * z / f, z);
            }).ToList();
            if (dots.Count < 8 || !Geometry.FitPlaneRansac(dots, 1.0, out var n, out double pd, out int inl) || inl < 8)
                return false;
            BoardFrames++;
            // passo dei cerchi: distanza dal vicino piu' prossimo (controllo della scala delle camere)
            for (int i = 0; i < dots.Count; i++)
            {
                double best = double.MaxValue;
                for (int j = 0; j < dots.Count; j++)
                    if (j != i)
                    {
                        double dx = dots[i].Item0 - dots[j].Item0, dy = dots[i].Item1 - dots[j].Item1, dz = dots[i].Item2 - dots[j].Item2;
                        best = Math.Min(best, dx * dx + dy * dy + dz * dz);
                    }
                if (best < 40 * 40 && _pitch.Count < 200_000)
                    _pitch.Add(Math.Sqrt(best));
            }
            double zc = Math.Abs(n.Item2) > 1e-6 ? -pd / n.Item2 : double.NaN;
            double tilt = Math.Acos(Math.Min(1, Math.Abs(n.Item2))) * 180 / Math.PI;
            LastDistance = zc;
            LastTilt = tilt;
            for (int k = 0; k < _distBins.Length; k++)
                if (zc >= DistEdges[k] && zc < DistEdges[k + 1])
                    _distBins[k]++;
            _tiltBins[tilt < 12 ? 0 : tilt < 28 ? 1 : 2]++;
            if (_pts.Count >= MaxPoints)
                return true;

            var pl = LaserPeaks.Find(lm, minValue: 20, minContrast: 8, halfWidth: 5);
            var pr = LaserPeaks.Find(rm, minValue: 20, minContrast: 8, halfWidth: 5);
            var rows = pr.ToLookup(p => p.Y, p => p.X);
            // al massimo PerFrame punti per fotogramma, presi a passo regolare tra le righe (a rotazione): i punti di
            // righe vicine dicono quasi la stessa cosa, e la memoria deve bastare per tutta la registrazione
            int stride = Math.Max(1, (pl.Count + PerFrame - 1) / PerFrame);
            foreach (var p in pl)
            {
                if ((p.Y + fi) % stride != 0)
                    continue;
                double u = (p.X - cx) / f, v = (p.Y - cy) / f;
                double den = n.Item0 * u + n.Item1 * v + n.Item2;
                if (Math.Abs(den) < 1e-6)
                    continue;
                double z = -pd / den;
                if (z < 120 || z > 1000)
                    continue;
                // la stessa linea deve vedersi nella camera destra dove il piano della mattonella la prevede
                double xr = p.X + dcx - f * b / z;
                bool seen = false;
                foreach (float x in rows[p.Y])
                    if (Math.Abs(x - xr) < 1.5)
                    {
                        seen = true;
                        break;
                    }
                if (seen)
                    _pts.Add(new Pt(fi, (float)u, (float)v, (float)(u * z), (float)(v * z), (float)z));
            }
        }
        return true;
    }

    /// <summary>Esito della taratura.</summary>
    public sealed record Result(string Json, int Planes, int ExpectedPlanes, double TestRms, double TestMedian, double Assigned,
        double PlaneRmsMedian, double PlaneRmsMax, double CirclePitch, int BoardFrames, int Points, string Report)
    {
        /// <summary>Tutti i laser trovati, abbastanza dati, quasi tutti i punti spiegati da un laser e scarto piccolo: si puo' salvare.</summary>
        public bool Good => Planes >= ExpectedPlanes && TestRms < 0.25 && Assigned > 0.8 && Points >= 100_000;
    }

    sealed record Plane(string Family, int K, double Theta, V3 N, double D, double Rms, int Points);

    /// <summary>
    /// Calcola i piani. nominalJson = una taratura di partenza della stessa modalita' (famiglie e asse dei ventagli).
    /// Null se i dati non bastano.
    /// </summary>
    public Result? Fit(string nominalJson, IProgress<string>? log = null, int degree = 5, int rounds = 4)
    {
        if (int.TryParse(Environment.GetEnvironmentVariable("METRO_CAL_ROUNDS"), out int er))
            rounds = er;
        if (int.TryParse(Environment.GetEnvironmentVariable("METRO_CAL_DEGREE"), out int ed))
            degree = ed;
        if (_pts.Count < 20_000)
        {
            log?.Report($"not enough laser points on the board: {_pts.Count:N0}");
            return null;
        }
        using var doc = JsonDocument.Parse(nominalJson);
        var nominal = doc.RootElement.GetProperty("planes").EnumerateArray().Select(p =>
        {
            var n = p.GetProperty("n").EnumerateArray().Select(e => e.GetDouble()).ToArray();
            return (Family: p.TryGetProperty("family", out var fm) ? fm.GetString() ?? "A" : "A",
                N: new V3(n[0], n[1], n[2]), D: p.GetProperty("d").GetDouble());
        }).ToList();
        string? mode = doc.RootElement.TryGetProperty("mode", out var md) ? md.GetString() : null;
        var pts = _pts.ToArray();
        var planes = new List<Plane>();
        var report = new List<string>();
        int expected = 0;
        foreach (var fam in nominal.Select(p => p.Family).Distinct().Order())
        {
            var start = nominal.Where(p => p.Family == fam).Select(p => (p.N, p.D)).ToList();
            List<Plane> found;
            if (start.Count < 3)
            {
                found = FitSingle(pts, fam);
                expected += start.Count;
            }
            else
            {
                found = FitFan(pts, fam, start, out string info, out int regular);
                expected += regular;
                log?.Report("first pass, " + info);
                // secondo giro con l'asse dei piani appena trovati: non dipende piu' dallo scanner di partenza
                if (found.Count >= 3)
                    found = FitFan(pts, fam, found.Select(p => (p.N, p.D)).ToList(), out info, out _);
                report.Add(info);
                log?.Report(info);
            }
            planes.AddRange(found);
        }
        if (planes.Count == 0)
        {
            log?.Report("no laser plane found");
            return null;
        }
        var (coef, testRms, testMed, assignedFrac) = FitCorrection(pts, planes, degree, rounds, log);

        var rmsList = planes.Select(p => p.Rms).Order().ToList();
        var pitch = _pitch.Order().ToList();
        double pitchMed = pitch.Count > 0 ? pitch[pitch.Count / 2] : double.NaN;
        string json = ToJson(planes, coef, degree, mode, testRms, pitchMed);
        report.Add(FormattableString.Invariant(
            $"{planes.Count} planes of {expected} expected; laser points explained {assignedFrac:P1}; depth error on held-out frames rms {testRms:0.000} mm, median {testMed:0.000} mm; circle spacing {pitchMed:0.000} mm"));
        log?.Report(report[^1]);
        return new Result(json, planes.Count, expected, testRms, testMed, assignedFrac, rmsList[rmsList.Count / 2], rmsList[^1],
            pitchMed, BoardFrames, pts.Length, string.Join("\n", report));
    }

    // ---- un laser solo (Single Line): RANSAC e minimi quadrati con taglio ----

    static List<Plane> FitSingle(Pt[] pts, string fam)
    {
        int step = Math.Max(1, pts.Length / 20000);
        var sample = new List<Vec3d>();
        for (int i = 0; i < pts.Length; i += step)
            sample.Add(new Vec3d(pts[i].X, pts[i].Y, pts[i].Z));
        if (!Geometry.FitPlaneRansac(sample, 0.5, out var n0, out double d0, out _))
            return [];
        var n = new V3(n0.Item0, n0.Item1, n0.Item2);
        double d = d0;
        var idx = Enumerable.Range(0, pts.Length).ToArray();
        if (!Trimmed(pts, idx, ref n, ref d, out double rms, out int cnt, firstTol: 1.0))
            return [];
        return [new Plane(fam, 0, 0, n, d, rms, cnt)];
    }

    // ---- una famiglia di laser a ventaglio ----

    static List<Plane> FitFan(Pt[] pts, string fam, List<(V3 N, double D)> start, out string info, out int regular)
    {
        // asse: la direzione comune a tutti i piani (la meno presente tra le normali)
        var m = new double[9];
        var rhs = new double[3];
        foreach (var (n, d) in start)
        {
            m[0] += n.X * n.X; m[1] += n.X * n.Y; m[2] += n.X * n.Z;
            m[4] += n.Y * n.Y; m[5] += n.Y * n.Z; m[8] += n.Z * n.Z;
            rhs[0] -= n.X * d; rhs[1] -= n.Y * d; rhs[2] -= n.Z * d;
        }
        m[3] = m[1]; m[6] = m[2]; m[7] = m[5];
        var (_, vec) = Eigen3(m);
        var ax = new V3(vec[0], vec[3], vec[6]);           // autovalore minore
        // punto dell'asse: N c = -d ai minimi quadrati; lungo l'asse e' libero, lo si fissa a zero
        var mm = (double[])m.Clone();
        double[] aa = [ax.X, ax.Y, ax.Z];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                mm[3 * i + j] += aa[i] * aa[j] * (m[0] + m[4] + m[8]);
        var cs = Solve(mm, rhs, 3);
        if (cs is null)
        {
            info = $"family {fam}: fan axis not found";
            regular = start.Count;
            return [];
        }
        var c = new V3(cs[0], cs[1], cs[2]);
        c -= ax * ax.Dot(c);
        var mid = start[start.Count / 2].N;
        var e1 = mid - ax * ax.Dot(mid);
        e1 *= 1 / e1.Length;
        var e2 = ax.Cross(e1);
        // passo tra i laser dai piani di partenza: l'angolo di un piano attorno all'asse e' quello della sua normale
        var th = start.Select(p => Math.Atan2(p.N.Dot(e2), p.N.Dot(e1)) * 180 / Math.PI).Order().ToList();
        var steps = new List<double>();
        for (int i = 1; i < th.Count; i++)
            steps.Add(th[i] - th[i - 1]);
        steps.Sort();
        double pitch = steps[steps.Count / 2];
        double minSep = 0.65 * pitch, win = 0.215 * pitch;
        // quanti piani di partenza stanno a passo regolare (un piano isolato nella taratura di partenza non si aspetta)
        regular = 1;
        for (int i = 1, run = 1; i < th.Count; i++)
        {
            run = th[i] - th[i - 1] < 1.5 * pitch ? run + 1 : 1;
            regular = Math.Max(regular, run);
        }

        var phi = new float[pts.Length];
        Parallel.For(0, pts.Length, Par.Options, i =>
        {
            var v = new V3(pts[i].X, pts[i].Y, pts[i].Z) - c;
            phi[i] = (float)(Math.Atan2(v.Dot(e2), v.Dot(e1)) * 180 / Math.PI);
        });
        float lo = phi.Min(), hi = phi.Max();
        const double Bin = 0.05;
        int nb = (int)((hi - lo) / Bin) + 1;
        var h = new double[nb];
        foreach (float a in phi)
            h[Math.Min(nb - 1, (int)((a - lo) / Bin))]++;
        var hs = new double[nb];
        for (int i = 0; i < nb; i++)
        {
            double s = 0;
            for (int j = Math.Max(0, i - 2); j <= Math.Min(nb - 1, i + 2); j++)
                s += h[j];
            hs[i] = s / 5;
        }
        double top = hs.Max();
        var ang = new List<double>();
        var str = new List<double>();
        for (int i = 3; i < nb - 3; i++)
        {
            bool peak = hs[i] > PeakFraction * top;
            for (int j = i - 3; j <= i + 3 && peak; j++)
                peak = hs[j] <= hs[i];
            if (!peak)
                continue;
            double a = lo + (i + 0.5) * Bin;
            if (ang.Count > 0 && a - ang[^1] < minSep)
            {
                // un solo picco per laser: resta il piu' forte
                if (hs[i] > str[^1])
                {
                    ang[^1] = a;
                    str[^1] = hs[i];
                }
                continue;
            }
            ang.Add(a);
            str.Add(hs[i]);
        }
        // i laser di una famiglia sono a passo regolare: si tiene il tratto piu' lungo di picchi consecutivi (distanti
        // meno di 1,5 passi); un picco isolato oltre un buco e' un riflesso o l'altra famiglia
        if (ang.Count > 2)
        {
            int bestStart = 0, bestLen = 1, runStart = 0;
            for (int i = 1; i <= ang.Count; i++)
                if (i == ang.Count || ang[i] - ang[i - 1] > 1.5 * pitch)
                {
                    if (i - runStart > bestLen)
                    {
                        bestLen = i - runStart;
                        bestStart = runStart;
                    }
                    runStart = i;
                }
            ang = ang.GetRange(bestStart, bestLen);
        }
        var res = new List<Plane>();
        int minPts = Math.Max(300, pts.Length / 2000);
        for (int k = 0; k < ang.Count; k++)
        {
            double a = ang[k];
            var idx = new List<int>();
            for (int i = 0; i < phi.Length; i++)
                if (Math.Abs(phi[i] - a) < win)
                    idx.Add(i);
            if (idx.Count < minPts)
                continue;
            V3 n = default;
            double d = 0;
            if (!Trimmed(pts, [.. idx], ref n, ref d, out double rms, out int cnt, firstTol: double.MaxValue))
                continue;
            res.Add(new Plane(fam, res.Count, a, n, d, rms, cnt));
        }
        // i laser ai bordi del ventaglio sono deboli: quelli con meno di un quarto dei punti del laser mediano hanno un
        // piano poco affidabile e si lasciano fuori, e con loro quelli che restano isolati oltre il buco
        if (res.Count > 4)
        {
            var counts = res.Select(p => p.Points).Order().ToList();
            int need = counts[counts.Count / 2] / 4;
            int bestStart = 0, bestLen = 0, runStart = -1;
            for (int i = 0; i <= res.Count; i++)
            {
                bool ok = i < res.Count && res[i].Points >= need && (runStart < 0 || i == runStart || res[i].Theta - res[i - 1].Theta < 1.5 * pitch);
                if (ok && runStart < 0)
                    runStart = i;
                if (!ok && runStart >= 0)
                {
                    if (i - runStart > bestLen)
                    {
                        bestLen = i - runStart;
                        bestStart = runStart;
                    }
                    runStart = i < res.Count && res[i].Points >= need ? i : -1;
                }
            }
            res = res.GetRange(bestStart, bestLen).Select((p, k) => p with { K = k }).ToList();
        }
        info = FormattableString.Invariant(
            $"family {fam}: axis {ax.X:0.0000} {ax.Y:0.0000} {ax.Z:0.0000} point {c.X:0.00} {c.Y:0.00} {c.Z:0.00}; {res.Count} lasers of {start.Count}, step {pitch:0.00} deg, angles {(ang.Count > 0 ? ang[0] : 0):0.0} to {(ang.Count > 0 ? ang[^1] : 0):0.0} deg, points per laser (thousands) {string.Join(" ", res.Select(p => p.Points / 1000))}");
        return res;
    }

    /// <summary>Piano ai minimi quadrati sui punti idx, poi tre giri tenendo solo quelli entro 0,5 / 0,25 / 0,15 mm.</summary>
    static bool Trimmed(Pt[] pts, int[] idx, ref V3 n, ref double d, out double rms, out int count, double firstTol)
    {
        rms = 0;
        count = 0;
        double[] tols = [firstTol, 0.5, 0.25, 0.15];
        bool have = firstTol < double.MaxValue;
        foreach (double tol in tols)
        {
            double sx = 0, sy = 0, sz = 0;
            int cnt = 0;
            foreach (int i in idx)
            {
                var p = pts[i];
                if (have && Math.Abs(n.X * p.X + n.Y * p.Y + n.Z * p.Z + d) >= tol)
                    continue;
                sx += p.X; sy += p.Y; sz += p.Z;
                cnt++;
            }
            if (cnt < 100)
                return false;
            double mx = sx / cnt, my = sy / cnt, mz = sz / cnt;
            var cov = new double[9];
            foreach (int i in idx)
            {
                var p = pts[i];
                if (have && Math.Abs(n.X * p.X + n.Y * p.Y + n.Z * p.Z + d) >= tol)
                    continue;
                double x = p.X - mx, y = p.Y - my, z = p.Z - mz;
                cov[0] += x * x; cov[1] += x * y; cov[2] += x * z; cov[4] += y * y; cov[5] += y * z; cov[8] += z * z;
            }
            cov[3] = cov[1]; cov[6] = cov[2]; cov[7] = cov[5];
            var (_, vec) = Eigen3(cov);
            var nn = new V3(vec[0], vec[3], vec[6]);
            if (nn.X < 0)
                nn *= -1;
            n = nn;
            d = -(nn.X * mx + nn.Y * my + nn.Z * mz);
            have = true;
        }
        double sr = 0;
        foreach (int i in idx)
        {
            var p = pts[i];
            double r = n.X * p.X + n.Y * p.Y + n.Z * p.Z + d;
            if (Math.Abs(r) < 0.15)
            {
                sr += r * r;
                count++;
            }
        }
        if (count < 100)
            return false;
        rms = Math.Sqrt(sr / count);
        return true;
    }

    // ---- correzione della profondita' per laser ----

    static int Terms(int degree) => (degree + 1) * (degree + 2) / 2;

    static void Basis(double u, double v, int degree, Span<double> a)
    {
        int n = 0;
        double ui = 1;
        for (int i = 0; i <= degree; i++, ui *= u)
        {
            double vj = 1;
            for (int j = 0; j <= degree - i; j++, vj *= v)
                a[n++] = ui * vj;
        }
    }

    /// <summary>
    /// A giri: ogni punto va al laser che prevede la profondita' piu' vicina (con la correzione del giro prima), poi per
    /// ogni laser si adatta il polinomio dello scarto. Meta' dei fotogrammi (a blocchi di 10) serve da prova.
    /// </summary>
    static (double[][] Coef, double TestRms, double TestMedian, double Assigned) FitCorrection(Pt[] pts, List<Plane> planes, int degree, int rounds,
        IProgress<string>? log)
    {
        int nt = Terms(degree), np = planes.Count;
        var coef = new double[np][];
        for (int k = 0; k < np; k++)
            coef[k] = new double[nt];
        var owner = new int[pts.Length];
        var err = new float[pts.Length];
        double testRms = double.NaN, testMed = double.NaN, assignedFrac = 0;
        for (int r = 0; r <= rounds; r++)
        {
            double tol = r == 0 ? 1.5 : 0.8;
            Parallel.For(0, pts.Length, Par.Options, () => new double[nt], (i, _, a) =>
            {
                var p = pts[i];
                Basis(p.U, p.V, degree, a);
                int best = -1;
                double be = double.MaxValue;
                for (int k = 0; k < np; k++)
                {
                    var pl = planes[k];
                    double den = pl.N.X * p.U + pl.N.Y * p.V + pl.N.Z;
                    if (Math.Abs(den) < 1e-9)
                        continue;
                    double z = -pl.D / den;
                    var c = coef[k];
                    for (int t = 0; t < nt; t++)
                        z += c[t] * a[t];
                    double e = z - p.Z;
                    if (Math.Abs(e) < Math.Abs(be))
                    {
                        be = e;
                        best = k;
                    }
                }
                owner[i] = Math.Abs(be) < tol ? best : -1;
                err[i] = (float)be;
                return a;
            }, _ => { });
            var test = new List<double>();
            long assigned = 0;
            for (int i = 0; i < pts.Length; i++)
            {
                if (owner[i] < 0)
                    continue;
                assigned++;
                if (pts[i].Frame / 10 % 2 == 1)
                    test.Add(Math.Abs(err[i]));
            }
            assignedFrac = (double)assigned / pts.Length;
            if (test.Count > 0)
            {
                testRms = Math.Sqrt(test.Sum(e => e * e) / test.Count);
                test.Sort();
                testMed = test[test.Count / 2];
            }
            log?.Report(FormattableString.Invariant(
                $"round {r}: assigned {(double)assigned / pts.Length:P1}, depth error on held-out frames rms {testRms:0.000} mm, median {testMed:0.000} mm"));
            if (r == rounds)
                break;
            var next = new double[np][];
            Parallel.For(0, np, Par.Options, k =>
            {
                next[k] = coef[k];
                var mine = new List<int>();
                for (int i = 0; i < pts.Length; i++)
                    if (owner[i] == k && pts[i].Frame / 10 % 2 == 0)
                        mine.Add(i);
                if (mine.Count < 200)
                    return;
                var pl = planes[k];
                double Target(Pt p) => p.Z - -pl.D / (pl.N.X * p.U + pl.N.Y * p.V + pl.N.Z);
                var c1 = LeastSquares(pts, mine, null, degree, Target);
                if (c1 is null)
                    return;
                // un passo robusto: via gli scarti oltre 3 volte la mediana
                var a = new double[nt];
                var resid = new double[mine.Count];
                for (int q = 0; q < mine.Count; q++)
                {
                    var p = pts[mine[q]];
                    Basis(p.U, p.V, degree, a);
                    double s = 0;
                    for (int t = 0; t < nt; t++)
                        s += c1[t] * a[t];
                    resid[q] = Math.Abs(s - Target(p));
                }
                var sorted = (double[])resid.Clone();
                Array.Sort(sorted);
                double cut = Math.Max(0.15, 3 * sorted[sorted.Length / 2]);
                var keep = new bool[mine.Count];
                for (int q = 0; q < mine.Count; q++)
                    keep[q] = resid[q] < cut;
                next[k] = LeastSquares(pts, mine, keep, degree, Target) ?? c1;
            });
            coef = next;
        }
        return (coef, testRms, testMed, assignedFrac);
    }

    static double[]? LeastSquares(Pt[] pts, List<int> idx, bool[]? keep, int degree, Func<Pt, double> target)
    {
        int nt = Terms(degree);
        var ata = new double[nt * nt];
        var atb = new double[nt];
        var a = new double[nt];
        // u e v sono piccoli (decimi): le potenze alte arrivano a 1e-5 e il sistema e' mal condizionato; si scala
        const double S = 4;
        for (int q = 0; q < idx.Count; q++)
        {
            if (keep is not null && !keep[q])
                continue;
            var p = pts[idx[q]];
            Basis(p.U * S, p.V * S, degree, a);
            double b = target(p);
            for (int i = 0; i < nt; i++)
            {
                atb[i] += a[i] * b;
                for (int j = i; j < nt; j++)
                    ata[i * nt + j] += a[i] * a[j];
            }
        }
        for (int i = 0; i < nt; i++)
            for (int j = 0; j < i; j++)
                ata[i * nt + j] = ata[j * nt + i];
        var c = Solve(ata, atb, nt);
        if (c is null)
            return null;
        // di nuovo nelle potenze di u e v non scalate
        int n = 0;
        for (int i = 0; i <= degree; i++)
            for (int j = 0; j <= degree - i; j++)
                c[n++] *= Math.Pow(S, i + j);
        return c;
    }

    // ---- algebra ----

    /// <summary>Sistema lineare n x n (eliminazione di Gauss con perno). Null se singolare.</summary>
    static double[]? Solve(double[] a, double[] b, int n)
    {
        var m = (double[])a.Clone();
        var x = (double[])b.Clone();
        for (int col = 0; col < n; col++)
        {
            int piv = col;
            for (int r = col + 1; r < n; r++)
                if (Math.Abs(m[r * n + col]) > Math.Abs(m[piv * n + col]))
                    piv = r;
            if (Math.Abs(m[piv * n + col]) < 1e-300)
                return null;
            if (piv != col)
            {
                for (int k = 0; k < n; k++)
                    (m[col * n + k], m[piv * n + k]) = (m[piv * n + k], m[col * n + k]);
                (x[col], x[piv]) = (x[piv], x[col]);
            }
            for (int r = col + 1; r < n; r++)
            {
                double f = m[r * n + col] / m[col * n + col];
                if (f == 0)
                    continue;
                for (int k = col; k < n; k++)
                    m[r * n + k] -= f * m[col * n + k];
                x[r] -= f * x[col];
            }
        }
        for (int r = n - 1; r >= 0; r--)
        {
            double s = x[r];
            for (int k = r + 1; k < n; k++)
                s -= m[r * n + k] * x[k];
            x[r] = s / m[r * n + r];
        }
        return x;
    }

    /// <summary>Autovalori (crescenti) e autovettori (colonne) di una matrice simmetrica 3x3, con Jacobi.</summary>
    static (double[] Values, double[] Vectors) Eigen3(double[] sym)
    {
        var a = (double[])sym.Clone();
        double[] v = [1, 0, 0, 0, 1, 0, 0, 0, 1];
        for (int sweep = 0; sweep < 30; sweep++)
        {
            double off = Math.Abs(a[1]) + Math.Abs(a[2]) + Math.Abs(a[5]);
            if (off <= 1e-18 * (Math.Abs(a[0]) + Math.Abs(a[4]) + Math.Abs(a[8])) || off == 0)
                break;
            for (int p = 0; p < 2; p++)
                for (int q = p + 1; q < 3; q++)
                {
                    double apq = a[3 * p + q];
                    if (apq == 0)
                        continue;
                    double th = (a[3 * q + q] - a[3 * p + p]) / (2 * apq);
                    double t = th == 0 ? 1 : Math.Sign(th) / (Math.Abs(th) + Math.Sqrt(th * th + 1));
                    double c = 1 / Math.Sqrt(t * t + 1), s = t * c;
                    for (int k = 0; k < 3; k++)
                    {
                        double akp = a[3 * k + p], akq = a[3 * k + q];
                        a[3 * k + p] = c * akp - s * akq;
                        a[3 * k + q] = s * akp + c * akq;
                    }
                    for (int k = 0; k < 3; k++)
                    {
                        double apk = a[3 * p + k], aqk = a[3 * q + k];
                        a[3 * p + k] = c * apk - s * aqk;
                        a[3 * q + k] = s * apk + c * aqk;
                    }
                    for (int k = 0; k < 3; k++)
                    {
                        double vkp = v[3 * k + p], vkq = v[3 * k + q];
                        v[3 * k + p] = c * vkp - s * vkq;
                        v[3 * k + q] = s * vkp + c * vkq;
                    }
                }
        }
        int[] order = [0, 1, 2];
        Array.Sort(order, (x, y) => a[4 * x].CompareTo(a[4 * y]));
        var vals = order.Select(i => a[4 * i]).ToArray();
        var vecs = new double[9];
        for (int col = 0; col < 3; col++)
            for (int row = 0; row < 3; row++)
                vecs[3 * row + col] = v[3 * row + order[col]];
        return (vals, vecs);
    }

    // ---- file ----

    static string ToJson(List<Plane> planes, double[][] coef, int degree, string? mode, double testRms, double pitch)
    {
        using var ms = new MemoryStream();
        using (var w = new Utf8JsonWriter(ms, new JsonWriterOptions { Indented = true }))
        {
            w.WriteStartObject();
            if (mode is not null)
                w.WriteString("mode", mode);
            w.WriteString("frame", "camera sinistra rettificata (mm)");
            w.WriteString("note", string.Create(CultureInfo.InvariantCulture,
                $"Taratura fatta nell'app il {DateTime.Now:yyyy-MM-dd HH:mm} sulla mattonella: {planes.Count} laser, scarto di profondita' sui fotogrammi di prova {testRms:0.000} mm, passo dei cerchi {pitch:0.000} mm."));
            w.WriteStartArray("planes");
            foreach (var p in planes)
            {
                w.WriteStartObject();
                w.WriteString("family", p.Family);
                w.WriteNumber("k", p.K);
                w.WriteNumber("theta", p.Theta);
                w.WriteStartArray("n");
                w.WriteNumberValue(p.N.X); w.WriteNumberValue(p.N.Y); w.WriteNumberValue(p.N.Z);
                w.WriteEndArray();
                w.WriteNumber("d", p.D);
                w.WriteString("source", string.Create(CultureInfo.InvariantCulture, $"ventaglio+lsq rms {p.Rms:0.000}"));
                w.WriteNumber("points", p.Points);
                w.WriteEndObject();
            }
            w.WriteEndArray();
            w.WriteStartObject("depth_correction");
            w.WriteNumber("degree", degree);
            w.WriteString("basis", "u^i v^j per i+j<=grado, i crescente");
            w.WriteStartObject("coefficients");
            for (int k = 0; k < coef.Length; k++)
            {
                if (coef[k].All(c => c == 0))
                    continue;
                w.WriteStartArray(k.ToString(CultureInfo.InvariantCulture));
                foreach (double c in coef[k])
                    w.WriteNumberValue(c);
                w.WriteEndArray();
            }
            w.WriteEndObject();
            w.WriteEndObject();
            w.WriteEndObject();
        }
        return System.Text.Encoding.UTF8.GetString(ms.ToArray());
    }
}
