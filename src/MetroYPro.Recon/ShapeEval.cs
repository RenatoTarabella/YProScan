using System.Diagnostics;
using MetroYPro.Core;

/// <summary>
/// Prova dell'aggancio sulla forma con i laser su una registrazione che ha i marker: la stessa registrazione si
/// ricostruisce due volte, coi marker (riferimento) e senza (forma), e si confrontano le pose fotogramma per fotogramma.
/// L'errore di posizione e' quello di un punto davanti allo scanner alla distanza di lavoro (dove sta l'oggetto), non
/// quello del centro della camera: e' di quanto finirebbe spostata la superficie misurata da quel fotogramma.
/// </summary>
static class ShapeEval
{
    static readonly System.Globalization.CultureInfo Inv = System.Globalization.CultureInfo.InvariantCulture;

    public static int Run(string planesPath, string framesPath, bool single)
    {
        var lp = new LaserPlanes(planesPath);
        var sw = Stopwatch.StartNew();
        var frames = FrameCache.Load(framesPath);
        // METRO_EVAL_KEEP=0.7: tiene 7 fotogrammi su 10 (l'app ne salta quando l'estrazione resta indietro)
        if (double.TryParse(Environment.GetEnvironmentVariable("METRO_EVAL_KEEP"), Inv, out double keep) && keep < 1)
            frames = frames.Where((_, i) => Math.Floor(i * keep) != Math.Floor((i - 1) * keep)).ToList();
        if (int.TryParse(Environment.GetEnvironmentVariable("METRO_EVAL_MAX"), out int maxF) && maxF < frames.Count)
            frames = frames.Take(maxF).ToList();
        Console.WriteLine(string.Create(Inv, $"{Path.GetFileName(framesPath)}: {frames.Count} fotogrammi, durata {frames[^1].Time - frames[0].Time:0.0} s, letti in {sw.Elapsed.TotalSeconds:0.0} s"));
        ScanSession New() => new(lp) { MinWindows = single ? 1 : 3 };

        // riferimento: marker
        ScanSession.ShapeTracking = false;
        var ms = New();
        foreach (var f in frames)
            ms.Add(f);
        ms.Finish();
        var gt = ms.PoseList().Select(x => x.P).ToArray();
        Console.WriteLine($"marker: agganciati {ms.Posed}/{frames.Count} ({100.0 * ms.Posed / frames.Count:0.0}%), marker {ms.MarkerCount}; {ms.TrackingStats()}");

        // forma
        ScanSession.ShapeTracking = true;
        var ss = New();
        // METRO_EVAL_ORACLE=1: il modello si costruisce con le pose dei marker; resta l'errore del singolo incastro
        if (Environment.GetEnvironmentVariable("METRO_EVAL_ORACLE") == "1")
            ss.ShapeOracle = k => k < gt.Length ? gt[k] : null;
        var times = new double[frames.Count];
        for (int i = 0; i < frames.Count; i++)
        {
            long t0 = Stopwatch.GetTimestamp();
            ss.Add(frames[i]);
            times[i] = Stopwatch.GetElapsedTime(t0).TotalMilliseconds;
        }
        var live = ss.PoseList().Select(x => x.P).ToArray();
        var ts = times.Order().ToArray();
        Console.WriteLine(string.Create(Inv, $"forma dal vivo: agganciati {ss.Posed}/{frames.Count} ({100.0 * ss.Posed / frames.Count:0.0}%), ripartenze {ss.Restarts}, riagganci {ss.Relocations}, rifiutati {ss.ShapeRejected}; tempo per fotogramma (aggancio + nuvola) media {times.Average():0.00} ms, p95 {ts[(int)(0.95 * (ts.Length - 1))]:0.00}, massimo {ts[^1]:0.0}; solo aggancio {ss.LaserShapeMs / frames.Count:0.00} ms; tenuti dalla previsione {ss.LaserShapeWeak}"));
        double zref = frames.Select(f => f.Distance).Where(d => !double.IsNaN(d)).Order().ToArray() is { Length: > 0 } zz ? zz[zz.Length / 2] : 300;
        Compare("dal vivo", frames, gt, live, zref, out _);
        if (Environment.GetEnvironmentVariable("METRO_EVAL_LIVEONLY") == "1")
            return 0;
        sw.Restart();
        ss.Finish();
        var fin = ss.PoseList().Select(x => x.P).ToArray();
        Console.WriteLine(string.Create(Inv, $"forma a fine scansione ({sw.Elapsed.TotalSeconds:0.0} s: {ss.FinishTimes}): agganciati {ss.Posed}"));
        Compare("fine", frames, gt, fin, zref, out var fit);

        // qualita' delle nuvole: spessore (scarto dei segmenti dalla superficie finale) e distanza tra le due
        Thickness("marker", ms);
        Thickness("forma", ss);
        var (mx, _) = ms.GetCloud();
        var (sx, _) = ss.GetCloud();
        Console.WriteLine($"punti: marker {mx.Length / 3}, forma {sx.Length / 3}");
        if (fit is { } g && mx.Length > 300 && sx.Length > 300)
        {
            var grid = new SpatialGrid(mx, 2.0);
            var d = new List<double>();
            int far = 0;
            for (int i = 0; i < sx.Length / 3; i += Math.Max(1, sx.Length / 3 / 200000))
            {
                var w = g.Apply(new V3(sx[3 * i], sx[3 * i + 1], sx[3 * i + 2]));
                double bd = 4.0;
                grid.ForNeighbors(w.X, w.Y, w.Z, j =>
                {
                    double dx = mx[3 * j] - w.X, dy = mx[3 * j + 1] - w.Y, dz = mx[3 * j + 2] - w.Z;
                    bd = Math.Min(bd, dx * dx + dy * dy + dz * dz);
                    return true;
                });
                if (bd >= 4.0)
                    far++;
                else
                    d.Add(Math.Sqrt(bd));
            }
            d.Sort();
            if (d.Count > 0)
                Console.WriteLine(string.Create(Inv, $"nuvola forma contro nuvola marker (dopo l'allineamento delle traiettorie): distanza p50 {d[d.Count / 2]:0.00} mm, p90 {d[d.Count * 9 / 10]:0.00}, oltre 2 mm {100.0 * far / (far + d.Count):0.0}%"));
        }
        if (Environment.GetEnvironmentVariable("METRO_EVAL_PLY") is { Length: > 0 } ply)
        {
            ScanSession.SavePly(ply + "_marker.ply", mx);
            ScanSession.SavePly(ply + "_forma.ply", sx);
        }
        return 0;
    }

    static void Thickness(string name, ScanSession s)
    {
        var off = s.SurfaceOffsets().Select(o => Math.Abs(o.Offset)).Order().ToArray();
        if (off.Length == 0)
        {
            Console.WriteLine($"spessore {name}: niente");
            return;
        }
        Console.WriteLine(string.Create(Inv, $"spessore {name}: scarto dei segmenti dalla superficie p50 {off[off.Length / 2]:0.000} mm, p90 {off[off.Length * 9 / 10]:0.000}, p99 {off[off.Length * 99 / 100]:0.000} ({off.Length} segmenti)"));
    }

    static double Angle(Pose a, Pose b)
    {
        double tr = 0;
        for (int i = 0; i < 9; i++)
            tr += a.R[i] * b.R[i];
        return Math.Acos(Math.Clamp((tr - 1) / 2, -1, 1)) * 180 / Math.PI;
    }

    static void Compare(string label, List<FrameData> frames, Pose?[] gt, Pose?[] sh, double zref, out Pose? bestFit)
    {
        bestFit = null;
        var common = Enumerable.Range(0, frames.Count).Where(i => gt[i] is not null && sh[i] is not null).ToArray();
        int gtN = gt.Count(p => p is not null), shN = sh.Count(p => p is not null);
        if (common.Length < 10)
        {
            Console.WriteLine($"  {label}: solo {common.Length} fotogrammi agganciati da tutti e due");
            return;
        }
        var c = new V3(0, 0, zref);
        V3[] probe = [c, c + new V3(60, 0, 0), c + new V3(0, 60, 0)];
        // 1) legata all'inizio: le due traiettorie coincidono sul primo fotogramma comune, poi si guarda quanto si staccano
        var g0 = gt[common[0]]!.Value.Then(sh[common[0]]!.Value.Inverse());
        // 2) allineamento migliore su tutta la traiettoria
        var a = new List<V3>();
        var b = new List<V3>();
        foreach (int i in common)
            foreach (var p in probe)
            {
                a.Add(sh[i]!.Value.Apply(p));
                b.Add(gt[i]!.Value.Apply(p));
            }
        var gb = Pose.Fit(a, b);
        bestFit = gb;
        void Stats(string what, Pose g)
        {
            var et = new double[common.Length];
            var er = new double[common.Length];
            for (int k = 0; k < common.Length; k++)
            {
                var pg = gt[common[k]]!.Value;
                var ps = g.Then(sh[common[k]]!.Value);
                et[k] = pg.Apply(c).DistanceTo(ps.Apply(c));
                er[k] = Angle(pg, ps);
            }
            var st = et.Order().ToArray();
            var sr = er.Order().ToArray();
            int tail = Math.Min(20, common.Length);
            Console.WriteLine(string.Create(Inv, $"  {label}, {what}: posizione mm p50 {st[st.Length / 2]:0.00} p90 {st[st.Length * 9 / 10]:0.00} max {st[^1]:0.00}; rotazione gradi p50 {sr[sr.Length / 2]:0.00} p90 {sr[sr.Length * 9 / 10]:0.00} max {sr[^1]:0.00}; ultimi {tail} fotogrammi: {et[^tail..].Average():0.00} mm, {er[^tail..].Average():0.00} gradi"));
            if (what.StartsWith("legata"))
            {
                // andamento nel tempo: 10 tratti
                var parts = new List<string>();
                for (int q = 0; q < 10; q++)
                {
                    int k0 = q * common.Length / 10, k1 = Math.Max(k0 + 1, (q + 1) * common.Length / 10);
                    parts.Add(string.Create(Inv, $"{frames[common[k0]].Time:0}s:{et[k0..k1].Average():0.0}"));
                }
                Console.WriteLine($"    deriva nel tempo (mm): {string.Join("  ", parts)}");
            }
        }
        Console.WriteLine($"  {label}: marker {gtN}, forma {shN}, comuni {common.Length}");
        // fotogrammi persi dalla forma: quanti erano comunque davanti a una zona gia' vista (posa vera vicina a quella
        // di un fotogramma agganciato prima)? Quelli si potevano ritrovare; gli altri guardavano una zona nuova.
        {
            int lost = 0, near = 0, close = 0;
            var seen = new List<Pose>();
            for (int i = 0; i < frames.Count; i++)
            {
                if (gt[i] is not { } pg)
                    continue;
                if (sh[i] is not null)
                {
                    if (i % 3 == 0)
                        seen.Add(pg);
                    continue;
                }
                if (seen.Count == 0)
                    continue;
                lost++;
                double best = double.MaxValue, bestA = 0;
                foreach (var q in seen)
                {
                    double d = q.Apply(c).DistanceTo(pg.Apply(c)) + 60 * Angle(q, pg) * Math.PI / 180;
                    if (d < best)
                    {
                        best = d;
                        bestA = Angle(q, pg);
                    }
                }
                if (best < 20 && bestA < 12)
                    near++;
                if (best < 6 && bestA < 4)
                    close++;
            }
            Console.WriteLine($"  {label}: persi dalla forma con i marker agganciati {lost}; di questi davanti a una vista gia' fatta: {close} (entro ~6 mm e 4 gradi), {near} (entro ~20 mm e 12 gradi)");
        }
        // METRO_EVAL_TRACE=file: per ogni fotogramma comune, errore (legato all'inizio) e errore del passo dal precedente
        if (Environment.GetEnvironmentVariable("METRO_EVAL_TRACE") is { Length: > 0 } tr && label == "dal vivo")
        {
            using var w = new StreamWriter(tr);
            w.WriteLine("frame,t,err_mm,err_deg,step_gt_mm,step_err_mm");
            for (int k = 0; k < common.Length; k++)
            {
                int i = common[k];
                var pg = gt[i]!.Value;
                var ps = g0.Then(sh[i]!.Value);
                double stepGt = 0, stepErr = 0;
                if (k > 0 && common[k - 1] == i - 1)
                {
                    // moto relativo (nel sistema dello scanner) dal fotogramma prima: vero e stimato
                    var dg = gt[i - 1]!.Value.Inverse().Then(pg);
                    var ds = sh[i - 1]!.Value.Inverse().Then(sh[i]!.Value);
                    stepGt = dg.Apply(c).DistanceTo(c);
                    stepErr = dg.Apply(c).DistanceTo(ds.Apply(c));
                }
                w.WriteLine(string.Create(Inv, $"{i},{frames[i].Time:0.000},{pg.Apply(c).DistanceTo(ps.Apply(c)):0.000},{Angle(pg, ps):0.000},{stepGt:0.000},{stepErr:0.000}"));
            }
        }
        Stats("legata all'inizio", g0);
        Stats("allineamento migliore", gb);
    }
}
