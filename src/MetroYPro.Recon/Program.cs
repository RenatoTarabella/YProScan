using MetroYPro.Core;
using OpenCvSharp;

Cv2.SetNumThreads(4); // non occupare tutti i core

// metro-recon check <camparam.yaml> <fotogramma.jpg> <cartella_out>
//   confronta la rettifica calcolata con quella dello scanner e salva le immagini rettificate

// metro-recon scan <camparam.yaml> <laser_planes.json> <cartella_fotogrammi> <ogni_n> <out.ply>
//   pipeline completa in C# (come l'app): fotogrammi -> pose -> nuvola filtrata -> PLY

// metro-recon align <sorgente.ply> <destinazione.ply> <unione.ply>
//   allinea la prima nuvola sulla seconda (assi principali + ICP) e salva l'unione

if (args.Length >= 4 && args[0] == "align")
{
    var (ax, an) = Ply.Load(args[1]);
    var (bx, bn) = Ply.Load(args[2]);
    var asw = System.Diagnostics.Stopwatch.StartNew();
    var res = CloudAlign.Align(ax, bx, new Progress<string>(Console.WriteLine));
    Console.WriteLine($"allineamento in {asw.ElapsedMilliseconds} ms: sovrapposizione {res.Overlap:P0}, rms {res.Rms:0.000} mm");
    var (scale, r0, r1) = CloudAlign.ScaleCheck(ax, bx, res.Pose);
    Console.WriteLine($"scala della prima rispetto alla seconda: {scale:0.00000} (rms {r0:0.000} -> {r1:0.000} mm con la scala)");
    var (tx, tn) = CloudAlign.Transform(ax, an ?? [], res.Pose);
    var ed = new EditableCloud(bx, bn ?? []);
    ed.Append(tx, tn);
    Ply.Save(args[3], ed.Xyz, ed.Normals);
    return 0;
}

// metro-recon pairtest <nuvola.ply> [coppie=4] [errore_mm=2] [prove=5] [sovrapposizione=0.3] [auto]
//   prova dell'unione a mano: la nuvola divisa in due meta' lungo l'asse piu' lungo (con una fascia in comune),
//   la seconda spostata con una posa nota + rumore 0,05 mm; coppie di punti scelte nella fascia con un errore
//   (da meta' a tutto errore_mm, direzione a caso, poi il punto vero piu' vicino come fa il clic);
//   stampa l'errore della posa trovata con le sole coppie e dopo l'ICP. "auto": anche l'allineamento automatico.

if (args.Length >= 2 && args[0] == "pairtest")
{
    var inv = System.Globalization.CultureInfo.InvariantCulture;
    var (all, _) = Ply.Load(args[1]);
    int nPairs = args.Length > 2 ? int.Parse(args[2], inv) : 4;
    double pickErr = args.Length > 3 ? double.Parse(args[3], inv) : 2.0;
    int trials = args.Length > 4 ? int.Parse(args[4], inv) : 5;
    double ov = args.Length > 5 ? double.Parse(args[5], inv) : 0.3;
    bool auto = args.Contains("auto");
    int n = all.Length / 3;
    // asse piu' lungo dell'ingombro
    var lo = new double[] { double.MaxValue, double.MaxValue, double.MaxValue };
    var hi = new double[] { double.MinValue, double.MinValue, double.MinValue };
    for (int i = 0; i < n; i++)
        for (int a = 0; a < 3; a++)
        {
            lo[a] = Math.Min(lo[a], all[3 * i + a]);
            hi[a] = Math.Max(hi[a], all[3 * i + a]);
        }
    int ax0 = 0;
    for (int a = 1; a < 3; a++)
        if (hi[a] - lo[a] > hi[ax0] - lo[ax0])
            ax0 = a;
    // tagli sui quantili (non sull'ingombro: pochi punti lontani sposterebbero la fascia)
    var along = new float[n];
    for (int i = 0; i < n; i++)
        along[i] = all[3 * i + ax0];
    Array.Sort(along);
    double len = along[(int)(n * 0.98)] - along[(int)(n * 0.02)];
    double cutA = along[Math.Min(n - 1, (int)(n * (0.5 + ov / 2)))], cutB = along[(int)(n * (0.5 - ov / 2))];
    var ia = Enumerable.Range(0, n).Where(i => all[3 * i + ax0] < cutA).ToArray();
    var ib = Enumerable.Range(0, n).Where(i => all[3 * i + ax0] > cutB).ToArray();
    var dstXyz = new float[ia.Length * 3];
    for (int k = 0; k < ia.Length; k++)
        Array.Copy(all, 3 * ia[k], dstXyz, 3 * k, 3);
    var band = Enumerable.Range(0, ia.Length).Where(k => dstXyz[3 * k + ax0] > cutB).ToArray();
    Console.WriteLine($"{Path.GetFileName(args[1])}: {n:N0} punti, ingombro {hi[0] - lo[0]:0} x {hi[1] - lo[1]:0} x {hi[2] - lo[2]:0} mm; " +
        $"A {ia.Length:N0}, B {ib.Length:N0}, fascia in comune {band.Length:N0} ({(double)band.Length / ib.Length:P0} di B); " +
        $"{nPairs} coppie, errore di scelta {pickErr / 2:0.0}-{pickErr:0.0} mm");

    V3 P(float[] x, int i) => new(x[3 * i], x[3 * i + 1], x[3 * i + 2]);
    double Gauss(Random r) => Math.Sqrt(-2 * Math.Log(1 - r.NextDouble())) * Math.Cos(2 * Math.PI * r.NextDouble());
    V3 Dir(Random r)
    {
        while (true)
        {
            var v = new V3(2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1, 2 * r.NextDouble() - 1);
            if (v.Length is > 0.1 and <= 1)
                return v * (1 / v.Length);
        }
    }
    // errore di una posa rispetto a quella vera: angolo della rotazione residua, spostamento rms e massimo sui punti di B
    (double Deg, double Rms, double Max) Err(Pose est, Pose truth, float[] src)
    {
        var dr = est.Then(truth.Inverse());
        double tr = dr.R[0] + dr.R[4] + dr.R[8];
        double deg = Math.Acos(Math.Clamp((tr - 1) / 2, -1, 1)) * 180 / Math.PI;
        double sum = 0, max = 0;
        int m = src.Length / 3, step = Math.Max(1, m / 20000), cnt = 0;
        for (int i = 0; i < m; i += step, cnt++)
        {
            double e = est.Apply(P(src, i)).DistanceTo(truth.Apply(P(src, i)));
            sum += e * e;
            max = Math.Max(max, e);
        }
        return (deg, Math.Sqrt(sum / cnt), max);
    }

    var sums = new double[9];
    int rejectedCount = 0;
    for (int trial = 0; trial < trials; trial++)
    {
        var rnd = new Random(1000 + trial);
        // posa vera di B (da B ad A): rotazione tra 30 e 180 gradi attorno a un asse a caso, spostamento fino a 300 mm
        var axis = Dir(rnd);
        double ang = (30 + 150 * rnd.NextDouble()) * Math.PI / 180, c = Math.Cos(ang), s = Math.Sin(ang), t1 = 1 - c;
        double[] R =
        [
            c + axis.X * axis.X * t1, axis.X * axis.Y * t1 - axis.Z * s, axis.X * axis.Z * t1 + axis.Y * s,
            axis.Y * axis.X * t1 + axis.Z * s, c + axis.Y * axis.Y * t1, axis.Y * axis.Z * t1 - axis.X * s,
            axis.Z * axis.X * t1 - axis.Y * s, axis.Z * axis.Y * t1 + axis.X * s, c + axis.Z * axis.Z * t1,
        ];
        var truth = new Pose(R, Dir(rnd) * (300 * rnd.NextDouble()));
        var back = truth.Inverse();
        var srcXyz = new float[ib.Length * 3];
        for (int k = 0; k < ib.Length; k++)
        {
            var q = back.Apply(P(all, ib[k])) + new V3(Gauss(rnd), Gauss(rnd), Gauss(rnd)) * 0.05;
            srcXyz[3 * k] = (float)q.X; srcXyz[3 * k + 1] = (float)q.Y; srcXyz[3 * k + 2] = (float)q.Z;
        }
        // coppie: un punto di A nella fascia, e su B il punto piu' vicino a quello vero spostato dell'errore di scelta
        var pa = new List<V3>();
        var pb = new List<V3>();
        while (pa.Count < nPairs)
        {
            var a = P(dstXyz, band[rnd.Next(band.Length)]);
            if (pa.Any(q => q.DistanceTo(a) < len * 0.08))
                continue;                   // chi sceglie a mano non mette due punti attaccati
            var want = a + Dir(rnd) * (pickErr * (0.5 + 0.5 * rnd.NextDouble()));
            int bestK = 0;
            double bestD = double.MaxValue;
            for (int k = 0; k < ib.Length; k++)
                if (P(all, ib[k]).DistanceTo(want) is var dd && dd < bestD)
                    (bestD, bestK) = (dd, k);
            pa.Add(a);
            pb.Add(P(srcXyz, bestK));
        }
        var sw = System.Diagnostics.Stopwatch.StartNew();
        CloudAlign.ManualResult res;
        try
        {
            res = CloudAlign.AlignFromPairs(srcXyz, dstXyz, pb, pa);
        }
        catch (ArgumentException ex)
        {
            Console.WriteLine($"prova {trial}: {ex.Message}");
            continue;
        }
        var e0 = Err(res.Picked, truth, srcXyz);
        var e1 = Err(res.Refined.Pose, truth, srcXyz);
        if (res.RefineRejected)
            rejectedCount++;
        Console.WriteLine(string.Create(inv, $"prova {trial} (rot. vera {ang * 180 / Math.PI:0} gradi): coppie rms {res.PickRms:0.00} mm | " +
            $"solo coppie: rot {e0.Deg:0.000} gradi, spost. rms {e0.Rms:0.000} max {e0.Max:0.000} mm | " +
            $"dopo ICP: rot {e1.Deg:0.000} gradi, spost. rms {e1.Rms:0.000} max {e1.Max:0.000} mm, " +
            $"sovrapp. {res.Refined.Overlap:P0}, rms ICP {res.Refined.Rms:0.000} mm{(res.RefineRejected ? " SCARTATO" : "")} | {sw.ElapsedMilliseconds} ms"));
        double[] v = [e0.Deg, e0.Rms, e0.Max, e1.Deg, e1.Rms, e1.Max, 1, 0, 0];
        for (int k = 0; k < 7; k++)
            sums[k] += v[k];
        if (auto)
        {
            sw.Restart();
            var ar = CloudAlign.Align(srcXyz, dstXyz);
            var e2 = Err(ar.Pose, truth, srcXyz);
            Console.WriteLine(string.Create(inv, $"         automatico: rot {e2.Deg:0.000} gradi, spost. rms {e2.Rms:0.000} max {e2.Max:0.000} mm, " +
                $"sovrapp. {ar.Overlap:P0} | {sw.ElapsedMilliseconds} ms"));
        }
    }
    if (sums[6] > 0)
        Console.WriteLine(string.Create(inv, $"media su {sums[6]:0} prove: solo coppie rot {sums[0] / sums[6]:0.000} gradi, spost. rms {sums[1] / sums[6]:0.000} " +
            $"max {sums[2] / sums[6]:0.000} mm -> dopo ICP rot {sums[3] / sums[6]:0.000} gradi, spost. rms {sums[4] / sums[6]:0.000} max {sums[5] / sums[6]:0.000} mm" +
            $" (ICP scartato {rejectedCount} volte)"));
    return 0;
}

// metro-recon ffcheck <camparam.yaml> <cartella_fNNNN.bin>
//   Full Field su tavola a cerchi scuri: profondita' stereo dei cerchi (nostra taratura) contro quella dello scanner

if (args.Length >= 3 && args[0] == "ffcheck")
{
    using var fc = new StereoCalibration(args[1]);
    var ffp = new FullFieldProcessor(fc);
    var all = new List<(double Zs, double Zf, double Dy, double X, double Y)>();
    foreach (var file in Directory.GetFiles(args[2], "*.bin").Order())
    {
        var data = File.ReadAllBytes(file);
        if (!FullFieldFrame.IsFullField(data))
            continue;
        var res = ffp.CheckDots(data);
        if (res.Count < 5)
            continue;
        var ratio = res.Select(r => r.Zf / r.Zs).Order().ToArray();
        var dy = res.Select(r => r.Dy).Order().ToArray();
        Console.WriteLine($"{Path.GetFileName(file)}: cerchi {res.Count}, z stereo {res.Average(r => r.Zs):0.0}, scanner/stereo mediana {ratio[ratio.Length / 2]:0.0000}, dy mediana {dy[dy.Length / 2]:0.00} px");
        all.AddRange(res);
    }
    if (all.Count > 0)
    {
        var rr = all.Select(r => r.Zf - r.Zs).Order().ToArray();
        Console.WriteLine($"totale {all.Count} cerchi: scanner - stereo mediana {rr[rr.Length / 2]:0.000} mm, 10-90% {rr[rr.Length / 10]:0.000} .. {rr[rr.Length * 9 / 10]:0.000}");
        // dipendenza dalla posizione nell'immagine: retta in X e Y
        var a = all.Select(r => r.Zf / r.Zs).ToArray();
        Console.WriteLine($"rapporto per zona: sinistra {all.Where(r => r.X < 800).Average(r => r.Zf / r.Zs):0.0000}, destra {all.Where(r => r.X >= 800).Average(r => r.Zf / r.Zs):0.0000}, sopra {all.Where(r => r.Y < 600).Average(r => r.Zf / r.Zs):0.0000}, sotto {all.Where(r => r.Y >= 600).Average(r => r.Zf / r.Zs):0.0000}");
    }
    return 0;
}

// metro-recon ffpairs <camparam.yaml> <cartella_bin>: aggancio di ogni fotogramma Full Field sul precedente (diagnosi)
if (args.Length >= 3 && args[0] == "ffpairs")
{
    using var pc = new StereoCalibration(args[1]);
    var pp = new FullFieldProcessor(pc);
    var fl = Directory.GetFiles(args[2], "*.bin").Order().ToArray();
    FrameData? prevFd = null;
    foreach (var file in fl)
    {
        var bytes = File.ReadAllBytes(file);
        if (!FullFieldFrame.IsFullField(bytes))
            continue;
        var fd = pp.Process(bytes, 0);
        if (prevFd is not null && prevFd.Markers.Length >= 10)
        {
            var reg = new MarkerRegistration();
            reg.Track(prevFd.Markers);
            var pose = reg.Track(fd.Markers);
            Console.WriteLine($"{Path.GetFileName(file)}: marker {prevFd.Markers.Length}->{fd.Markers.Length}, " +
                (pose is { } ps ? $"agganciato, spostamento {ps.T.Length:0.0} mm" : "NON agganciato"));
        }
        prevFd = fd;
    }
    return 0;
}

// metro-recon ffmatch <camparam.yaml> <fotogramma.bin> <out.png>: marker trovati e coppie sinistra/destra (diagnosi)
if (args.Length >= 4 && args[0] == "ffmatch")
{
    using var qc = new StereoCalibration(args[1]);
    var ffq = new FullFieldFrame(File.ReadAllBytes(args[2]));
    using var l8 = ffq.Ir(0);
    using var r8 = ffq.Ir(1);
    using var lq = new Mat();
    using var rq = new Mat();
    Cv2.Resize(l8, lq, new Size(1600, 1200), 0, 0, InterpolationFlags.Linear);
    Cv2.Resize(r8, rq, new Size(1600, 1200), 0, 0, InterpolationFlags.Linear);
    var mlq = Markers.Find(lq);
    var mrq = Markers.Find(rq);
    double f = qc.F, B = qc.Baseline, dcx = qc.DeltaCx;
    double maxDyQ = double.TryParse(Environment.GetEnvironmentVariable("METRO_MAXDY"), System.Globalization.CultureInfo.InvariantCulture, out double mdq) ? mdq : 1.5;
    var pairs = Markers.Match(mlq, mrq, maxDyQ, dx => dx + dcx > f * B / 1000 && dx + dcx < f * B / 120);
    using var both = new Mat();
    Cv2.HConcat([lq, rq], both);
    using var col = new Mat();
    Cv2.CvtColor(both, col, ColorConversionCodes.GRAY2BGR);
    foreach (var (c, rr) in mlq) Cv2.Circle(col, (Point)c, (int)rr + 4, new Scalar(0, 255, 0), 2);
    foreach (var (c, rr) in mrq) Cv2.Circle(col, new Point((int)c.X + 1600, (int)c.Y), (int)rr + 4, new Scalar(0, 255, 0), 2);
    foreach (var (pl, pr) in pairs)
        Cv2.Line(col, (Point)pl, new Point((int)pr.X + 1600, (int)pr.Y), new Scalar(0, 0, 255), 1);
    Cv2.ImWrite(args[3], col);
    Console.WriteLine($"sinistra {mlq.Count}, destra {mrq.Count}, coppie {pairs.Count}; dcx {dcx:0.0}");
    foreach (var (pl, pr) in pairs.OrderBy(p => p.L.Y))
        Console.WriteLine($"  L {pl.X,7:0.0} {pl.Y,7:0.0}  R {pr.X,7:0.0} {pr.Y,7:0.0}  z {f * B / (pl.X - pr.X + dcx),6:0.0}");
    return 0;
}

// metro-recon ffsgbm <camparam.yaml> <fotogramma.bin> <out.png>: stereo SGBM sulle immagini IR col motivo (2, 3)
if (args.Length >= 4 && args[0] == "ffsgbm")
{
    using var gc = new StereoCalibration(args[1]);
    var ffg = new FullFieldFrame(File.ReadAllBytes(args[2]));
    using var lp2 = ffg.Ir(2);
    using var rp2 = ffg.Ir(3);
    double fg = gc.F / 2, Bg = gc.Baseline, dcxg = gc.DeltaCx / 2;
    // disparita' a 800x600: d = xl - xr; z = f B / (d + dcx). 200..400 mm
    int dMin = (int)Math.Floor(fg * Bg / 420 - dcxg), dMax = (int)Math.Ceiling(fg * Bg / 190 - dcxg);
    int nd = ((dMax - dMin) / 16 + 1) * 16;
    Console.WriteLine($"disparita' {dMin}..{dMin + nd} (dcx {dcxg:0.0})");
    // xl - xr puo' essere negativa: l'immagine destra si sposta a sinistra di shift (d = D - shift)
    int shift = dMin < 0 ? -dMin : 0;
    using var rs = new Mat(rp2.Size(), rp2.Type(), Scalar.All(0));
    if (shift > 0)
        rp2[new Rect(shift, 0, 800 - shift, 600)].CopyTo(rs[new Rect(0, 0, 800 - shift, 600)]);
    else
        rp2.CopyTo(rs);
    int bs = int.TryParse(Environment.GetEnvironmentVariable("METRO_SGBM_BS"), out int bsv) ? bsv : 7;
    using var sg = StereoSGBM.Create(Math.Max(0, dMin + shift), nd, bs, 8 * bs * bs, 32 * bs * bs, 1, 0, 5, 100, 1, StereoSGBMMode.SGBM);
    using var disp = new Mat();
    sg.Compute(lp2, rs, disp);
    int valid = 0, onDepth = 0, both = 0;
    var dz = new List<double>();
    using var outIm = new Mat(600, 800, MatType.CV_8UC1, Scalar.All(0));
    for (int y = 0; y < 600; y++)
        for (int x = 0; x < 800; x++)
        {
            short dv = disp.At<short>(y, x);
            double zs = double.NaN;
            if (dv > 0)
            {
                double d = dv / 16.0 - shift;
                zs = fg * Bg / (d + dcxg);
                if (zs > 150 && zs < 500) { valid++; outIm.Set(y, x, (byte)Math.Clamp((zs - 200) / 200 * 230 + 25, 0, 255)); }
                else zs = double.NaN;
            }
            double zf = ffg.Depth(x, y);
            if (zf > 0) onDepth++;
            if (zf > 0 && !double.IsNaN(zs)) { both++; dz.Add(zs - zf); }
        }
    dz.Sort();
    Console.WriteLine($"SGBM validi {100.0 * valid / 480000:0.0}%, scanner {100.0 * onDepth / 480000:0.0}%, entrambi {both}; differenza mediana {(dz.Count > 0 ? dz[dz.Count / 2] : double.NaN):0.000} mm, 10-90% {(dz.Count > 10 ? dz[dz.Count / 10] : 0):0.00} .. {(dz.Count > 10 ? dz[dz.Count * 9 / 10] : 0):0.00}");
    Cv2.ImWrite(args[3], outIm);
    return 0;
}

// metro-recon capture <cross|parallel|single|fullfield> <general|dark|shiny> <esposizione|-> <secondi> <cartella>
//   avvia lo scanner come l'app e salva i fotogrammi (f00000_0000.000.jpg/.bin)
if (args.Length >= 6 && args[0] == "capture")
{
    var mode = args[1] switch { "parallel" => ScannerClient.ScanMode.Parallel, "single" => ScannerClient.ScanMode.Single,
        "fullfield" => ScannerClient.ScanMode.FullField, _ => ScannerClient.ScanMode.Cross };
    var obj = args[2] switch { "dark" => ScannerClient.ObjectType.Dark, "shiny" => ScannerClient.ObjectType.Shiny, _ => ScannerClient.ObjectType.General };
    int? exp = args[3] == "-" ? null : int.Parse(args[3]);
    double secs = double.Parse(args[4], System.Globalization.CultureInfo.InvariantCulture);
    Directory.CreateDirectory(args[5]);
    using var client = new ScannerClient();
    var clog = new Progress<string>(m => { if (Environment.GetEnvironmentVariable("METRO_CAPLOG") == "1") Console.WriteLine(m); });
    using var cts = new CancellationTokenSource();
    Stream stream = mode == ScannerClient.ScanMode.FullField
        ? await client.StartFullFieldAsync(exp ?? ScannerClient.FullFieldExposure, clog, cts.Token)
        : await client.StartLaserScanAsync(mode, clog, cts.Token);
    await Task.Delay(2000);
    if (mode == ScannerClient.ScanMode.FullField)
        await client.ApplyFullFieldAsync(exp ?? ScannerClient.FullFieldExposure, clog, cts.Token);
    else
        await client.ApplyScanSettingsAsync(mode, obj, false, exp, clog, cts.Token);
    var reader = new FrameReader(stream);
    var sw = System.Diagnostics.Stopwatch.StartNew();
    int saved = 0;
    cts.CancelAfter(TimeSpan.FromSeconds(secs + 1));
    try
    {
        while (sw.Elapsed.TotalSeconds < secs && await reader.ReadAsync(cts.Token) is { } fr)
        {
            File.WriteAllBytes(Path.Combine(args[5], $"f{fr.Index:00000}_{fr.Time.TotalSeconds:0000.000}.{(fr.IsJpeg ? "jpg" : "bin")}"), fr.Data);
            saved++;
        }
    }
    catch (OperationCanceledException) { }
    stream.Dispose();
    try { await client.StopLightAsync(); } catch { }   // niente close_stream_all: fa riavviare lo scanner
    Console.WriteLine($"{args[1]} {args[2]} esposizione {args[3]}: {saved} fotogrammi in {sw.Elapsed.TotalSeconds:0.0} s");
    return 0;
}

// metro-recon lasertest <camparam.yaml> <laser_planes.json> <cartella> [salta_primi_s]
//   scanner fermo: punti laser per fotogramma e rumore nel tempo della profondita' sugli stessi pixel
if (args.Length >= 4 && args[0] == "lasertest")
{
    using var tc = new StereoCalibration(args[1]);
    var tp = new FrameProcessor(tc, new LaserPlanes(args[2]));
    double skip = args.Length > 4 ? double.Parse(args[4], System.Globalization.CultureInfo.InvariantCulture) : 3;
    var tfiles = Directory.GetFiles(args[3], "*.jpg").Order().ToArray();
    var acc = new Dictionary<long, (double S, double S2, int N)>();
    var counts = new List<int>();
    var sure = new List<double>();
    foreach (var file in tfiles)
    {
        var nm = Path.GetFileNameWithoutExtension(file);
        double t = double.Parse(nm[(nm.IndexOf('_') + 1)..], System.Globalization.CultureInfo.InvariantCulture);
        if (t < skip)
            continue;
        var fd = tp.Process(File.ReadAllBytes(file), t);
        int n = 0, ns = 0;
        foreach (var seg in fd.Segments)
        {
            for (int i = 0; i < seg.U.Length; i++)
            {
                double z = seg.Depth[0][i];
                if (!(z > 120 && z < 1000))
                    continue;
                n++;
                if (seg.IsSure) ns++;
                // pixel: u, v normalizzati -> chiave intera (1/4 px a f=1814)
                long key = ((long)Math.Round(seg.U[i] * 7256) << 32) ^ (long)Math.Round(seg.V[i] * 1814);
                acc[key] = acc.TryGetValue(key, out var a) ? (a.S + z, a.S2 + z * z, a.N + 1) : (z, z * z, 1);
            }
        }
        counts.Add(n);
        sure.Add(n == 0 ? 0 : (double)ns / n);
    }
    var sd = acc.Values.Where(a => a.N >= 5).Select(a => Math.Sqrt(Math.Max(0, a.S2 / a.N - (a.S / a.N) * (a.S / a.N)))).Order().ToArray();
    counts.Sort();
    Console.WriteLine(FormattableString.Invariant($"fotogrammi {counts.Count}, punti per fotogramma mediana {(counts.Count > 0 ? counts[counts.Count / 2] : 0)}, sicuri {(sure.Count > 0 ? sure.Average() * 100 : 0):0}%, pixel ripetuti {sd.Length}, rumore nel tempo mediana {(sd.Length > 0 ? sd[sd.Length / 2] : double.NaN):0.000} mm, 90% {(sd.Length > 0 ? sd[sd.Length * 9 / 10] : double.NaN):0.000}"));
    return 0;
}

// metro-recon maskdebug <camparam.yaml> <fotogramma.jpg> <out.png>
//   camera sinistra rettificata: marker trovati (cerchio verde = maschera), punti laser tenuti (rosso) e tolti (blu)

// metro-recon filltest [anelli=90]: una sfera di raggio 30 mm con una calotta tolta; quanto la toppa si allontana dalla sfera
if (args.Length >= 1 && args[0] == "filltest")
{
    foreach (double capDeg in new[] { 15.0, 30.0, 50.0 })
    {
        const double Rad = 30;
        // spigoli quasi uguali attorno al buco (come nelle mesh vere): tanti spicchi quanti ne servono a quella latitudine
        int rings = args.Length > 1 ? int.Parse(args[1]) : 90, segs = Math.Max(12, (int)Math.Round(2 * rings * Math.Sin(capDeg * Math.PI / 180)));
        var vv = new List<float>();
        var tt = new List<int>();
        // anelli di latitudine dalla calotta tolta (in alto) fino al polo sud
        int first = (int)Math.Round(capDeg / 180 * rings);
        var idx = new int[rings + 1, segs];
        for (int lat = first; lat < rings; lat++)
            for (int sgm = 0; sgm < segs; sgm++)
            {
                double th = Math.PI * lat / rings, ph = 2 * Math.PI * sgm / segs;
                idx[lat, sgm] = vv.Count / 3;
                vv.Add((float)(Rad * Math.Sin(th) * Math.Cos(ph))); vv.Add((float)(Rad * Math.Sin(th) * Math.Sin(ph))); vv.Add((float)(Rad * Math.Cos(th)));
            }
        int south = vv.Count / 3;
        vv.Add(0); vv.Add(0); vv.Add((float)-Rad);
        for (int lat = first; lat < rings - 1; lat++)
            for (int sgm = 0; sgm < segs; sgm++)
            {
                int a = idx[lat, sgm], b = idx[lat, (sgm + 1) % segs], c = idx[lat + 1, sgm], d = idx[lat + 1, (sgm + 1) % segs];
                tt.Add(a); tt.Add(c); tt.Add(b);
                tt.Add(b); tt.Add(c); tt.Add(d);
            }
        for (int sgm = 0; sgm < segs; sgm++)
        {
            tt.Add(idx[rings - 1, sgm]); tt.Add(south); tt.Add(idx[rings - 1, (sgm + 1) % segs]);
        }
        var open = new TriMesh([.. vv], [.. tt]);
        foreach (bool flat in new[] { true, false })
        {
            MeshBuilder.FlatFill = flat;
            var sw2 = System.Diagnostics.Stopwatch.StartNew();
            var filled = MeshBuilder.FillHoles(open);
            double worst = 0, sum = 0;
            int nNew = filled.Vertices.Length / 3 - open.Vertices.Length / 3;
            for (int i = open.Vertices.Length / 3; i < filled.Vertices.Length / 3; i++)
            {
                double rr = Math.Sqrt(filled.Vertices[3 * i] * filled.Vertices[3 * i] + filled.Vertices[3 * i + 1] * filled.Vertices[3 * i + 1] + filled.Vertices[3 * i + 2] * filled.Vertices[3 * i + 2]);
                worst = Math.Max(worst, Math.Abs(rr - Rad));
                sum += Math.Abs(rr - Rad);
            }
            double holeDiam = 2 * Rad * Math.Sin(Math.PI * first / rings);
            Console.WriteLine(FormattableString.Invariant($"buco di {holeDiam:0} mm su sfera da 60 mm ({segs} spigoli), toppa {(flat ? "piatta" : "curva ")}: {nNew} vertici nuovi, distanza dalla sfera massima {worst:0.00} mm, media {sum / Math.Max(1, nNew):0.00} mm ({sw2.ElapsedMilliseconds} ms)"));
        }
    }
    MeshBuilder.FlatFill = false;
    return 0;
}

// metro-recon calibrate <camparam.yaml> <piani_di_partenza.json> <cartella_mattonella> <out.json> [ogni_n=3]
//   taratura dei piani laser come la fa l'app: mattonella di ceramica, ventaglio + correzione per pixel
if (args.Length >= 5 && args[0] == "calibrate")
{
    using var cc = new StereoCalibration(args[1]);
    var calib = new LaserCalibrator(cc);
    var cfiles = Directory.GetFiles(args[3], "*.jpg").Order().ToArray();
    int cevery = args.Length > 5 ? int.Parse(args[5]) : 3;
    var csw = System.Diagnostics.Stopwatch.StartNew();
    for (int i = 0; i < cfiles.Length; i += cevery)
        calib.AddFrame(File.ReadAllBytes(cfiles[i]));
    Console.WriteLine(FormattableString.Invariant($"{calib.Frames} fotogrammi letti in {csw.Elapsed.TotalSeconds:0.0} s, mattonella in {calib.BoardFrames}, punti laser {calib.Points:N0}, copertura {calib.Coverage:P0}"));
    csw.Restart();
    var cres = calib.Fit(File.ReadAllText(args[2]), new Progress<string>(Console.WriteLine));
    await Task.Delay(100);
    if (cres is null)
    {
        Console.WriteLine("taratura non riuscita");
        return 1;
    }
    File.WriteAllText(args[4], cres.Json);
    Console.WriteLine(FormattableString.Invariant($"calcolo in {csw.Elapsed.TotalSeconds:0.0} s; piani {cres.Planes}/{cres.ExpectedPlanes}, scarto di prova {cres.TestRms:0.000} mm, rms dei piani mediana {cres.PlaneRmsMedian:0.000} max {cres.PlaneRmsMax:0.000}, buona: {cres.Good} -> {args[4]}"));
    return 0;
}

// metro-recon ledtest <cartella> <valore> [valore...]
//   scanner fermo, Cross Dark: per ogni valore di 0xb07 (luminosita') salva 8 fotogrammi in <cartella>/b07_<valore>
if (args.Length >= 3 && args[0] == "ledtest")
{
    using var client = new ScannerClient();
    using var cts = new CancellationTokenSource(TimeSpan.FromSeconds(120));
    var llog = new Progress<string>(_ => { });
    var stream = await client.StartLaserScanAsync(ScannerClient.ScanMode.Cross, llog, cts.Token);
    await Task.Delay(2000);
    await client.ApplyScanSettingsAsync(ScannerClient.ScanMode.Cross, ScannerClient.ObjectType.Dark, false, null, llog, cts.Token);
    var reader = new FrameReader(stream);
    string? saveDir = null;
    int saved = 0;
    var readTask = Task.Run(async () =>
    {
        try
        {
            while (await reader.ReadAsync(cts.Token) is { } fr)
            {
                var d = saveDir;
                if (d is not null && fr.IsJpeg && saved < 8)
                {
                    File.WriteAllBytes(Path.Combine(d, $"f{fr.Index:00000}.jpg"), fr.Data);
                    saved++;
                }
            }
        }
        catch (OperationCanceledException) { }
    });
    static string Reg(string a) => "zx_cmd.cgi?system_cmd=" + $"echo s {a} >/dev/rk_preisp".Replace(" ", "%20");
    await Task.Delay(1500);
    foreach (var val in args.Skip(2))
    {
        // stessa sequenza dell'app: 0xb04 1, 0xb07 valore, 0xb04 0, pausa, 0xb04 1
        string r1 = await client.CommandAsync(Reg("0xb04 1"), cts.Token, 5000);
        string r2 = await client.CommandAsync(Reg($"0xb07 {val}"), cts.Token, 5000);
        string r3 = await client.CommandAsync(Reg("0xb04 0"), cts.Token, 5000);
        await Task.Delay(450);
        string r4 = await client.CommandAsync(Reg("0xb04 1"), cts.Token, 5000);
        await Task.Delay(1500);
        var d = Path.Combine(args[1], "b07_" + val);
        Directory.CreateDirectory(d);
        saved = 0;
        saveDir = d;
        for (int w = 0; w < 40 && saved < 8; w++)
            await Task.Delay(100);
        saveDir = null;
        Console.WriteLine($"0xb07 {val}: {saved} fotogrammi; risposte {r1.Trim()} {r2.Trim()} {r3.Trim()} {r4.Trim()}");
    }
    cts.Cancel();
    await readTask;
    stream.Dispose();
    try { await client.StopLightAsync(); } catch { }   // niente close_stream_all: fa riavviare lo scanner
    return 0;
}

// metro-recon markerdiag <camparam.yaml> <cartella> <ogni>
//   statistiche dei marker (camera sinistra) su un fotogramma ogni <ogni>: una riga per marker
if (args.Length >= 4 && args[0] == "markerdiag")
{
    using var dc = new StereoCalibration(args[1]);
    var dfiles = Directory.GetFiles(args[2], "*.jpg").Order().ToArray();
    Console.WriteLine("frame,x,y,r,level,bg,noise,circ,maxin,ratio,dw,de,edge");
    for (int i = 0; i < dfiles.Length; i += int.Parse(args[3]))
    {
        using var di = Cv2.ImRead(dfiles[i], ImreadModes.Grayscale);
        var (dl, dr) = dc.Rectify(di);
        using (dl)
        using (dr)
            foreach (var d in Markers.Diagnose(dl))
            {
                double dw = Math.Sqrt(Math.Pow(d.Weighted.X - d.Moment.X, 2) + Math.Pow(d.Weighted.Y - d.Moment.Y, 2));
                double de = d.Edge is { } ee ? Math.Sqrt(Math.Pow(ee.X - d.Weighted.X, 2) + Math.Pow(ee.Y - d.Weighted.Y, 2)) : -1;
                Console.WriteLine(FormattableString.Invariant($"{i},{d.Moment.X:0.0},{d.Moment.Y:0.0},{d.Radius:0.0},{d.Level:0},{d.Background:0},{d.Noise:0.0},{d.Circularity:0.00},{d.MaxInside:0},{d.AxisRatio:0.00},{dw:0.00},{de:0.00},{(d.Edge is null ? 0 : 1)}"));
            }
    }
    return 0;
}

if (args.Length >= 4 && args[0] == "maskdebug")
{
    using var mc = new StereoCalibration(args[1]);
    using var mi = Cv2.ImRead(args[2], ImreadModes.Grayscale);
    var (ml0, mr0) = mc.Rectify(mi);
    using (ml0)
    using (mr0)
    {
        var mk = Markers.Find(ml0);
        var pk = LaserPeaks.Find(ml0);
        using var mmask = Markers.Mask(ml0);
        using var col = new Mat();
        Cv2.CvtColor(ml0, col, ColorConversionCodes.GRAY2BGR);
        Cv2.FindContours(mmask, out var mcont, out _, RetrievalModes.External, ContourApproximationModes.ApproxSimple);
        Cv2.DrawContours(col, mcont, -1, new Scalar(0, 200, 0), 1);
        using var k7d = Cv2.GetStructuringElement(MorphShapes.Ellipse, new Size(7, 7));
        using var opend = new Mat();
        Cv2.MorphologyEx(ml0, opend, MorphTypes.Open, k7d);
        foreach (var c in mcont)
        {
            var br = Cv2.BoundingRect(c);
            using var one = new Mat(ml0.Size(), MatType.CV_8UC1, Scalar.All(0));
            Cv2.DrawContours(one, [c], -1, Scalar.All(255), -1);
            var mean = Cv2.Mean(opend, one);
            Cv2.MinMaxLoc(opend, out _, out double mx, out _, out _, one);
            var e = Cv2.FitEllipse(c);
            Console.WriteLine($"{br.X + br.Width / 2,5} {br.Y + br.Height / 2,5}  assi {Math.Min(e.Size.Width, e.Size.Height),5:0} {Math.Max(e.Size.Width, e.Size.Height),5:0}  media {mean.Val0,5:0}  max {mx,4:0}");
        }
        int kept = 0;
        foreach (var p in pk)
        {
            bool masked = mmask.At<byte>(p.Y, (int)p.X) != 0;
            kept += masked ? 0 : 1;
            col.Set(p.Y, (int)p.X, masked ? new Vec3b(255, 80, 0) : new Vec3b(0, 0, 255));
        }
        Cv2.ImWrite(args[3], col);
        Console.WriteLine($"marker {mk.Count}, punti laser {pk.Count}, tenuti {kept}");
    }
    return 0;
}

// metro-recon marktrack <markers.csv> <fotogrammi> <tieni> <laser_planes.json>
//   solo l'aggancio sui marker, dai marker 3D salvati con METRO_MARKERS (frame,x,y,z): veloce, per provare le soglie.
//   <tieni> = frazione dei fotogrammi tenuti (1 = tutti; 0.72 imita l'app che ne salta quando e' indietro)
if (args.Length >= 5 && args[0] == "marktrack")
{
    var inv = System.Globalization.CultureInfo.InvariantCulture;
    int nf = int.Parse(args[2]);
    double keep = double.Parse(args[3], inv);
    var per = new List<V3>[nf];
    foreach (var line in File.ReadLines(args[1]))
    {
        var q = line.Split(',');
        int fi = int.Parse(q[0]);
        if (fi < nf)
            (per[fi] ??= []).Add(new V3(double.Parse(q[1], inv), double.Parse(q[2], inv), double.Parse(q[3], inv)));
    }
    var ms = new ScanSession(new LaserPlanes(args[4]));
    var live = new List<(int F, bool Ok, int N)>();
    var msw = System.Diagnostics.Stopwatch.StartNew();
    for (int i = 0; i < nf; i++)
    {
        if (keep < 1 && Math.Floor(i * keep) == Math.Floor((i - 1) * keep))
            continue;
        var mk = per[i]?.ToArray() ?? [];
        live.Add((i, ms.Add(new FrameData(i / 57.0, mk, [])), mk.Length));
    }
    Console.WriteLine($"live: fotogrammi {live.Count}, agganciati {ms.Posed}, marker {ms.MarkerCount}, ripartenze {ms.Restarts}, {msw.Elapsed.TotalSeconds:0.0} s");
    bool bins = Environment.GetEnvironmentVariable("METRO_BINS") == "1";
    if (bins)
        foreach (var g in live.GroupBy(x => x.F / 342))
            Console.WriteLine($"  t {g.Key * 6,3}-{g.Key * 6 + 6,3} s: {g.Count(x => x.Ok),3}/{g.Count(),3}  marker mediana {g.Select(x => x.N).Order().ElementAt(g.Count() / 2)}");
    void DumpPoses(string path)
    {
        var pl0 = ms.PoseList();
        File.WriteAllLines(path, live.Select((x, k) => pl0[k].P is { } q
            ? FormattableString.Invariant($"{x.F},{x.N},{q.T.X:0.###},{q.T.Y:0.###},{q.T.Z:0.###},{q.R[0]:0.#####},{q.R[1]:0.#####},{q.R[2]:0.#####},{q.R[3]:0.#####},{q.R[4]:0.#####},{q.R[5]:0.#####},{q.R[6]:0.#####},{q.R[7]:0.#####},{q.R[8]:0.#####}")
            : $"{x.F},{x.N}"));
    }
    if (Environment.GetEnvironmentVariable("METRO_POSES") is { Length: > 0 } pp0)
        DumpPoses(pp0 + ".live.csv");
    msw.Restart();
    ms.Finish();
    if (Environment.GetEnvironmentVariable("METRO_POSES") is { Length: > 0 } pp1)
        DumpPoses(pp1 + ".fin.csv");
    Console.WriteLine($"fine: agganciati {ms.Posed}, marker {ms.MarkerCount}, fusi {ms.LoopStats.Merged}, scartati {ms.Rejected}, {msw.Elapsed.TotalSeconds:0.0} s; {ms.TrackingStats()}");
    if (bins)
    {
        var pl = ms.PoseList();
        foreach (var g in live.Select((x, k) => (x.F, Ok: pl[k].P is not null)).GroupBy(x => x.F / 342))
            Console.WriteLine($"  t {g.Key * 6,3}-{g.Key * 6 + 6,3} s: {g.Count(x => x.Ok),3}/{g.Count(),3}");
    }
    // METRO_RESID=file.csv: scarti dei marker dopo la rifinitura, nel sistema della camera (come nel comando scan;
    // frame = numero d'ordine tra i fotogrammi tenuti)
    if (Environment.GetEnvironmentVariable("METRO_RESID") is { Length: > 0 } rp2)
    {
        using var rw = new StreamWriter(rp2);
        rw.WriteLine("frame,dx,dy,dz,z,i");
        foreach (var (fr, d, zz, mi) in ms.MarkerResiduals())
            rw.WriteLine(FormattableString.Invariant($"{live[fr].F},{d.X:0.####},{d.Y:0.####},{d.Z:0.####},{zz:0.#},{mi}"));
    }
    if (Environment.GetEnvironmentVariable("METRO_MAPDUMP") is { Length: > 0 } mapPath2)
        File.WriteAllLines(mapPath2, ms.MarkerMap().Select(m => FormattableString.Invariant($"{m.X:0.###},{m.Y:0.###},{m.Z:0.###}")));
    return 0;
}

// metro-recon liveview <camparam.yaml> <laser_planes.json> <cartella_fotogrammi> <prefisso_out> [rallenta] [voxel]
//   quello che la vista 3D mostrerebbe dal vivo, riga per riga (vedi LiveView.cs)
if (args.Length >= 5 && args[0] == "liveview")
    return LiveView.Run(args);
if (args.Length >= 5 && args[0] == "exbench")
    return ExBench.Run(args);

// metro-recon rtbench <camparam.yaml> <laser_planes.json> <cartella_fotogrammi> <thread> <attesa_max> [velocita']
//   come l'app dal vivo: i fotogrammi arrivano al ritmo della registrazione (tempo nel nome del file) e quelli che la
//   ricostruzione non riesce a seguire si saltano. Dice quanti ne ha elaborati e saltati, poi fa la fine scansione.
//   thread 1 e attesa 2 = l'app prima del 25/11/2026 (un core solo, in attesa solo gli ultimi 2).
if (args.Length >= 6 && args[0] == "rtbench")
{
    var inv = System.Globalization.CultureInfo.InvariantCulture;
    using var bc = new StereoCalibration(args[1]);
    var blp = new LaserPlanes(args[2]);
    var bproc = new FrameProcessor(bc, blp);
    var bs = new ScanSession(blp);
    var bfiles = Directory.GetFiles(args[3], "f*.jpg").Order().ToArray();
    double speed = args.Length > 6 ? double.Parse(args[6], inv) : 1;
    long tkAdd = 0, tkEx = 0;
    var pipe = new FramePipeline<(byte[] Data, double T)>(
        f =>
        {
            long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
            var d = bproc.Process(f.Data, f.T);
            Interlocked.Add(ref tkEx, System.Diagnostics.Stopwatch.GetTimestamp() - t0);
            return d;
        },
        d =>
        {
            long t0 = System.Diagnostics.Stopwatch.GetTimestamp();
            bs.Add(d);
            tkAdd += System.Diagnostics.Stopwatch.GetTimestamp() - t0;
        },
        int.Parse(args[4]), int.Parse(args[5]), ex => Console.WriteLine("errore: " + ex.Message));
    // riscaldamento (JIT, OpenCV) fuori dal tempo misurato
    bproc.Process(File.ReadAllBytes(bfiles[0]), 0);
    var clock = System.Diagnostics.Stopwatch.StartNew();
    double late = 0;
    for (int i = 0; i < bfiles.Length; i++)
    {
        var name = Path.GetFileNameWithoutExtension(bfiles[i]);
        double t = double.Parse(name[(name.IndexOf('_') + 1)..], inv);
        var bytes = File.ReadAllBytes(bfiles[i]);
        double wait = t / speed - clock.Elapsed.TotalSeconds;
        if (wait > 0)
            Thread.Sleep(TimeSpan.FromSeconds(wait));
        else
            late = Math.Max(late, -wait);
        pipe.Post((bytes, t));
    }
    while (!pipe.IsIdle)
        Thread.Sleep(20);
    double wall = clock.Elapsed.TotalSeconds, tkms = 1000.0 / System.Diagnostics.Stopwatch.Frequency;
    long done = Math.Max(1, pipe.Processed);
    Console.WriteLine(FormattableString.Invariant($"tempo reale x{speed}: {bfiles.Length} fotogrammi in {wall:0.0} s, elaborati {pipe.Processed}, saltati {pipe.Dropped} ({100.0 * pipe.Dropped / bfiles.Length:0.0}%), agganciati {bs.Posed}, marker {bs.MarkerCount}; thread {pipe.Workers}, attesa {pipe.MaxPending}"));
    Console.WriteLine(FormattableString.Invariant($"per fotogramma: estrazione {tkEx * tkms / done:0.0} ms, aggancio+nuvola {tkAdd * tkms / done:0.0} ms; ritardo massimo della lettura {late * 1000:0} ms; punti live {bs.GetPoints().Length / 3}"));
    bs.Finish();
    Console.WriteLine($"fine: agganciati {bs.Posed}, punti {bs.GetPoints().Length / 3}, marker {bs.MarkerCount}, scartati {bs.Rejected}; {bs.TrackingStats()}");
    return 0;
}

// metro-recon fftrack <camparam.yaml> <cartella_fotogrammi> <cartella_lavoro> <salti: 1,2,3,4,6> [ref]
//   aggancio sulla forma con movimenti veloci (un fotogramma ogni N): agganciati, perdite, riagganci, tempi
if (args.Length >= 5 && args[0] == "fftrack")
    return TrackBench.Run(args);
if (args.Length >= 5 && args[0] == "ffglobal")
    return TrackBench.RunGlobal(args);
// metro-recon prep <camparam.yaml> <laser_planes.json> <cartella_fotogrammi> <out.frames>
//   elabora i fotogrammi laser una volta sola (4 thread) e li salva: servono a shapeeval
if (args.Length >= 5 && args[0] == "prep")
{
    using var pc0 = new StereoCalibration(args[1]);
    var psw = System.Diagnostics.Stopwatch.StartNew();
    // METRO_GLOSSY=1: le soglie di "Dark glossy / flat faces", come nel comando scan
    if (Environment.GetEnvironmentVariable("METRO_GLOSSY") == "1")
        FrameProcessor.ForObject(true, true);
    FrameCache.Build(pc0, new LaserPlanes(args[2]), args[3], args[4], 4);
    Console.WriteLine($"{args[4]}: {new FileInfo(args[4]).Length / 1048576} MB in {psw.Elapsed.TotalSeconds:0} s");
    return 0;
}

// metro-recon shapeeval <laser_planes.json> <file.frames> [single]
//   aggancio sulla forma (senza marker) delle modalita' laser a confronto con l'aggancio sui marker: vedi ShapeEval.
//   METRO_EVAL_LIVEONLY=1 solo l'aggancio dal vivo; METRO_EVAL_KEEP=0.7 tiene 7 fotogrammi su 10 (come l'app quando
//   resta indietro); METRO_EVAL_TRACE=file.csv errore di ogni fotogramma; METRO_EVAL_PLY=prefisso salva le due nuvole;
//   METRO_SHAPEDEBUG=1 una riga per fotogramma con l'esito dell'incastro
if (args.Length >= 3 && args[0] == "shapeeval")
    return ShapeEval.Run(args[1], args[2], args.Length > 3 && args[3] == "single");


// metro-recon undotest <camparam.yaml> <laser_planes.json> <cartella_fotogrammi> <ogni_n> [secondi=5] [volte=2] [voxel=0.5]
//   prova di "Undo last 5 s": una sessione riceve tutti i fotogrammi e poi toglie gli ultimi secondi (piu' volte);
//   un'altra riceve solo i fotogrammi rimasti. Cubetti, nuvola e mappa dei marker devono venire uguali. Poi le due
//   proseguono con gli stessi fotogrammi (l'aggancio riparte dall'ultima posa rimasta) e si prova l'annulla dopo Finish.
//   Aggancio sulla forma: METRO_TRACK=forma.
if (args.Length >= 5 && args[0] == "undotest")
{
    var inv = System.Globalization.CultureInfo.InvariantCulture;
    using var uc = new StereoCalibration(args[1]);
    var ulp = new LaserPlanes(args[2]);
    var uproc = new FrameProcessor(uc, ulp);
    var uff = new FullFieldProcessor(uc);
    var ufiles = Directory.GetFiles(args[3], "*.jpg").Order().ToArray();
    bool isFf = ufiles.Length == 0;
    if (isFf)
        ufiles = Directory.GetFiles(args[3], "*.bin").Order().ToArray();
    int uevery = int.Parse(args[4]);
    double useconds = args.Length > 5 ? double.Parse(args[5], inv) : 5;
    int presses = args.Length > 6 ? int.Parse(args[6]) : 2;
    double uvoxel = args.Length > 7 ? double.Parse(args[7], inv) : 0.5;
    ScanSession Make() => isFf ? ScanSession.ForFullField(ulp, uvoxel) : new ScanSession(ulp) { Voxel = uvoxel };
    var usw = System.Diagnostics.Stopwatch.StartNew();
    var data = new List<FrameData>();
    for (int i = 0; i < ufiles.Length; i += uevery)
    {
        var name = Path.GetFileNameWithoutExtension(ufiles[i]);
        double t = double.Parse(name[(name.IndexOf('_') + 1)..], inv);
        var bytes = File.ReadAllBytes(ufiles[i]);
        if (isFf && !FullFieldFrame.IsFullField(bytes))
            continue;
        data.Add(isFf ? uff.Process(bytes, t) : uproc.Process(bytes, t));
    }
    Console.WriteLine(string.Create(inv, $"{data.Count} fotogrammi estratti in {usw.Elapsed.TotalSeconds:0.0} s, durata {data[^1].Time - data[0].Time:0.0} s, aggancio {(ScanSession.ShapeTracking ? "forma" : "marker")}, thread {Par.Threads}"));

    // quanti punti della nuvola a sono anche in b tali e quali, e di quanto distano al massimo gli altri dal piu' vicino di b
    static (int Same, int Other, double MaxDist, int Far) CompareClouds(float[] a, float[] b)
    {
        var set = new HashSet<(float, float, float)>();
        for (int i = 0; i < b.Length; i += 3)
            set.Add((b[i], b[i + 1], b[i + 2]));
        var rest = new List<int>();
        for (int i = 0; i < a.Length; i += 3)
            if (!set.Contains((a[i], a[i + 1], a[i + 2])))
                rest.Add(i);
        double max = 0;
        int far = 0;
        if (rest.Count > 0 && b.Length > 0)
        {
            var grid = new SpatialGrid(b, 1.0);
            foreach (int i in rest)
            {
                double best = double.MaxValue;
                grid.ForNeighbors(a[i], a[i + 1], a[i + 2], j =>
                {
                    double dx = b[3 * j] - a[i], dy = b[3 * j + 1] - a[i + 1], dz = b[3 * j + 2] - a[i + 2];
                    best = Math.Min(best, Math.Sqrt(dx * dx + dy * dy + dz * dz));
                    return true;
                });
                max = Math.Max(max, Math.Min(best, 99));       // 99 = nessun punto di b entro 1 mm
                if (best > 0.2)
                    far++;
            }
        }
        return (a.Length / 3 - rest.Count, rest.Count, max, far);
    }
    void Compare(string what, ScanSession a, ScanSession b)
    {
        var c = a.CompareCells(b);
        var (ax, _) = a.GetCloud();
        var (bx, _) = b.GetCloud();
        var cc = CompareClouds(ax, bx);
        var ma = a.MarkerMap();
        var mb = b.MarkerMap();
        double md = ma.Length == mb.Length && ma.Length > 0 ? ma.Zip(mb, (x, y) => x.DistanceTo(y)).Max() : 0;
        var pa = a.PoseList();
        var pb = b.PoseList();
        var pds = new List<double>();
        int pdiff = pa.Count != pb.Count ? -1 : 0;
        for (int i = 0; i < Math.Min(pa.Count, pb.Count); i++)
            if (pa[i].P is { } p1 && pb[i].P is { } p2)
                pds.Add(p1.T.DistanceTo(p2.T));
            else if (pa[i].P is null != pb[i].P is null)
                pdiff++;
        pds.Sort();
        double pd = pds.Count > 0 ? pds[^1] : 0;
        int moved = pds.Count(x => x > 1e-9);
        string extra = moved == 0 ? "" : string.Create(inv, $" ({moved} pose diverse: mediana {pds[pds.Count - moved + moved / 2]:0.000}, 90% {pds[pds.Count - moved + moved * 9 / 10]:0.000} mm)");
        bool ok = c.Missing == 0 && c.CountDiff == 0 && c.WindowDiff == 0 && c.SureDiff == 0 && c.MaxShift < 1e-6
            && ax.Length == bx.Length && cc.MaxDist < 1e-3 && ma.Length == mb.Length && md < 1e-9;
        Console.WriteLine(string.Create(inv, $"{what}: {(ok ? "UGUALI" : "DIVERSI")}"));
        Console.WriteLine(string.Create(inv, $"  cubetti {c.Mine} / {c.Theirs}: solo in una {c.Missing}, conteggio diverso {c.CountDiff}, finestre diverse {c.WindowDiff}, sicuro diverso {c.SureDiff}, centro spostato al massimo {c.MaxShift:0.0e+0} mm"));
        Console.WriteLine(string.Create(inv, $"  nuvola {ax.Length / 3} / {bx.Length / 3} punti: identici {cc.Same}, gli altri {cc.Other} a non piu' di {cc.MaxDist:0.0e+0} mm"));
        Console.WriteLine(string.Create(inv, $"  marker {ma.Length} / {mb.Length} (scarto massimo {md:0.0e+0} mm); fotogrammi {a.Frames} / {b.Frames}, agganciati {a.Posed} / {b.Posed}, agganciato-o-no diverso {pdiff}, posa diversa al massimo {pd:0.0e+0} mm{extra}"));
    }

    var sa = Make();
    usw.Restart();
    foreach (var fd in data)
        sa.Add(fd);
    Console.WriteLine(string.Create(inv, $"A: tutti i {sa.Frames} fotogrammi in {usw.Elapsed.TotalSeconds:0.0} s, agganciati {sa.Posed}, marker {sa.MarkerCount}, punti {sa.GetPoints().Length / 3}"));
    for (int k = 0; k < presses; k++)
    {
        usw.Restart();
        var ur = sa.UndoLast(useconds);
        double ms = usw.Elapsed.TotalMilliseconds;
        Console.WriteLine(string.Create(inv, $"A: annulla {k + 1}: tolti {ur.Frames} fotogrammi ({ur.Seconds:0.00} s di scansione) e {ur.Markers} marker in {ms:0} ms; restano {sa.Frames} fotogrammi, agganciati {sa.Posed}, marker {sa.MarkerCount}"));
    }
    int kept = sa.Frames;
    var sb = Make();
    foreach (var fd in data.Take(kept))
        sb.Add(fd);
    Console.WriteLine($"B: solo i primi {kept} fotogrammi, agganciati {sb.Posed}, marker {sb.MarkerCount}");
    Compare("dopo l'annulla, A contro B", sa, sb);

    // si prosegue: gli stessi fotogrammi tolti, di nuovo, in tutte e due
    foreach (var fd in data.Skip(kept))
    {
        sa.Add(fd);
        sb.Add(fd);
    }
    Compare("dopo aver ripreso la scansione (gli stessi fotogrammi di nuovo)", sa, sb);
    Console.WriteLine($"  agganciati tra quelli ripresi: A {sa.PoseList().Skip(kept).Count(x => x.P is not null)}, B {sb.PoseList().Skip(kept).Count(x => x.P is not null)} su {data.Count - kept}; senza annulla sarebbero la stessa cosa di B");

    // dopo Finish: l'annulla rifa' la nuvola dai fotogrammi rimasti
    usw.Restart();
    sa.Finish();
    Console.WriteLine(string.Create(inv, $"A: Finish in {usw.Elapsed.TotalSeconds:0.0} s, agganciati {sa.Posed}, marker {sa.MarkerCount}, punti {sa.GetPoints().Length / 3}"));
    usw.Restart();
    var rf = sa.UndoLast(useconds);
    double msf = usw.Elapsed.TotalMilliseconds;
    Console.WriteLine(string.Create(inv, $"A: annulla dopo Finish: tolti {rf.Frames} fotogrammi ({rf.Seconds:0.00} s) e {rf.Markers} marker in {msf:0} ms; restano {sa.Frames} fotogrammi, agganciati {sa.Posed}, marker {sa.MarkerCount}, punti {sa.GetPoints().Length / 3}"));
    // la stessa cosa fatta senza mai averli avuti: solo i fotogrammi rimasti, poi Finish (le pose ottimizzate non sono
    // identiche: l'ottimizzazione di A aveva visto anche i fotogrammi tolti)
    var sc2 = Make();
    foreach (var fd in data.Take(sa.Frames))
        sc2.Add(fd);
    sc2.Finish();
    var cf = CompareClouds(sa.GetPoints(), sc2.GetPoints());
    Console.WriteLine(string.Create(inv, $"C: solo i primi {sc2.Frames} fotogrammi e Finish: agganciati {sc2.Posed}, marker {sc2.MarkerCount}, punti {sc2.GetPoints().Length / 3}; punti di A a piu' di 0,2 mm dal piu' vicino di C: {cf.Far} ({100.0 * cf.Far / Math.Max(1, cf.Same + cf.Other):0.00}%)"));
    return 0;
}

if (args.Length >= 6 && args[0] == "scan")
{
    using var sc = new StereoCalibration(args[1]);
    var lp = new LaserPlanes(args[2]);
    var proc = new FrameProcessor(sc, lp);
    // METRO_REMOVE_PLATE=1: come "Remove plate" dell'app (la nuvola finale senza la base)
    ScanSession.RemovePlate = Environment.GetEnvironmentVariable("METRO_REMOVE_PLATE") == "1";
    ScanSession session = new ScanSession(lp) { Window = double.TryParse(Environment.GetEnvironmentVariable("METRO_WINDOW"), System.Globalization.CultureInfo.InvariantCulture, out double wnd0) ? wnd0 : 0.5, MinWindows = int.TryParse(Environment.GetEnvironmentVariable("METRO_MINWIN"), out int mw0) ? mw0 : 3, Voxel = args.Length > 6 ? double.Parse(args[6], System.Globalization.CultureInfo.InvariantCulture) : 0.5 };
    // METRO_GLOSSY=1: come la casella "Dark glossy / flat faces" dell'app (soglie basse delle linee e 5 momenti di conferma)
    if (Environment.GetEnvironmentVariable("METRO_GLOSSY") == "1")
    {
        session = ScanSession.ForGlossyDark(lp, session.Voxel);
        FrameProcessor.ForObject(true, true);
    }
    var files = Directory.GetFiles(args[3], "*.jpg").Order().ToArray();
    // Full Field: fotogrammi .bin compressi (profondita' dello scanner)
    // METRO_FRAMES=file.frames: i fotogrammi gia' elaborati dal comando prep (con lo stesso METRO_GLOSSY) al posto
    // dei JPEG della cartella: per misurare la fine scansione senza rifare ogni volta l'estrazione
    var cached = Environment.GetEnvironmentVariable("METRO_FRAMES") is { Length: > 0 } framesPath ? FrameCache.Load(framesPath) : null;
    bool ff = files.Length == 0 && cached is null;
    if (ff)
        files = Directory.GetFiles(args[3], "*.bin").Order().ToArray();
    var ffProc = new FullFieldProcessor(sc);
    if (ff && Environment.GetEnvironmentVariable("METRO_FF_DEFAULTS") != "0")
        session = ScanSession.ForFullField(lp, session.Voxel);
    int every = int.Parse(args[4]);
    int total = cached?.Count ?? files.Length;
    // un fotogramma ogni N: gli altri si lasciano subito (memoria)
    if (cached is not null && every > 1)
        for (int i = 0; i < cached.Count; i++)
            if (i % every != 0)
                cached[i] = null!;
    var sw = System.Diagnostics.Stopwatch.StartNew();
    int n = 0;
    long tkProc = 0, tkAdd = 0, maxAdd = 0;
    for (int i = 0; i < total; i += every, n++)
    {
        FrameData fd;
        double t;
        long t0 = sw.ElapsedTicks;
        if (cached is not null)
        {
            fd = cached[i];
            t = fd.Time;
        }
        else
        {
            // il nome contiene il tempo: f00598_0009.574.jpg (senza tempo: 8 fotogrammi al secondo)
            var name = Path.GetFileNameWithoutExtension(files[i]);
            t = name.Contains('_')
                ? double.Parse(name[(name.IndexOf('_') + 1)..], System.Globalization.CultureInfo.InvariantCulture)
                : i / 8.0;
            var bytes = File.ReadAllBytes(files[i]);
            if (ff && !FullFieldFrame.IsFullField(bytes))
                continue;
            t0 = sw.ElapsedTicks;
            fd = ff ? ffProc.Process(bytes, t) : proc.Process(bytes, t);
        }
        long t1 = sw.ElapsedTicks;
        bool posed = session.Add(fd);
        long t2 = sw.ElapsedTicks;
        tkProc += t1 - t0; tkAdd += t2 - t1;
        maxAdd = Math.Max(maxAdd, t2 - t1);
        if (Environment.GetEnvironmentVariable("METRO_MARKERS") is { Length: > 0 } mkPath)
            File.AppendAllLines(mkPath, fd.Markers.Select((m, k) => FormattableString.Invariant($"{i},{m.X:0.###},{m.Y:0.###},{m.Z:0.###}")
                + (fd.MarkerDiag is { } dg ? "," + string.Join(",", dg[k].Select(v => v.ToString("0.###", System.Globalization.CultureInfo.InvariantCulture))) : "")));
        // METRO_PLATE=1: il piatto ogni 200 fotogrammi (deve restare fermo)
        if (Environment.GetEnvironmentVariable("METRO_PLATE") == "1" && n % 200 == 0 && session.Ground() is { } gp)
            Console.WriteLine(FormattableString.Invariant($"piatto t {t:0.0} s: marker {gp.Markers}, su ({gp.Up.X:0.000},{gp.Up.Y:0.000},{gp.Up.Z:0.000}), origine ({gp.Origin.X:0.0},{gp.Origin.Y:0.0},{gp.Origin.Z:0.0})"));
        if (Environment.GetEnvironmentVariable("METRO_FRAMEDEBUG") == "1")
            Console.WriteLine($"{Path.GetFileName(files[i])}: marker 3D {fd.Markers.Length}, segmenti {fd.Segments.Count}, punti {fd.Segments.Sum(sg => sg.U.Length)}, agganciato {posed}");
    }
    double tProc = sw.Elapsed.TotalSeconds;
    var swc = System.Diagnostics.Stopwatch.StartNew();
    int livePts = session.GetPoints().Length / 3;
    Console.WriteLine($"{n} fotogrammi in {tProc:0.0} s ({tProc / n * 1000:0} ms/fot), pose {session.Posed}, marker {session.MarkerCount}, punti live {livePts} (lettura della nuvola {swc.ElapsedMilliseconds} ms)");
    tProc = sw.Elapsed.TotalSeconds;
    double tk = 1000.0 / System.Diagnostics.Stopwatch.Frequency;
    Console.WriteLine($"tempi per fotogramma: estrazione {tkProc * tk / n:0} ms, aggancio+nuvola {tkAdd * tk / n:0} ms (massimo {maxAdd * tk:0} ms)");
    session.Finish();
    var pts = session.GetPoints();
    Console.WriteLine($"dopo ottimizzazione: pose {session.Posed}, punti {pts.Length / 3}, marker {session.MarkerCount}, chiusure {session.LoopStats.Loops}, fusi {session.LoopStats.Merged}, scartati {session.Rejected}, recuperati {session.Recovered}, {sw.Elapsed.TotalSeconds - tProc:0.0} s");
    Console.WriteLine("passaggi: " + session.FinishTimes);
    // METRO_STATEHASH=1: impronta dei cubetti, delle pose, dei piani scelti e della nuvola (prove di identita')
    if (Environment.GetEnvironmentVariable("METRO_STATEHASH") == "1")
        Console.WriteLine("impronta: " + session.StateHash());
    if (Environment.GetEnvironmentVariable("METRO_PLATE") == "1")
    {
        var mm = session.MarkerMap().Select(m => new OpenCvSharp.Vec3d(m.X, m.Y, m.Z)).ToList();
        Geometry.FitPlaneRansac(mm, 1.0, out var fn, out _, out int finl);
        Console.WriteLine(session.PlateDiagnostics());
        if (session.Ground() is { } gf0)
            foreach (double tl in new[] { 1.0, 2.0, 3.0 })
                Console.WriteLine(FormattableString.Invariant($"marker finali entro {tl} mm dal piatto: {session.MarkerMap().Count(m => Math.Abs(gf0.Up.Dot(m - gf0.Origin)) < tl)}"));
        if (session.Ground() is { } gf)
            Console.WriteLine(FormattableString.Invariant($"piatto finale: marker {gf.Markers} di {mm.Count}, su ({gf.Up.X:0.000},{gf.Up.Y:0.000},{gf.Up.Z:0.000}); piano rifatto da capo: {finl} marker, angolo {Math.Acos(Math.Min(1, Math.Abs(fn.Item0 * gf.Up.X + fn.Item1 * gf.Up.Y + fn.Item2 * gf.Up.Z))) * 180 / Math.PI:0.0} gradi"));
    }
    // METRO_STATETEST=file: salva lo stato come fa un progetto, lo rilegge in una sessione nuova e confronta la nuvola
    if (Environment.GetEnvironmentVariable("METRO_STATETEST") is { Length: > 0 } stPath)
    {
        using (var sfw = new BinaryWriter(new System.IO.Compression.GZipStream(File.Create(stPath), System.IO.Compression.CompressionLevel.Fastest)))
            session.SaveState(sfw);
        var again = ff ? ScanSession.ForFullField(lp, session.Voxel) : new ScanSession(lp) { Voxel = session.Voxel, MinWindows = session.MinWindows, Window = session.Window, GlossyDark = session.GlossyDark };
        using (var sfr = new BinaryReader(new System.IO.Compression.GZipStream(File.OpenRead(stPath), System.IO.Compression.CompressionMode.Decompress)))
            again.LoadState(sfr);
        var c1 = session.GetCloud();
        var c2 = again.GetCloud();
        double maxDiff = 0;
        if (c1.Xyz.Length == c2.Xyz.Length)
        {
            // stesso insieme di punti, ordine forse diverso: si confrontano ordinati
            var a1 = Enumerable.Range(0, c1.Xyz.Length / 3).Select(i => (c1.Xyz[3 * i], c1.Xyz[3 * i + 1], c1.Xyz[3 * i + 2])).Order().ToArray();
            var a2 = Enumerable.Range(0, c2.Xyz.Length / 3).Select(i => (c2.Xyz[3 * i], c2.Xyz[3 * i + 1], c2.Xyz[3 * i + 2])).Order().ToArray();
            for (int i = 0; i < a1.Length; i++)
                maxDiff = Math.Max(maxDiff, Math.Max(Math.Abs(a1[i].Item1 - a2[i].Item1), Math.Max(Math.Abs(a1[i].Item2 - a2[i].Item2), Math.Abs(a1[i].Item3 - a2[i].Item3))));
        }
        Console.WriteLine(FormattableString.Invariant($"progetto: file {new FileInfo(stPath).Length / 1048576.0:0.0} MB; punti prima {c1.Xyz.Length / 3}, dopo {c2.Xyz.Length / 3}; differenza massima {maxDiff:0.000000} mm; marker {session.MarkerCount} -> {again.MarkerCount}"));
        again.Finish();
        Console.WriteLine($"progetto dopo una Finish senza fotogrammi nuovi: punti {again.GetCloud().Xyz.Length / 3}");
    }
    ScanSession.SavePly(args[5], pts);
    // METRO_RESID=file.csv: scarti dei marker dopo la rifinitura, nel sistema della camera
    if (Environment.GetEnvironmentVariable("METRO_RESID") is { Length: > 0 } rp)
    {
        using var rw = new StreamWriter(rp);
        rw.WriteLine("frame,dx,dy,dz,z,i");
        foreach (var (fr, d, zz, mi) in session.MarkerResiduals())
            rw.WriteLine(FormattableString.Invariant($"{fr},{d.X:0.####},{d.Y:0.####},{d.Z:0.####},{zz:0.#},{mi}"));
    }
    // METRO_POSES=file.csv: tempo, posizione della camera e rotazione di ogni fotogramma agganciato
    if (Environment.GetEnvironmentVariable("METRO_POSES") is { Length: > 0 } pp)
    {
        using var pw2 = new StreamWriter(pp);
        pw2.WriteLine("frame,t,x,y,z,r0,r1,r2,r3,r4,r5,r6,r7,r8");
        int fi = 0;
        foreach (var (tm, po) in session.PoseList())
        {
            if (po is { } q)
                pw2.WriteLine(FormattableString.Invariant($"{fi},{tm:0.####},{q.T.X:0.###},{q.T.Y:0.###},{q.T.Z:0.###},") + string.Join(",", q.R.Select(v => v.ToString("0.######", System.Globalization.CultureInfo.InvariantCulture))));
            fi++;
        }
    }
    // METRO_LAYERS=file.csv: scarto di ogni segmento dalla superficie finale (doppi strati: posa o piano?)
    if (Environment.GetEnvironmentVariable("METRO_LAYERS") is { Length: > 0 } layersPath)
    {
        using var lw = new StreamWriter(layersPath);
        lw.WriteLine("frame,plane,offset,n,z");
        foreach (var (fr, pl, off, cnt, zz) in session.SurfaceOffsets())
            lw.WriteLine(FormattableString.Invariant($"{fr},{pl},{off:0.####},{cnt},{zz:0.#}"));
    }
    Console.WriteLine("aggancio: " + session.TrackingStats());
    if (Environment.GetEnvironmentVariable("METRO_MAPDUMP") is { Length: > 0 } mapPath)
        File.WriteAllLines(mapPath, session.MarkerMap().Select(m => FormattableString.Invariant($"{m.X:0.###},{m.Y:0.###},{m.Z:0.###}")));
    // METRO_PLANERES=file.csv: per ogni punto, piano, raggio e correzione di profondita' verso la superficie finale
    if (Environment.GetEnvironmentVariable("METRO_PLANERES") is { Length: > 0 } prPath)
    {
        using var pw = new StreamWriter(prPath);
        pw.WriteLine("plane,u,v,z,dz");
        foreach (var (pl, u, v, zz, dz) in session.PlaneDepthResiduals())
            pw.WriteLine(FormattableString.Invariant($"{pl},{u:0.######},{v:0.######},{zz:0.##},{dz:0.####}"));
    }
    // METRO_CLEAN=1: prova della pulizia (rumore, pezzo piu' grande) come nel pannello Edit dell'app
    if (Environment.GetEnvironmentVariable("METRO_CLEAN") == "1")
    {
        var (cx, cn) = session.GetCloud();
        var ed = new EditableCloud(cx, cn);
        var csw = System.Diagnostics.Stopwatch.StartNew();
        int noise = ed.Isolated().Count(b => b);
        Console.WriteLine($"rumore: {noise} punti su {ed.Count} in {csw.ElapsedMilliseconds} ms");
        csw.Restart();
        int outside = ed.OutsideLargestPart().Count(b => b);
        Console.WriteLine($"fuori dal pezzo piu' grande: {outside} punti in {csw.ElapsedMilliseconds} ms");
        ed.Delete(ed.Isolated());
        ed.Delete(ed.OutsideLargestPart());
        Ply.Save(Path.ChangeExtension(args[5], ".clean.ply"), ed.Xyz, ed.Normals);
        Console.WriteLine($"pulita: {ed.Count} punti -> {Path.ChangeExtension(args[5], ".clean.ply")}");
        var osz = ed.OrientedSize();
        Console.WriteLine($"ingombro: {osz[0]:0.0} x {osz[1]:0.0} x {osz[2]:0.0} mm");
    }
    // METRO_CLOUDBIN=file: nuvola finale con le normali in binario (n, xyz, normali), per il comando meshbench
    if (Environment.GetEnvironmentVariable("METRO_CLOUDBIN") is { Length: > 0 } cbPath)
    {
        var (bx, bn) = session.GetCloud();
        using var bw = new BinaryWriter(File.Create(cbPath));
        bw.Write(bx.Length / 3);
        bw.Write(System.Runtime.InteropServices.MemoryMarshal.AsBytes(bx.AsSpan()));
        bw.Write(System.Runtime.InteropServices.MemoryMarshal.AsBytes(bn.AsSpan()));
    }
    if (Environment.GetEnvironmentVariable("METRO_MESH") is { Length: > 0 } stl)
    {
        var mw = System.Diagnostics.Stopwatch.StartNew();
        var (xyz, nrm) = session.GetCloud();
        double cell = double.Parse(Environment.GetEnvironmentVariable("METRO_MESH_CELL") ?? "0.5", System.Globalization.CultureInfo.InvariantCulture);
        // METRO_SMOOTH=passate di Taubin (2), METRO_FILL=1 tutti i buchi, =small solo quelli fino a 30 mm
        int smooth = int.TryParse(Environment.GetEnvironmentVariable("METRO_SMOOTH"), out int sm) ? sm : 2;
        var mesh = MeshBuilder.Build(xyz, nrm, cell, smoothing: smooth, log: new Progress<string>(Console.WriteLine));
        if (Environment.GetEnvironmentVariable("METRO_FILL") is "1" or "small")
            mesh = MeshBuilder.FillHoles(mesh, new Progress<string>(Console.WriteLine),
                Environment.GetEnvironmentVariable("METRO_FILL") == "small" ? 30 : double.MaxValue);
        mesh.SaveStl(stl);
        Console.WriteLine($"mesh: {mesh.TriangleCount:N0} triangoli in {mw.Elapsed.TotalSeconds:0.0} s -> {stl}");
    }
    return 0;
}

// metro-recon meshbench <nuvola.bin> <cella mm> <out.stl|-> [fill]
//   mesh da una nuvola salvata con METRO_CLOUDBIN (tempi della mesh senza rifare la scansione)
if (args.Length >= 4 && args[0] == "meshbench")
{
    float[] bx, bn;
    using (var br = new BinaryReader(File.OpenRead(args[1])))
    {
        int cnt = br.ReadInt32();
        bx = new float[cnt * 3];
        bn = new float[cnt * 3];
        br.BaseStream.ReadExactly(System.Runtime.InteropServices.MemoryMarshal.AsBytes(bx.AsSpan()));
        br.BaseStream.ReadExactly(System.Runtime.InteropServices.MemoryMarshal.AsBytes(bn.AsSpan()));
    }
    double cell = double.Parse(args[2], System.Globalization.CultureInfo.InvariantCulture);
    var mw = System.Diagnostics.Stopwatch.StartNew();
    var mesh = MeshBuilder.Build(bx, bn, cell, log: new Progress<string>(Console.WriteLine));
    Console.WriteLine($"build: {mesh.VertexCount:N0} vertici, {mesh.TriangleCount:N0} triangoli in {mw.Elapsed.TotalSeconds:0.00} s");
    if (args.Length > 4 && args[4] == "fill")
    {
        var fw = System.Diagnostics.Stopwatch.StartNew();
        mesh = MeshBuilder.FillHoles(mesh, new Progress<string>(Console.WriteLine));
        Console.WriteLine($"fill: {mesh.VertexCount:N0} vertici, {mesh.TriangleCount:N0} triangoli in {fw.Elapsed.TotalSeconds:0.00} s");
    }
    Console.WriteLine($"mesh totale {mw.Elapsed.TotalSeconds:0.00} s");
    if (args[3] != "-")
        mesh.SaveStl(args[3]);
    return 0;
}

// metro-recon projbench <laser_planes.json> <progetto.myscan> <cartella_out> [nomesh] [nohash] [keep] [sessioncloud]
//   tempi di apertura e salvataggio del progetto, nuvola per la vista, mesh ed esportazioni: vedi ProjBench.
if (args.Length >= 4 && args[0] == "projbench")
    return ProjBench.Run(args);

// metro-recon holebench <nuvola.bin> <cella mm> [passate di lisciatura=2]
//   le toppe dei buchi su una mesh vera (nuvola salvata con METRO_CLOUDBIN): vedi HoleBench.
if (args.Length >= 3 && args[0] == "holebench")
    return HoleBench.Run(args[1], double.Parse(args[2], System.Globalization.CultureInfo.InvariantCulture),
        args.Length > 3 ? int.Parse(args[3]) : 2);

// metro-recon export <camparam.yaml> <cartella_fotogrammi> <ogni_n> <cartella_out>
//   per ogni n-esimo fotogramma: markers.csv (frame,xl,yl,X,Y,Z) e peaks.csv (frame,cam 0=L 1=R,y,x)

if (args.Length >= 5 && args[0] == "export")
{
    using var ec = new StereoCalibration(args[1]);
    double f = ec.F, B = ec.Baseline, cx1 = ec.P1.At<double>(0, 2), cy = ec.P1.At<double>(1, 2), dcx = ec.DeltaCx;
    var files = Directory.GetFiles(args[2], "*.jpg").Order().ToArray();
    int every = int.Parse(args[3]);
    Directory.CreateDirectory(args[4]);
    using var mcsv = new StreamWriter(Path.Combine(args[4], "markers.csv"));
    using var pcsv = new StreamWriter(Path.Combine(args[4], "peaks.csv"));
    bool DispOk(double dx) { double d = dx + dcx; return d > f * B / 1000 && d < f * B / 120; }
    int nf = 0;
    for (int i = 0; i < files.Length; i += every, nf++)
    {
        using var im = Cv2.ImRead(files[i], ImreadModes.Grayscale);
        var (lm, rm) = ec.Rectify(im);
        using (lm)
        using (rm)
        {
            foreach (var (ml, mr) in Markers.Match(Markers.Find(lm), Markers.Find(rm), 1.5, DispOk))
            {
                double Z = f * B / (ml.X - mr.X + dcx);
                mcsv.WriteLine($"{i},{ml.X:0.###},{ml.Y:0.###},{(ml.X - cx1) * Z / f:0.###},{(ml.Y - cy) * Z / f:0.###},{Z:0.###}");
            }
            foreach (var (cam, m) in new[] { (0, lm), (1, rm) })
                foreach (var p in LaserPeaks.Find(m))
                    pcsv.WriteLine($"{i},{cam},{p.Y},{p.X:0.###}");
        }
    }
    Console.WriteLine($"{nf} fotogrammi esportati");
    return 0;
}

// metro-recon peaks <camparam.yaml> <fotogramma.jpg> <file.csv>
//   salva i punti laser delle due camere rettificate (cam,y,x,valore)

if (args.Length >= 4 && args[0] == "peaks")
{
    using var calp = new StereoCalibration(args[1]);
    using var im = Cv2.ImRead(args[2], ImreadModes.Grayscale);
    var (lp, rp) = calp.Rectify(im);
    using var csv = new StreamWriter(args[3]);
    csv.WriteLine("cam,y,x,v");
    foreach (var (cam, m) in new[] { ("L", lp), ("R", rp) })
    {
        var pk = LaserPeaks.Find(m);
        foreach (var p in pk)
            csv.WriteLine($"{cam},{p.Y},{p.X:0.###},{p.Value}");
        Console.WriteLine($"{cam}: {pk.Count} punti");
        m.Dispose();
    }
    return 0;
}

// metro-recon lines <fotogramma.jpg>: mediana delle linee laser per riga nella camera sinistra (0 = niente)

if (args.Length >= 2 && args[0] == "lines")
{
    using var limg = Cv2.ImRead(args[1], ImreadModes.Grayscale);
    using var lleft = new Mat(limg, new Rect(0, 0, limg.Cols, limg.Rows / 2));
    var counts = LaserPeaks.Find(lleft).GroupBy(p => p.Y).Select(g => g.Count()).Order().ToArray();
    Console.WriteLine(counts.Length < 50 ? "0" : counts[counts.Length / 2].ToString());
    return 0;
}

// metro-recon flat <camparam.yaml> <laser_planes.json> <cartella_tavola> <ogni_n>
//   prova dei piani laser: ogni fotogramma della tavola ricostruito solo con i piani, quanto viene piatto

if (args.Length >= 5 && args[0] == "flat")
{
    using var fc = new StereoCalibration(args[1]);
    var lp = new LaserPlanes(args[2]);
    var proc = new FrameProcessor(fc, lp) { MaskMarkers = false };
    var files = Directory.GetFiles(args[3], "*.jpg").Order().ToArray();
    int every = int.Parse(args[4]);
    var rms = new List<double>();
    var perPlane = new Dictionary<int, List<double>>();
    // METRO_FLAT_DUMP=file.csv: un punto per riga (frame, segmento, piano, xl, y, scarto) per le analisi
    using StreamWriter? dump = Environment.GetEnvironmentVariable("METRO_FLAT_DUMP") is { Length: > 0 } dp ? new StreamWriter(dp) : null;
    dump?.WriteLine("frame,seg,plane,xl,y,res");
    var dumpRows = new List<(int Seg, int Plane, float Xl, float Y)>();
    for (int i = 0; i < files.Length; i += every)
    {
        var fd = proc.Process(File.ReadAllBytes(files[i]), 0);
        var pts = new List<Vec3d>();
        var owner = new List<int>();
        dumpRows.Clear();
        int segId = 0;
        foreach (var seg in fd.Segments.Where(s => s.IsSure))
        {
            segId++;
            for (int k = 0; k < seg.U.Length; k += dump is null ? 2 : 1)
            {
                double z = seg.Depth[0][k];
                if (z > 120 && z < 1000)
                {
                    pts.Add(new Vec3d(seg.U[k] * z, seg.V[k] * z, z));
                    owner.Add(seg.Planes[0]);
                    dumpRows.Add((segId, seg.Planes[0], (float)(seg.U[k] * fc.F + fc.P1.At<double>(0, 2)), (float)(seg.V[k] * fc.F + fc.P1.At<double>(1, 2))));
                }
            }
        }
        if (pts.Count < 200 || !Geometry.FitPlaneRansac(pts, 1.0, out var n, out double d, out int inl) || inl < 200)
            continue;
        var res = pts.Select(p => n.Item0 * p.Item0 + n.Item1 * p.Item1 + n.Item2 * p.Item2 + d).ToList();
        var inlRes = res.Where(r => Math.Abs(r) < 1.0).ToList();
        if (dump is not null)
            for (int k = 0; k < res.Count; k++)
                if (Math.Abs(res[k]) < 1.0)
                    dump.WriteLine($"{i},{dumpRows[k].Seg},{dumpRows[k].Plane},{dumpRows[k].Xl:0.###},{dumpRows[k].Y:0},{res[k]:0.####}");
        rms.Add(Math.Sqrt(inlRes.Average(r => r * r)));
        for (int k = 0; k < res.Count; k++)
            if (Math.Abs(res[k]) < 1.0)
                (perPlane.TryGetValue(owner[k], out var pl0) ? pl0 : perPlane[owner[k]] = []).Add(res[k]);
    }
    rms.Sort();
    Console.WriteLine($"{rms.Count} fotogrammi: scarto dal piano rms mediana {rms[rms.Count / 2]:0.000} mm, 90% {rms[(int)(rms.Count * 0.9)]:0.000} mm");
    var bias = perPlane.Where(kv => kv.Value.Count > 100).Select(kv => kv.Value.Average()).Select(Math.Abs).Order().ToList();
    Console.WriteLine($"spostamento medio per piano laser: mediana {bias[bias.Count / 2]:0.000} mm, max {bias[^1]:0.000} mm ({bias.Count} piani)");
    return 0;
}

// metro-recon dots <camparam.yaml> <fotogramma.jpg> <out.png>: cerchi scuri trovati (verde) sulle due camere rettificate

if (args.Length >= 4 && args[0] == "dots")
{
    using var dc = new StereoCalibration(args[1]);
    using var im = Cv2.ImRead(args[2], ImreadModes.Grayscale);
    var (lm, rm) = dc.Rectify(im);
    using var both = new Mat();
    Cv2.HConcat([lm, rm], both);
    using var col = new Mat();
    Cv2.CvtColor(both, col, ColorConversionCodes.GRAY2BGR);
    var dl = Markers.FindDark(lm);
    var dr = Markers.FindDark(rm);
    foreach (var (c, rr) in dl) Cv2.Circle(col, (Point)c, (int)rr + 3, new Scalar(0, 255, 0), 2);
    foreach (var (c, rr) in dr) Cv2.Circle(col, new Point((int)c.X + lm.Cols, (int)c.Y), (int)rr + 3, new Scalar(0, 255, 0), 2);
    Cv2.ImWrite(args[3], col);
    Console.WriteLine($"cerchi: sinistra {dl.Count}, destra {dr.Count}; raggi {string.Join(" ", dl.Take(8).Select(d => d.Radius.ToString("0.0")))}");
    lm.Dispose(); rm.Dispose();
    return 0;
}

// metro-recon board <camparam.yaml> <cartella_fotogrammi> <file.csv>
//   cattura di taratura su tavola piana con marker: per ogni fotogramma piano della tavola dai marker,
//   poi i punti laser sinistri intersecati con la tavola e confermati nella camera destra.
//   CSV: frame,xl,y,X,Y,Z (coordinate camera sinistra rettificata, mm)

if (args.Length >= 4 && args[0] == "board")
{
    using var bc = new StereoCalibration(args[1]);
    double f = bc.F, B = bc.Baseline, cx1 = bc.P1.At<double>(0, 2), cy = bc.P1.At<double>(1, 2), dcx = bc.DeltaCx;
    var files = Directory.GetFiles(args[2], "*.jpg").Order().ToArray();
    using var csv = new StreamWriter(args[3]);
    csv.WriteLine("frame,xl,y,X,Y,Z");
    // cerchi 3D di ogni fotogramma (per misurare il passo della griglia), accanto al CSV
    using StreamWriter? dotsCsv = new(Path.ChangeExtension(args[3], ".dots.csv"));
    dotsCsv.WriteLine("frame,X,Y,Z");
    int okFrames = 0;
    long total = 0;
    for (int fi = 0; fi < files.Length; fi++)
    {
        using var im = Cv2.ImRead(files[fi], ImreadModes.Grayscale);
        var (lm, rm) = bc.Rectify(im);
        using (lm)
        using (rm)
        {
            // disparita' xl-xr per Z in 120..1000 mm
            bool DispOk(double dx) { double d = dx + dcx; return d > f * B / 1000 && d < f * B / 120; }
            // METRO_BOARD_DARK=1: tavola di ceramica, cerchi neri su bianco (niente maschera sui cerchi)
            bool dark = Environment.GetEnvironmentVariable("METRO_BOARD_DARK") == "1";
            var ml = dark ? Markers.FindDark(lm) : Markers.Find(lm);
            var mr = dark ? Markers.FindDark(rm) : Markers.Find(rm);
            var pairs = Markers.Match(ml, mr, 1.5, DispOk);
            if (dotsCsv is not null)
                foreach (var p in pairs)
                {
                    double d = p.L.X - p.R.X + dcx, Z = f * B / d;
                    dotsCsv.WriteLine($"{fi},{(p.L.X - cx1) * Z / f:0.####},{(p.L.Y - cy) * Z / f:0.####},{Z:0.####}");
                }
            if (dark)
            {
                ml = [];
                mr = [];
            }
            var pts = pairs.Select(p =>
            {
                double d = p.L.X - p.R.X + dcx, Z = f * B / d;
                return new Vec3d((p.L.X - cx1) * Z / f, (p.L.Y - cy) * Z / f, Z);
            }).ToList();
            if (pts.Count < 8 || !Geometry.FitPlaneRansac(pts, 1.0, out var n, out double pd, out int inl) || inl < 8)
                continue;
            okFrames++;

            var mask = new Mat(lm.Size(), MatType.CV_8UC1, Scalar.All(0));
            foreach (var (c, rad) in ml)
                Cv2.Circle(mask, (Point)c, (int)(rad * 1.6 + 3), Scalar.All(255), -1);
            var rmask = new Mat(rm.Size(), MatType.CV_8UC1, Scalar.All(0));
            foreach (var (c, rad) in mr)
                Cv2.Circle(rmask, (Point)c, (int)(rad * 1.6 + 3), Scalar.All(255), -1);

            var pl = LaserPeaks.Find(lm, minValue: 20, minContrast: 8, halfWidth: 5);
            var pr = LaserPeaks.Find(rm, minValue: 20, minContrast: 8, halfWidth: 5);
            var rows = pr.Where(p => rmask.At<byte>(p.Y, (int)p.X) == 0).ToLookup(p => p.Y, p => p.X);
            foreach (var p in pl)
            {
                if (mask.At<byte>(p.Y, (int)p.X) != 0)
                    continue;
                // raggio dalla camera sinistra: (u, v, 1) * Z
                double u = (p.X - cx1) / f, v = (p.Y - cy) / f;
                double den = n.Item0 * u + n.Item1 * v + n.Item2;
                if (Math.Abs(den) < 1e-6)
                    continue;
                double Z = -pd / den;
                if (Z < 120 || Z > 1000)
                    continue;
                double xrPred = p.X + dcx - f * B / Z;
                if (!rows[p.Y].Any(xr => Math.Abs(xr - xrPred) < 1.5))
                    continue;
                csv.WriteLine($"{fi},{p.X:0.##},{p.Y},{u * Z:0.###},{v * Z:0.###},{Z:0.###}");
                total++;
            }
            mask.Dispose();
            rmask.Dispose();
        }
    }
    Console.WriteLine($"{okFrames}/{files.Length} fotogrammi con tavola, {total} punti laser");
    return 0;
}

// metro-recon peaksdir <camparam.yaml> <cartella_fotogrammi> <ogni_n> <file.csv>
//   come peaks, su un fotogramma ogni n della cartella (colonna frame in piu')

if (args.Length >= 5 && args[0] == "peaksdir")
{
    using var calp = new StereoCalibration(args[1]);
    var files = Directory.GetFiles(args[2], "*.jpg").Order().ToArray();
    int every = int.Parse(args[3]);
    using var csv = new StreamWriter(args[4]);
    csv.WriteLine("frame,cam,y,x,v");
    for (int i = 0; i < files.Length; i += every)
    {
        using var im = Cv2.ImRead(files[i], ImreadModes.Grayscale);
        var (lp, rp) = calp.Rectify(im);
        foreach (var (cam, m) in new[] { ("L", lp), ("R", rp) })
        {
            foreach (var p in LaserPeaks.Find(m))
                csv.WriteLine($"{i},{cam},{p.Y},{p.X:0.###},{p.Value}");
            m.Dispose();
        }
    }
    Console.WriteLine($"{(files.Length + every - 1) / every} fotogrammi");
    return 0;
}

if (args.Length < 4 || args[0] != "check")
{
    Console.WriteLine("uso: metro-recon check|peaks <camparam.yaml> <fotogramma.jpg> <cartella_out|file.csv>");
    return 1;
}

using var cal = new StereoCalibration(args[1]);
Directory.CreateDirectory(args[3]);

static string M(Mat m) => string.Join(" ", Enumerable.Range(0, m.Rows).Select(r =>
    "[" + string.Join(", ", Enumerable.Range(0, m.Cols).Select(c => m.At<double>(r, c).ToString("0.###"))) + "]"));

Console.WriteLine($"P1 calcolata: {M(cal.P1)}");
Console.WriteLine($"P1 scanner  : {M(cal.FileP1)}");
Console.WriteLine($"P2 calcolata: {M(cal.P2)}");
Console.WriteLine($"P2 scanner  : {M(cal.FileP2)}");
Console.WriteLine($"f={cal.F:0.##} px  base={cal.Baseline:0.###} mm  dcx={cal.DeltaCx:0.##} px");

using var img = Cv2.ImRead(args[2], ImreadModes.Grayscale);
var (l, r) = cal.Rectify(img);
using (l)
using (r)
{
    // affiancate con righe orizzontali ogni 50 px: un marker deve stare sulla stessa riga nelle due
    using var both = new Mat();
    Cv2.HConcat([l, r], both);
    using var color = new Mat();
    Cv2.CvtColor(both, color, ColorConversionCodes.GRAY2BGR);
    for (int y = 0; y < color.Rows; y += 50)
        Cv2.Line(color, new Point(0, y), new Point(color.Cols, y), new Scalar(0, 140, 255), 1);
    Cv2.ImWrite(Path.Combine(args[3], "rettificate.jpg"), color);

    // marker: macchie chiare tonde. Confronta le y dei marker nelle due immagini.
    var pl = Blobs(l);
    var pr = Blobs(r);
    var dy = new List<double>();
    foreach (var a in pl)
    {
        var near = pr.Where(b => Math.Abs(b.Y - a.Y) < 15).OrderBy(b => Math.Abs(b.Y - a.Y)).FirstOrDefault();
        if (near != default)
            dy.Add(near.Y - a.Y);
    }
    dy.Sort();
    Console.WriteLine($"marker: {pl.Count} a sinistra, {pr.Count} a destra; dy mediano={(dy.Count > 0 ? dy[dy.Count / 2] : double.NaN):0.##} px su {dy.Count} coppie");
}
return 0;

static List<Point2f> Blobs(Mat img)
{
    using var bin = new Mat();
    Cv2.Threshold(img, bin, 60, 255, ThresholdTypes.Binary);
    Cv2.FindContours(bin, out var contours, out _, RetrievalModes.External, ContourApproximationModes.ApproxSimple);
    var list = new List<Point2f>();
    foreach (var c in contours)
    {
        double area = Cv2.ContourArea(c);
        if (area < 30 || area > 3000)
            continue;
        double per = Cv2.ArcLength(c, true);
        double round = 4 * Math.PI * area / (per * per);
        if (round < 0.6)
            continue;
        var m = Cv2.Moments(c);
        list.Add(new Point2f((float)(m.M10 / m.M00), (float)(m.M01 / m.M00)));
    }
    return list;
}
