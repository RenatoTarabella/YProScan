using System.Diagnostics;
using System.Globalization;
using MetroYPro.Core;

/// <summary>
/// Banco di prova dell'aggancio sulla forma (Full Field) con movimenti veloci: la stessa registrazione rigiocata
/// tenendo un fotogramma ogni N. Per ogni N: fotogrammi agganciati, perdite, riagganci, tempo per fotogramma,
/// differenza delle pose da un riferimento (la registrazione intera, dopo l'incastro globale) e coerenza della
/// superficie che ne esce.
/// </summary>
static class TrackBench
{
    static readonly CultureInfo Inv = CultureInfo.InvariantCulture;

    /// <summary>
    /// metro-recon fftrack &lt;camparam.yaml&gt; &lt;cartella_fotogrammi&gt; &lt;cartella_lavoro&gt; &lt;salti: 1,2,3,4,6&gt; [ref]
    /// La cartella di lavoro tiene i punti di aggancio gia' estratti (l'estrazione costa piu' dell'aggancio) e il
    /// riferimento. "ref" = calcola il riferimento da questa versione del programma e lo salva.
    /// </summary>
    public static int Run(string[] args)
    {
        string yaml = args[1], dir = args[2].TrimEnd('/'), work = args[3];
        int[] skips = args[4].Split(',').Select(int.Parse).ToArray();
        bool writeRef = args.Length > 5 && args[5] == "ref";
        string name = Path.GetFileName(dir);
        Directory.CreateDirectory(work);
        var frames = LoadFrames(yaml, dir, Path.Combine(work, name + ".trk"));
        string refPath = Path.Combine(work, name + ".ref.csv");
        if (writeRef)
        {
            var (poses, _, _, _) = Play(frames, 1);
            var list = poses.ToList();
            int rec = ShapeTracker.GlobalRefine(frames, list, 4);
            SavePoses(refPath, list);
            Console.WriteLine($"{name}: riferimento da {list.Count(p => p is not null)}/{frames.Count} fotogrammi (recuperati {rec}) -> {refPath}");
        }
        var reference = File.Exists(refPath) ? LoadPoses(refPath, frames.Count) : null;
        foreach (int skip in skips)
        {
            var sub = new List<FrameData>();
            var idx = new List<int>();
            for (int i = 0; i < frames.Count; i += skip)
            {
                sub.Add(frames[i]);
                idx.Add(i);
            }
            var (poses, ms, st, src) = Play(sub, skip);
            int n = sub.Count, tracked = poses.Count(p => p is not null);
            // fotogrammi con abbastanza punti per provarci (gli altri: oggetto fuori vista o scanner non ancora a regime)
            int valid = sub.Count(f => f.TrackXyz is { Length: >= 900 });
            // perdite = passaggi da agganciato a perso; riagganci = passaggi da perso ad agganciato (dopo il primo aggancio)
            int losses = 0, recov = 0, longest = 0, run = 0;
            bool started = false, prev = false;
            foreach (var p in poses)
            {
                bool ok = p is not null;
                if (started && prev && !ok) losses++;
                if (started && !prev && ok) recov++;
                run = ok ? 0 : started ? run + 1 : 0;
                longest = Math.Max(longest, run);
                started |= ok;
                prev = ok;
            }
            var sorted = ms.Order().ToArray();
            string err = reference is null ? "" : PoseError(poses, idx, reference, src);
            var (rms, tight, weak) = ShapeTracker.Consistency(sub, poses);
            Console.WriteLine(string.Create(Inv,
                $"{name} salto {skip}: fotogrammi {n}, agganciati {tracked} ({100.0 * tracked / n:0.0}%), dei {valid} con punti {100.0 * tracked / Math.Max(1, valid):0.0}%, perdite {losses}, riagganci {recov}, buco piu' lungo {longest}, ripartenze {st.Restarts}, ritrovati sul modello {st.Relocations}; ms/fot media {sorted.Average():0.0} p95 {sorted[(int)(0.95 * (n - 1))]:0.0} max {sorted[^1]:0.0}; superficie rms {rms:0.000} stretti {100 * tight:0.0}% deboli {weak}{err}"));
            if (Environment.GetEnvironmentVariable("METRO_BENCH_POSES") is { Length: > 0 } pp)
                SavePoses(pp + $"_{name}_s{skip}.csv", poses, idx);
        }
        return 0;
    }

    /// <summary>
    /// metro-recon ffglobal &lt;camparam.yaml&gt; &lt;cartella_fotogrammi&gt; &lt;cartella_lavoro&gt; &lt;distanze: 2,6,20&gt;
    /// Prova della ricerca della posa dalle firme di forma, da sola: coppie di fotogrammi a distanza fissa, la posa
    /// relativa vera viene dal riferimento. Riuscita = una delle candidate entro 10 mm e 6 gradi (il resto lo fa l'incastro).
    /// </summary>
    public static int RunGlobal(string[] args)
    {
        string dir = args[2].TrimEnd('/'), work = args[3];
        string name = Path.GetFileName(dir);
        var frames = LoadFrames(args[1], dir, Path.Combine(work, name + ".trk"));
        var reference = LoadPoses(Path.Combine(work, name + ".ref.csv"), frames.Count);
        var sw = Stopwatch.StartNew();
        var sigs = frames.Select(f => f.TrackXyz is { Length: >= 900 } x ? ShapeSignature.Build(x, f.TrackNrm!) : null).ToArray();
        Console.WriteLine(string.Create(Inv, $"{name}: firme {sigs.Count(s => s is not null)}/{frames.Count}, {sw.Elapsed.TotalMilliseconds / frames.Count:0.0} ms l'una, punti mediana {sigs.Where(s => s is not null).Select(s => s!.Count).Order().ElementAt(sigs.Count(s => s is not null) / 2)}"));
        var probe = new V3(0, 0, 250);
        foreach (int gap in args[4].Split(',').Select(int.Parse))
        {
            int tried = 0, first = 0, any = 0;
            double ms = 0, move = 0;
            for (int i = 0; i + gap < frames.Count; i += 3)
            {
                if (sigs[i] is not { } a || sigs[i + gap] is not { } b || reference[i] is not { } pa || reference[i + gap] is not { } pb)
                    continue;
                // posa vera che porta il fotogramma i+gap nelle coordinate del fotogramma i
                var truth = pa.Inverse().Then(pb);
                move += truth.Apply(probe).DistanceTo(probe);
                long t0 = Stopwatch.GetTimestamp();
                var c = b.Match(a, i);
                ms += Stopwatch.GetElapsedTime(t0).TotalMilliseconds;
                tried++;
                for (int k = 0; k < c.Count; k++)
                {
                    double tr = 0;
                    for (int q = 0; q < 9; q++)
                        tr += c[k].P.R[q] * truth.R[q];
                    if (c[k].P.Apply(probe).DistanceTo(truth.Apply(probe)) < 10 && Math.Acos(Math.Clamp((tr - 1) / 2, -1, 1)) < 0.105)
                    {
                        any++;
                        if (k == 0)
                            first++;
                        break;
                    }
                }
            }
            if (tried > 0)
                Console.WriteLine(string.Create(Inv, $"{name} distanza {gap}: coppie {tried}, spostamento medio {move / tried:0} mm, prima candidata giusta {100.0 * first / tried:0}%, una delle candidate {100.0 * any / tried:0}%, {ms / tried:0.0} ms"));
        }
        return 0;
    }

    /// <summary>Come ScanSession.Add: aggancio fotogramma per fotogramma, con la ripartenza se all'inizio non si incastra nulla.</summary>
    static (double Tight, double Balanced, double Rms, int Agree, int Through, double Hold)[] _quality = [];

    static (Pose?[] Poses, double[] Ms, (int Restarts, int Relocations) St, string[] Src) Play(List<FrameData> frames, int skip)
    {
        _quality = new (double, double, double, int, int, double)[frames.Count];
        var tr = new ShapeTracker();
        var poses = new Pose?[frames.Count];
        var src = new string[frames.Count];
        var ms = new double[frames.Count];
        int lost = 0, restarts = 0;
        for (int i = 0; i < frames.Count; i++)
        {
            long t0 = Stopwatch.GetTimestamp();
            var p = tr.Track(frames[i]);
            lost = p is null ? lost + 1 : 0;
            if (lost >= 5 && poses.Count(q => q is not null) < 40)
            {
                Array.Clear(poses);
                tr.Reset();
                lost = 0;
                restarts++;
                p = tr.Track(frames[i]);
            }
            ms[i] = Stopwatch.GetElapsedTime(t0).TotalMilliseconds;
            poses[i] = p;
            src[i] = tr.LastSource;
            _quality[i] = tr.LastQuality;
        }
        // da dove sono venute le pose
        Console.WriteLine("  pose da: " + string.Join(", ", Enumerable.Range(0, frames.Count).Where(i => poses[i] is not null)
            .GroupBy(i => src[i]).OrderByDescending(g => g.Count()).Select(g => $"{g.Key} {g.Count()}")));
        return (poses, ms, (restarts, tr.Relocations), src);
    }

    /// <summary>
    /// Differenza dal riferimento. I due mondi partono da fotogrammi diversi: prima si sovrappongono le due traiettorie
    /// (tre punti a 250 mm davanti alla camera per fotogramma), poi per ogni fotogramma lo spostamento del punto
    /// centrale (mm) e l'angolo tra le due rotazioni.
    /// </summary>
    static string PoseError(Pose?[] poses, List<int> idx, Pose?[] reference, string[] src)
    {
        V3[] probe = [new(0, 0, 250), new(80, 0, 250), new(0, 80, 250)];
        var a = new List<V3>();
        var b = new List<V3>();
        var common = new List<int>();
        for (int k = 0; k < poses.Length; k++)
            if (poses[k] is { } p && reference[idx[k]] is { } r)
            {
                common.Add(k);
                foreach (var q in probe)
                {
                    a.Add(p.Apply(q));
                    b.Add(r.Apply(q));
                }
            }
        if (common.Count < 3)
            return "; riferimento: troppo pochi fotogrammi in comune";
        var g = Pose.Fit(a, b);
        // secondo giro senza i fotogrammi lontani: una posa sbagliata non deve spostare tutte le altre
        for (int round = 0; round < 2; round++)
        {
            a.Clear();
            b.Clear();
            foreach (int k in common)
                if (g.Apply(poses[k]!.Value.Apply(probe[0])).DistanceTo(reference[idx[k]]!.Value.Apply(probe[0])) < 3)
                    foreach (var q in probe)
                    {
                        a.Add(poses[k]!.Value.Apply(q));
                        b.Add(reference[idx[k]]!.Value.Apply(q));
                    }
            if (a.Count >= 9)
                g = Pose.Fit(a, b);
        }
        var d = new List<double>();
        var ang = new List<double>();
        int bad = 0;
        using var dump = Environment.GetEnvironmentVariable("METRO_BENCH_DUMP") is { Length: > 0 } dp ? new StreamWriter(dp, true) : null;
        foreach (int k in common)
        {
            var p = g.Then(poses[k]!.Value);
            var r = reference[idx[k]]!.Value;
            double e = p.Apply(probe[0]).DistanceTo(r.Apply(probe[0]));
            double tr = 0;
            for (int i = 0; i < 9; i++)
                tr += p.R[i] * r.R[i];
            double an = Math.Acos(Math.Clamp((tr - 1) / 2, -1, 1)) * 180 / Math.PI;
            d.Add(e);
            ang.Add(an);
            var q = _quality[k];
            dump?.WriteLine(string.Create(Inv, $"{idx[k]},{k},{e:0.00},{an:0.00},{src[k]},{q.Tight:0.000},{q.Balanced:0.000},{q.Rms:0.000},{q.Agree},{q.Through},{q.Hold:0.0000}"));
            if (e > 3 || an > 1.5)
            {
                bad++;
                if (Environment.GetEnvironmentVariable("METRO_BENCH_BAD") == "1")
                    Console.WriteLine(string.Create(Inv, $"    sbagliato: fotogramma {idx[k]} ({k}), {e:0.0} mm, {an:0.0} gradi, da {src[k]}"));
            }
        }
        d.Sort();
        ang.Sort();
        return string.Create(Inv, $"; dal riferimento ({common.Count} fot): mm mediana {d[d.Count / 2]:0.00} p95 {d[(int)(0.95 * (d.Count - 1))]:0.00} max {d[^1]:0.00}, gradi mediana {ang[ang.Count / 2]:0.00} max {ang[^1]:0.00}, sbagliati (>3 mm o >1,5 gradi) {bad}");
    }

    static void SavePoses(string path, IReadOnlyList<Pose?> poses, List<int>? idx = null)
    {
        using var w = new StreamWriter(path);
        for (int i = 0; i < poses.Count; i++)
            if (poses[i] is { } p)
                w.WriteLine(string.Create(Inv, $"{idx?[i] ?? i},{p.T.X:R},{p.T.Y:R},{p.T.Z:R},") + string.Join(",", p.R.Select(v => v.ToString("R", Inv))));
    }

    static Pose?[] LoadPoses(string path, int count)
    {
        var res = new Pose?[count];
        foreach (var line in File.ReadLines(path))
        {
            var f = line.Split(',');
            int i = int.Parse(f[0]);
            if (i < count)
                res[i] = new Pose(f.Skip(4).Take(9).Select(s => double.Parse(s, Inv)).ToArray(),
                    new V3(double.Parse(f[1], Inv), double.Parse(f[2], Inv), double.Parse(f[3], Inv)));
        }
        return res;
    }

    /// <summary>Punti di aggancio e dettagli del disegno di ogni fotogramma; la prima volta si estraggono e si salvano.</summary>
    static List<FrameData> LoadFrames(string yaml, string dir, string cache)
    {
        var res = new List<FrameData>();
        if (File.Exists(cache))
        {
            using var br = new BinaryReader(File.OpenRead(cache));
            int n = br.ReadInt32();
            for (int i = 0; i < n; i++)
            {
                double t = br.ReadDouble();
                float[] F() { var a = new float[br.ReadInt32()]; br.BaseStream.ReadExactly(System.Runtime.InteropServices.MemoryMarshal.AsBytes(a.AsSpan())); return a; }
                var x = F();
                var nr = F();
                var fx = F();
                var fd = br.ReadBytes(br.ReadInt32());
                res.Add(new FrameData(t, [], []) { TrackXyz = x, TrackNrm = nr, FeatXyz = fx, FeatDesc = fd });
            }
            return res;
        }
        var files = Directory.GetFiles(dir, "*.bin").Order().ToArray();
        var data = new FrameData?[files.Length];
        var sw = Stopwatch.StartNew();
        Parallel.For(0, files.Length, new ParallelOptions { MaxDegreeOfParallelism = 4 },
            () => (Cal: new StereoCalibration(yaml), Proc: (FullFieldProcessor?)null),
            (i, _, loc) =>
            {
                loc.Proc ??= new FullFieldProcessor(loc.Cal);
                var bytes = File.ReadAllBytes(files[i]);
                if (!FullFieldFrame.IsFullField(bytes))
                    return loc;
                var nm = Path.GetFileNameWithoutExtension(files[i]);
                double t = double.Parse(nm[(nm.IndexOf('_') + 1)..], Inv);
                var fd = loc.Proc.Process(bytes, t);
                // i segmenti (milioni di punti) qui non servono
                data[i] = new FrameData(t, [], []) { TrackXyz = fd.TrackXyz, TrackNrm = fd.TrackNrm, FeatXyz = fd.FeatXyz, FeatDesc = fd.FeatDesc };
                return loc;
            },
            loc => loc.Cal.Dispose());
        res.AddRange(data.Where(d => d is not null)!);
        using (var bw = new BinaryWriter(File.Create(cache)))
        {
            bw.Write(res.Count);
            foreach (var f in res)
            {
                bw.Write(f.Time);
                void F(float[]? a) { a ??= []; bw.Write(a.Length); bw.Write(System.Runtime.InteropServices.MemoryMarshal.AsBytes(a.AsSpan())); }
                F(f.TrackXyz);
                F(f.TrackNrm);
                F(f.FeatXyz);
                bw.Write(f.FeatDesc?.Length ?? 0);
                bw.Write(f.FeatDesc ?? []);
            }
        }
        Console.WriteLine($"{Path.GetFileName(dir)}: {res.Count} fotogrammi estratti in {sw.Elapsed.TotalSeconds:0} s");
        return res;
    }
}
