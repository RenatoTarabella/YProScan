using System.Diagnostics;
using System.Globalization;
using MetroYPro.Core;

/// <summary>
/// metro-recon liveview &lt;camparam.yaml&gt; &lt;laser_planes.json&gt; &lt;cartella_fotogrammi&gt; &lt;prefisso_out&gt; [rallenta] [voxel]
///
/// Misura, senza finestra, quello che la vista 3D mostrerebbe durante una scansione dal vivo. La registrazione entra al
/// suo ritmo nella stessa catena dell'app (FramePipeline con 8 in attesa, FrameProcessor, ScanSession.Add) e un thread
/// fa la parte dell'interfaccia con gli stessi tempi e la stessa logica di MainWindow:
///   - ogni 50 ms (_distanceTimer): se non c'e' un aggiornamento in corso, TakeLive -> punti aggiunti alla vista;
///   - ogni 800 ms (_cloudTimer): se non ce n'e' gia' uno in corso e sono passate 4 volte la durata dell'ultimo,
///     RefreshCloudAsync a scansione in corso: la vista si rifa' (RefreshLive, su un altro thread) solo se i punti
///     mostrati non valgono piu' (LiveEpoch) o, con Remove plate, se al controllo (ogni 0,8 s finche' non c'e' il
///     piano sui punti della base, poi da 1,6 s raddoppiando fino a 6,4 s; mai piu' fitto di 20 volte la sua
///     durata) il piatto si e' spostato; poi Ground.
///     Prima del 28/12/2026 qui c'era GetCloudForView a ogni giro (la nuvola intera sostituiva i punti dal vivo).
/// Copertura: i punti in vista per livello (ScanSession.CoverageSteps) nelle colonne cov0.. di samples e nelle righe
/// a console; a fine riproduzione le finestre in cui sono stati visti i cubetti confermati (per scegliere i gradini)
/// e, con METRO_LV_COVDUMP=file, un punto ogni 8 della vista con il suo livello (x;y;z;livello).
/// Scrive &lt;prefisso&gt;_samples.csv (una riga ogni 50 ms) e &lt;prefisso&gt;_events.csv (rifacimenti, perdite di aggancio,
/// ripartenze, chiusure del giro, fine scansione).
/// rallenta N: tutto N volte piu' lento (arrivo dei fotogrammi e timer), i tempi scritti sono divisi per N: come avere
/// N volte la CPU (serve quando si misura con un tetto di CPU piu' basso di quello dell'app vera).
/// </summary>
static class LiveView
{
    public static int Run(string[] args)
    {
        var inv = CultureInfo.InvariantCulture;
        using var cal = new StereoCalibration(args[1]);
        var planes = new LaserPlanes(args[2]);
        string dir = args[3], prefix = args[4];
        double slow = args.Length > 5 ? double.Parse(args[5], inv) : 1;
        double voxel = args.Length > 6 ? double.Parse(args[6], inv) : 0.25;
        string name = Path.GetFileName(dir.TrimEnd('/'));

        // come StartReplay + CreateSession (Cross, marker) con le impostazioni di Renato
        var proc = new FrameProcessor(cal, planes);
        ScanSession.ShapeTracking = false;
        ScanSession.RemovePlate = Environment.GetEnvironmentVariable("METRO_LV_PLATE") != "0";
        // METRO_GLOSSY=1: come la casella "Dark glossy / flat faces" (soglie basse e 5 momenti di conferma)
        bool glossy = Environment.GetEnvironmentVariable("METRO_GLOSSY") == "1";
        var s = glossy ? ScanSession.ForGlossyDark(planes, voxel) : new ScanSession(planes) { Voxel = voxel };
        Markers.FindThreshold = Markers.ThresholdFor(name.Contains("_shiny"));
        FrameProcessor.ForObject(name.Contains("_dark") || glossy || Environment.GetEnvironmentVariable("METRO_DARK") == "1", glossy);
        int liveThreads = int.TryParse(Environment.GetEnvironmentVariable("METRO_LIVE_THREADS"), out int lt) && lt >= 1
            ? lt : Math.Clamp(Environment.ProcessorCount / 4, 2, 4);

        // METRO_CV_THREADS=n: thread interni di OpenCV (di serie 4, come l'app)
        if (int.TryParse(Environment.GetEnvironmentVariable("METRO_CV_THREADS"), out int cvThreads))
            OpenCvSharp.Cv2.SetNumThreads(cvThreads);
        var files = Directory.GetFiles(dir, "f*.jpg").Order().ToArray();
        static double TimeOf(string f)
        {
            var n = Path.GetFileNameWithoutExtension(f);
            return double.Parse(n[(n.IndexOf('_') + 1)..], CultureInfo.InvariantCulture);
        }

        var clock = new Stopwatch();
        double Now() => clock.Elapsed.TotalSeconds / slow;      // secondi "dell'app"
        var events = new List<string> { "t;event;ms;a;b;c;note" };
        void Ev(double t, string ev, double ms, long a, long b, long c, string note = "")
        {
            lock (events)
                events.Add(string.Create(inv, $"{t:0.000};{ev};{ms:0.0};{a};{b};{c};{note}"));
        }

        // consegna: come DeliverFrame, con in piu' la durata di Add (ferma mentre GetCloud tiene il blocco)
        long addMaxTicks = 0, posted = 0;
        int lastLost = 0, lastRestarts = 0, lastLoops = 0;
        double lostSince = 0;
        var pipe = new FramePipeline<(byte[] Data, double T, int Index)>(
            f =>
            {
                var d = proc.Process(f.Data, f.T);
                if (d is not null)
                    d.Index = f.Index;
                return d;
            },
            d =>
            {
                long t0 = Stopwatch.GetTimestamp();
                s.Add(d);
                long dt = Stopwatch.GetTimestamp() - t0;
                if (dt > Interlocked.Read(ref addMaxTicks))
                    Interlocked.Exchange(ref addMaxTicks, dt);
                // eventi dell'aggancio (un thread alla volta: la consegna e' in ordine)
                int lost = s.LostFrames;
                double now = Now();
                if (lost > 0 && lastLost == 0)
                    lostSince = now;
                if (lost == 0 && lastLost >= 15)
                    Ev(now, "tracking_back", (now - lostSince) * 1000, lastLost, 0, 0, "frames lost in a row");
                lastLost = lost;
                if (s.Restarts != lastRestarts)
                {
                    lastRestarts = s.Restarts;
                    Ev(now, "restart", 0, lastRestarts, 0, 0, "tracking lost at the beginning: cells emptied");
                }
            },
            liveThreads, 8, ex => Console.WriteLine("errore: " + ex.Message));

        proc.Process(File.ReadAllBytes(files[0]), 0);           // riscaldamento fuori dal tempo misurato

        // ---- thread "interfaccia" ----
        var samples = new List<string>
        {
            "t;posted;processed;dropped;frames;posed;lost;markers;version;shown_version;cloud_pts;live_pts;displayed;refreshing;add_max_ms;" + string.Join(';', Enumerable.Range(0, ScanSession.CoverageSteps.Length + 1).Select(i => "cov" + i))
        };
        var cov = new LiveCoverage();                           // quello che fa PointCloudView coi livelli
        string CovText() => string.Join(' ', cov.Histogram.Select(h => cov.Count == 0 ? "0%" : $"{100.0 * h / cov.Count:0}%"));
        bool feeding = true, uiStop = false;
        long shownCloud = 0, shownLive = 0;
        int shownVersion = -1;
        bool refreshing = false;
        double cloudNext = 0;                                   // _cloudNextMs, in secondi dell'app
        int phase = 0;                                          // 1 = RefreshLive in corso, 2 = Ground in corso
        Task<ScanSession.LiveCloud?>? cloudTask = null;
        Task? groundTask = null;
        double refreshStart = 0, getStart = 0, getMs = 0;
        long cloudBefore = 0, liveBefore = 0;
        int rebuilds = 0, checks = 0;
        int shownEpoch = s.LiveEpoch, askedEpoch = 0;
        bool forced = false, asked = false;
        const double plateMin = 1.6, plateMax = 6.4;            // PlateCheckMinMs, PlateCheckMaxMs di MainWindow
        double plateStep = plateMin;
        double nextPlate = 0;
        // pause che fermano tutto il programma: raccolte della memoria e tetto di CPU del gruppo (systemd CPUQuota)
        var gcPause = GC.GetTotalPauseDuration();
        string? cpuStat = null;
        try
        {
            var cg = File.ReadAllLines("/proc/self/cgroup").FirstOrDefault(l => l.StartsWith("0::"));
            if (cg is not null && File.Exists("/sys/fs/cgroup" + cg[3..] + "/cpu.stat"))
                cpuStat = "/sys/fs/cgroup" + cg[3..] + "/cpu.stat";
        }
        catch (IOException) { }
        long Throttled()
        {
            try
            {
                foreach (var l in File.ReadLines(cpuStat!))
                    if (l.StartsWith("throttled_usec "))
                        return long.Parse(l[15..]);
            }
            catch (IOException) { }
            return 0;
        }
        long throttled = cpuStat is null ? 0 : Throttled(), throttledTotal = 0;
        double gcTotalMs = 0, gcMaxMs = 0;
        var ui = new Thread(() =>
        {
            double nextDistance = 0.05, nextCloud = 0.8;
            while (!uiStop)
            {
                double now = Now();
                // continuazioni di RefreshCloudAsync (tornano sul thread dell'interfaccia)
                if (phase == 1 && cloudTask!.IsCompleted)
                {
                    getMs = (now - getStart) * 1000;
                    var st = s.LastLiveStats;
                    if (cloudTask.Result is { } r)
                    {
                        // Cloud.SetPoints: vista rifatta con tutti i cubetti confermati
                        shownCloud = r.Xyz.Length / 3;
                        shownLive = 0;
                        cov.Reset(r.Ids, r.Levels);
                        shownEpoch = askedEpoch;
                        plateStep = plateMin;
                        rebuilds++;
                        Ev(now, "live_rebuild", getMs, cloudBefore + liveBefore, shownCloud, forced ? 1 : 0,
                            string.Create(inv, $"confirmed={st.Confirmed};lock_ms={st.LockMs / slow:0.0};{(forced ? "epoch" : "plate moved")}"));
                    }
                    else if (asked)
                    {
                        plateStep = Math.Min(2 * plateStep, plateMax);
                        checks++;
                        Ev(now, "plate_check", getMs, st.Confirmed, 0, 0, string.Create(inv, $"lock_ms={st.LockMs / slow:0.0}"));
                    }
                    if (asked)
                        nextPlate = now + Math.Max(s.LivePlateKnown ? plateStep : 0, 20 * (now - getStart));
                    phase = 2;
                    groundTask = Task.Run(() => s.Ground());
                }
                if (phase == 2 && groundTask!.IsCompleted)
                {
                    double total = now - refreshStart;
                    cloudNext = now + 4 * total;                // finally: _cloudNextMs = adesso + 4 x durata
                    refreshing = false;
                    phase = 0;
                }
                if (now >= nextCloud)
                {
                    nextCloud += 0.8;
                    if (!refreshing && now >= cloudNext && feeding)
                    {
                        refreshing = true;
                        refreshStart = getStart = now;
                        cloudBefore = shownCloud;
                        liveBefore = shownLive;
                        askedEpoch = s.LiveEpoch;
                        forced = askedEpoch != shownEpoch;
                        shownVersion = s.Version;
                        asked = forced || (ScanSession.RemovePlate && now >= nextPlate);
                        if (asked)
                        {
                            bool f = forced;
                            cloudTask = Task.Run(() => s.RefreshLive(f));
                        }
                        else
                            cloudTask = Task.FromResult<ScanSession.LiveCloud?>(null);
                        phase = 1;
                    }
                }
                if (now >= nextDistance)
                {
                    nextDistance += 0.05;
                    if (now > nextDistance + 0.2)
                        nextDistance = now + 0.05;              // il timer non recupera i colpi persi
                    if (feeding && !refreshing)
                    {
                        var lc = s.TakeLive();
                        shownLive += lc.Xyz.Length / 3;         // Cloud.AppendPoints
                        cov.Append(lc.Ids);
                        cov.Update(lc.ChangedIds, lc.ChangedLevels);
                    }
                    double addMs = Interlocked.Exchange(ref addMaxTicks, 0) * 1000.0 / Stopwatch.Frequency / slow;
                    var gcNow = GC.GetTotalPauseDuration();
                    double gcMs = (gcNow - gcPause).TotalMilliseconds;
                    gcPause = gcNow;
                    gcTotalMs += gcMs;
                    gcMaxMs = Math.Max(gcMaxMs, gcMs);
                    if (gcMs > 30)
                    {
                        var gi = GC.GetGCMemoryInfo(GCKind.Any);
                        Ev(now, "gc_pause", gcMs, gi.Generation, gi.HeapSizeBytes >> 20, gi.TotalCommittedBytes >> 20,
                            $"generation;heap MB;committed MB;{(gi.Concurrent ? "background" : "blocking")}{(gi.Compacted ? ";compacting" : "")};gen2 so far {GC.CollectionCount(2)}");
                    }
                    if (cpuStat is not null)
                    {
                        long th = Throttled(), dth = th - throttled;
                        throttled = th;
                        throttledTotal += dth;
                        if (dth > 30000)
                            Ev(now, "cpu_throttled", dth / 1000.0, 0, 0, 0, "the CPU quota of the test stopped the program (not the app)");
                    }
                    lock (samples)
                        samples.Add(string.Create(inv, $"{now:0.000};{Interlocked.Read(ref posted)};{pipe.Processed};{pipe.Dropped};;;{s.LostFrames};;{s.Version};{shownVersion};{shownCloud};{shownLive};{shownCloud + shownLive};{(refreshing ? 1 : 0)};{addMs:0.0};{string.Join(';', cov.Histogram)}"));
                }
                Thread.Sleep(1);
            }
        }) { IsBackground = true, Name = "ui" };

        // i file si riscrivono ogni 300 fotogrammi: se la memoria finisce resta quello misurato fin li'
        void Save()
        {
            lock (samples)
                File.WriteAllLines(prefix + "_samples.csv", samples);
            lock (events)
                File.WriteAllLines(prefix + "_events.csv", events);
        }
        // ---- arrivo dei fotogrammi: come RunReplayAsync ----
        clock.Start();
        ui.Start();
        for (int i = 0; i < files.Length; i++)
        {
            double t = TimeOf(files[i]);
            double wait = t - Now();
            if (wait > 0)
                Thread.Sleep(TimeSpan.FromSeconds(wait * slow));
            pipe.Post((File.ReadAllBytes(files[i]), t, i));
            Interlocked.Increment(ref posted);
            if (i % 300 == 0)
            {
                Save();
                var (loops, _) = s.LoopStats;
                if (loops != lastLoops)
                {
                    Ev(Now(), "loop_closure", 0, loops, 0, 0);
                    lastLoops = loops;
                }
                Console.WriteLine(string.Create(inv, $"{Now(),7:0.0} s  frames {i}  processed {pipe.Processed}  dropped {pipe.Dropped}  tracked {s.Posed}  markers {s.MarkerCount}  shown {shownCloud}+{shownLive}  rebuilds {rebuilds}  coverage {CovText()}"));
            }
        }
        while (!pipe.IsIdle)
            Thread.Sleep(20);
        feeding = false;
        double endFeed = Now();
        Ev(endFeed, "playback_end", 0, pipe.Processed, pipe.Dropped, s.Posed, "processed;dropped;tracked");
        // FinishSessionAsync: ottimizzazione e nuvola finale
        while (refreshing)
            Thread.Sleep(5);
        Save();
        Console.WriteLine(string.Create(inv, $"pause: raccolte della memoria {gcTotalMs:0} ms in tutto (la piu' lunga in 50 ms: {gcMaxMs:0} ms, gen2 {GC.CollectionCount(2)}), tetto di CPU {throttledTotal / 1000} ms"));
        Console.WriteLine(string.Create(inv, $"riproduzione: {files.Length} fotogrammi in {endFeed:0.0} s, elaborati {pipe.Processed}, saltati {pipe.Dropped}, agganciati {s.Posed}, marker {s.MarkerCount}, ripartenze {s.Restarts}, rifacimenti {rebuilds}, controlli del piatto {checks}; thread estrazione {liveThreads}, calcoli {Par.Threads}, rallenta {slow}"));
        // controllo: i punti in vista (cresciuti a pezzi da TakeLive) contro la vista rifatta da capo adesso. Devono
        // essere quasi gli stessi: differiscono solo i cubetti a cavallo del taglio del piatto
        {
            var lc = s.TakeLive();
            shownLive += lc.Xyz.Length / 3;
            cov.Append(lc.Ids);
            cov.Update(lc.ChangedIds, lc.ChangedLevels);
            long shown = shownCloud + shownLive;
            var again = s.RefreshLive(true)!.Value;
            int fresh = again.Xyz.Length / 3;
            // copertura: i livelli tenuti aggiornati a pezzi contro quelli della vista rifatta da capo
            var want = new int[cov.Histogram.Length];
            foreach (byte l in again.Levels)
                want[l]++;
            Console.WriteLine($"copertura in vista {string.Join(' ', cov.Histogram)} ({CovText()}), rifatta da capo {string.Join(' ', want)}");
            Console.WriteLine("finestre per cubetto confermato (3, 4, ... 30+): " + string.Join(' ', s.CoverageWindows(30).Skip(3)));
            if (Environment.GetEnvironmentVariable("METRO_LV_COVDUMP") is { Length: > 0 } dump)
                File.WriteAllLines(dump, Enumerable.Range(0, fresh / 8).Select(i => string.Create(inv,
                    $"{again.Xyz[24 * i]:0.00};{again.Xyz[24 * i + 1]:0.00};{again.Xyz[24 * i + 2]:0.00};{again.Levels[8 * i]}")));
            Ev(Now(), "consistency", 0, shown, fresh, fresh - shown, "on screen; rebuilt from scratch; difference");
            Console.WriteLine($"in vista {shown}, vista rifatta da capo {fresh} (differenza {fresh - shown})");
        }
        if (Environment.GetEnvironmentVariable("METRO_LV_FINISH") == "0")
            return 0;
        long before = shownCloud + shownLive;
        var sw = Stopwatch.StartNew();
        s.Finish();
        double finishMs = sw.Elapsed.TotalMilliseconds / slow;
        sw.Restart();
        var final = s.GetCloud();
        Ev(Now(), "finish", finishMs, before, final.Xyz.Length / 3, 0, string.Create(inv, $"optimize {finishMs:0} ms + cloud {sw.Elapsed.TotalMilliseconds / slow:0} ms; displayed {before} -> {final.Xyz.Length / 3}"));
        shownCloud = final.Xyz.Length / 3;
        shownLive = 0;
        Thread.Sleep((int)(200 * slow));
        uiStop = true;
        ui.Join();

        Save();
        Console.WriteLine(string.Create(inv, $"fine: {files.Length} fotogrammi in {endFeed:0.0} s, elaborati {pipe.Processed}, saltati {pipe.Dropped}, agganciati {s.Posed}, marker {s.MarkerCount}, ripartenze {s.Restarts}, rifacimenti {rebuilds}, controlli del piatto {checks}, punti finali {shownCloud}; thread estrazione {liveThreads}, calcoli {Par.Threads}, rallenta {slow}"));
        return 0;
    }
}
