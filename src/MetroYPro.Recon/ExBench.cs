using System.Diagnostics;
using System.Globalization;
using System.Runtime.InteropServices;
using System.Security.Cryptography;
using MetroYPro.Core;

/// <summary>
/// metro-recon exbench &lt;camparam.yaml&gt; &lt;laser_planes.json&gt; &lt;cartella_fotogrammi&gt; &lt;ogni_n&gt; [massimo] [impronte.txt]
///
/// Misura l'estrazione di un fotogramma (FrameProcessor.Process) su un thread solo, passo per passo, e scrive
/// l'impronta (SHA-256) di quello che esce da ogni fotogramma: marker, profondita', segmenti con piani, voti e
/// profondita' dei punti, bit per bit. Due versioni del programma danno lo stesso risultato se le impronte sono
/// uguali. METRO_GLOSSY=1 come la casella "Dark glossy / flat faces". METRO_EX_THREADS=n: n thread insieme (come
/// dal vivo), i tempi per passo sono allora la somma dei thread.
/// </summary>
static class ExBench
{
    public static int Run(string[] args)
    {
        var inv = CultureInfo.InvariantCulture;
        using var cal = new StereoCalibration(args[1]);
        var planes = new LaserPlanes(args[2]);
        string dir = args[3];
        int every = int.Parse(args[4]);
        int max = args.Length > 5 ? int.Parse(args[5]) : int.MaxValue;
        string? hashPath = args.Length > 6 ? args[6] : null;
        string name = Path.GetFileName(dir.TrimEnd('/'));
        bool glossy = Environment.GetEnvironmentVariable("METRO_GLOSSY") == "1";
        Markers.FindThreshold = Markers.ThresholdFor(name.Contains("_shiny"));
        FrameProcessor.ForObject(name.Contains("_dark") || glossy || Environment.GetEnvironmentVariable("METRO_DARK") == "1", glossy);
        int threads = int.TryParse(Environment.GetEnvironmentVariable("METRO_EX_THREADS"), out int th) && th >= 1 ? th : 1;

        if (int.TryParse(Environment.GetEnvironmentVariable("METRO_CV_THREADS"), out int cvt))
            OpenCvSharp.Cv2.SetNumThreads(cvt);
        var all = Directory.GetFiles(dir, "f*.jpg").Order().ToArray();
        var files = Enumerable.Range(0, all.Length).Where(i => i % every == 0).Take(max).Select(i => all[i]).ToArray();
        var proc = new FrameProcessor(cal, planes);
        var hashes = new string[files.Length];
        var ms = new double[files.Length];
        long segs = 0, pts = 0, mk = 0;
        FrameProcessor.StageTicks = new long[FrameProcessor.StageNames.Length];
        long[]? snap1 = null, snap10 = null;
        long alloc0 = GC.GetTotalAllocatedBytes(true);
        int gen0 = GC.CollectionCount(0), gen2 = GC.CollectionCount(2);
        var cpu0 = Process.GetCurrentProcess().TotalProcessorTime;
        var wall = Stopwatch.StartNew();
        Parallel.For(0, files.Length, new ParallelOptions { MaxDegreeOfParallelism = threads }, i =>
        {
            var bytes = File.ReadAllBytes(files[i]);
            var n = Path.GetFileNameWithoutExtension(files[i]);
            double t = double.Parse(n[(n.IndexOf('_') + 1)..], inv);
            if (threads == 1 && i == 1) snap1 = (long[])FrameProcessor.StageTicks!.Clone();
            if (threads == 1 && i == 10) snap10 = (long[])FrameProcessor.StageTicks!.Clone();
            long t0 = Stopwatch.GetTimestamp();
            var d = proc.Process(bytes, t);
            ms[i] = Stopwatch.GetElapsedTime(t0).TotalMilliseconds;
            hashes[i] = Hash(d);
            Interlocked.Add(ref segs, d.Segments.Count);
            Interlocked.Add(ref pts, d.Segments.Sum(s => s.U.Length));
            Interlocked.Add(ref mk, d.Markers.Length);
        });
        double wallS = wall.Elapsed.TotalSeconds;
        double cpuMs = (Process.GetCurrentProcess().TotalProcessorTime - cpu0).TotalMilliseconds;
        long alloc = GC.GetTotalAllocatedBytes(true) - alloc0;
        int nf = files.Length;
        string total = Convert.ToHexString(SHA256.HashData(System.Text.Encoding.ASCII.GetBytes(string.Concat(hashes))));
        if (hashPath is not null)
            File.WriteAllLines(hashPath, hashes.Select((h, i) => Path.GetFileName(files[i]) + " " + h));
        Console.WriteLine(string.Create(inv, $"{name} glossy={glossy} thread={threads}: {nf} fotogrammi in {wallS:0.0} s ({nf / wallS:0} al secondo, CPU {cpuMs / nf:0.0} ms a fotogramma compresi lettura dei file e thread di OpenCV), segmenti {(double)segs / nf:0.0}, punti {(double)pts / nf:0}, marker {(double)mk / nf:0.0} a fotogramma"));
        if (threads == 1 && nf > 60)
        {
            var rest = ms.Skip(50).Order().ToArray();
            Console.WriteLine(string.Create(inv, $"ms a fotogramma: primo {ms[0]:0.0}, 2-10 {ms.Skip(1).Take(9).Average():0.0}, 11-50 {ms.Skip(10).Take(40).Average():0.0}, poi media {rest.Average():0.00} mediana {rest[rest.Length / 2]:0.00} p95 {rest[(int)(rest.Length * 0.95)]:0.0} p99 {rest[(int)(rest.Length * 0.99)]:0.0} massimo {rest[^1]:0.0}"));
        }
        else
            Console.WriteLine(string.Create(inv, $"ms a fotogramma: media {ms.Average():0.00}, massimo {ms.Max():0.0}"));
        double tk = 1000.0 / Stopwatch.Frequency;
        var st = FrameProcessor.StageTicks;
        Console.WriteLine("passi (ms a fotogramma): " + string.Join(", ", FrameProcessor.StageNames.Select((s, i) => string.Create(inv, $"{s} {st[i] * tk / nf:0.00}"))));
        if (snap1 is not null && snap10 is not null)
            Console.WriteLine("passi nei fotogrammi 2-10: " + string.Join(", ", FrameProcessor.StageNames.Select((s, i) => string.Create(inv, $"{s} {(snap10[i] - snap1[i]) * tk / 9:0.00}"))));
        Console.WriteLine(string.Create(inv, $"memoria: {alloc / 1024.0 / nf:0} KB a fotogramma, GC gen0 {GC.CollectionCount(0) - gen0}, gen2 {GC.CollectionCount(2) - gen2}"));
        Console.WriteLine("impronta: " + total);
        return 0;
    }

    static string Hash(FrameData d)
    {
        using var h = IncrementalHash.CreateHash(HashAlgorithmName.SHA256);
        void I(int v) => h.AppendData(BitConverter.GetBytes(v));
        void D(double v) => h.AppendData(BitConverter.GetBytes(v));
        void F(float[] a) { I(a.Length); h.AppendData(MemoryMarshal.AsBytes(a.AsSpan())); }
        void N(int[] a) { I(a.Length); h.AppendData(MemoryMarshal.AsBytes(a.AsSpan())); }
        D(d.Time); D(d.Distance);
        I(d.Markers.Length);
        foreach (var m in d.Markers) { D(m.X); D(m.Y); D(m.Z); }
        F(d.Depths);
        I(d.Segments.Count);
        foreach (var s in d.Segments)
        {
            F(s.U); F(s.V); N(s.Planes); N(s.Votes);
            I(s.Depth.Length);
            foreach (var z in s.Depth) F(z);
        }
        return Convert.ToHexString(h.GetHashAndReset());
    }
}
