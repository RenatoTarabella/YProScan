using System.Runtime.InteropServices;
using MetroYPro.Core;

/// <summary>
/// Fotogrammi laser gia' elaborati (marker e segmenti) salvati in un file solo: le prove dell'aggancio si rifanno in
/// pochi secondi senza decodificare ogni volta migliaia di JPEG.
/// </summary>
static class FrameCache
{
    const int Magic = 0x4346594D;   // "MYFC"

    /// <summary>Elabora tutti i JPEG della cartella su <paramref name="threads"/> thread e scrive il file.</summary>
    public static void Build(StereoCalibration cal, LaserPlanes planes, string dir, string outPath, int threads)
    {
        var files = Directory.GetFiles(dir, "*.jpg").Order().ToArray();
        var frames = new FrameData[files.Length];
        var proc = new FrameProcessor(cal, planes);
        Parallel.For(0, files.Length, new ParallelOptions { MaxDegreeOfParallelism = threads }, i =>
        {
            var name = Path.GetFileNameWithoutExtension(files[i]);
            double t = name.Contains('_')
                ? double.Parse(name[(name.IndexOf('_') + 1)..], System.Globalization.CultureInfo.InvariantCulture)
                : i / 8.0;
            frames[i] = proc.Process(File.ReadAllBytes(files[i]), t);
        });
        using var w = new BinaryWriter(File.Create(outPath));
        w.Write(Magic);
        w.Write(frames.Length);
        foreach (var f in frames)
        {
            w.Write(f.Time);
            w.Write(f.Distance);
            w.Write(f.Markers.Length);
            foreach (var m in f.Markers)
            {
                w.Write(m.X); w.Write(m.Y); w.Write(m.Z);
            }
            WriteArr(w, f.Depths);
            w.Write(f.Segments.Count);
            foreach (var s in f.Segments)
            {
                WriteArr(w, s.U);
                WriteArr(w, s.V);
                w.Write(s.Planes.Length);
                foreach (int p in s.Planes) w.Write(p);
                foreach (int v in s.Votes) w.Write(v);
                foreach (var d in s.Depth) WriteArr(w, d);
            }
        }
    }

    public static List<FrameData> Load(string path)
    {
        using var r = new BinaryReader(new BufferedStream(File.OpenRead(path), 1 << 20));
        if (r.ReadInt32() != Magic)
            throw new InvalidDataException("non e' un file di fotogrammi elaborati: " + path);
        int n = r.ReadInt32();
        var res = new List<FrameData>(n);
        for (int i = 0; i < n; i++)
        {
            double time = r.ReadDouble(), dist = r.ReadDouble();
            var markers = new V3[r.ReadInt32()];
            for (int k = 0; k < markers.Length; k++)
                markers[k] = new V3(r.ReadDouble(), r.ReadDouble(), r.ReadDouble());
            var depths = ReadArr(r);
            int ns = r.ReadInt32();
            var segs = new List<LaserSegment>(ns);
            for (int s = 0; s < ns; s++)
            {
                var u = ReadArr(r);
                var v = ReadArr(r);
                int np = r.ReadInt32();
                var planes = new int[np];
                var votes = new int[np];
                for (int k = 0; k < np; k++) planes[k] = r.ReadInt32();
                for (int k = 0; k < np; k++) votes[k] = r.ReadInt32();
                var depth = new float[np][];
                for (int k = 0; k < np; k++) depth[k] = ReadArr(r);
                segs.Add(new LaserSegment(u, v, planes, votes, depth));
            }
            // il file tiene tutti i fotogrammi della registrazione, in ordine: la posizione e' il numero nel flusso
            res.Add(new FrameData(time, markers, segs, dist, depths) { Index = i });
        }
        return res;
    }

    static void WriteArr(BinaryWriter w, float[] a)
    {
        w.Write(a.Length);
        w.Write(MemoryMarshal.AsBytes(a.AsSpan()));
    }

    static float[] ReadArr(BinaryReader r)
    {
        var a = new float[r.ReadInt32()];
        r.BaseStream.ReadExactly(MemoryMarshal.AsBytes(a.AsSpan()));
        return a;
    }
}
