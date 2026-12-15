using OpenCvSharp;

namespace MetroYPro.Core;

/// <summary>
/// Fotogramma Full Field decompresso (2.880.000 byte, misurato il 07/11/2026): profondita' 800x600 uint16 in centesimi
/// di mm calcolata dallo scanner, poi 4 immagini IR 800x600 rettificate: 0 e 1 senza motivo (sinistra, destra),
/// 2 e 3 con il motivo proiettato.
/// </summary>
public sealed class FullFieldFrame
{
    public const int W = 800, H = 600, Size = W * H * 6;
    public byte[] Raw { get; }

    public FullFieldFrame(byte[] compressed)
    {
        Raw = Qlz.Decompress(compressed);
        if (Raw.Length != Size)
            throw new InvalidDataException($"Full Field: {Raw.Length} byte invece di {Size}");
    }

    /// <summary>Profondita' in mm del pixel (u, v), 0 = niente.</summary>
    public double Depth(int u, int v) => BitConverter.ToUInt16(Raw, 2 * (v * W + u)) / 100.0;

    /// <summary>Immagine IR k (0..3) come Mat 800x600 (copia).</summary>
    public Mat Ir(int k)
    {
        var m = new Mat(H, W, MatType.CV_8UC1);
        System.Runtime.InteropServices.Marshal.Copy(Raw, 2 * W * H + k * W * H, m.Data, W * H);
        return m;
    }

    public static bool IsFullField(byte[] data) => data.Length > 9 && data[0] == 0x47 && Qlz.DecompressedSize(data) == Size;
}

/// <summary>
/// Dal fotogramma Full Field ai dati 3D come per i laser: marker stereo dalle immagini IR senza motivo (portate a
/// 1600x1200 per usare la stessa taratura), punti dalla profondita' dello scanner. Ogni riga di pixel validi diventa
/// un segmento gia' sicuro: aggancio, nuvola e rifinitura funzionano come per le linee laser.
/// </summary>
public sealed class FullFieldProcessor(StereoCalibration cal)
{
    const double MinZ = 120, MaxZ = 1000;
    readonly double _f = cal.F, _b = cal.Baseline, _dcx = cal.DeltaCx;
    readonly double _cx = cal.P1.At<double>(0, 2), _cy = cal.P1.At<double>(1, 2);

    /// <summary>
    /// Un pixel ogni Step in x e y. 1 = tutti i pixel (0,4 mm a 25 cm): 5 volte i punti sul busto di prova rispetto a 2,
    /// viso leggibile; costa 4 volte la memoria dei fotogrammi. METRO_FF_STEP per le prove.
    /// </summary>
    public int Step { get; init; } = int.TryParse(Environment.GetEnvironmentVariable("METRO_FF_STEP"), out int st) && st >= 1 ? st : 1;

    /// <summary>
    /// Raggio (px a 800x600) della finestra attorno a ogni pixel: tutta misurata e senza salti oltre <see cref="MaxJump"/>,
    /// altrimenti il pixel si scarta (bordi, dove lo scanner sbaglia di piu'); se buona, la profondita' e' la media.
    /// 0 = profondita' cosi' come arriva. METRO_FF_R per le prove.
    /// </summary>
    public int Radius { get; init; } = int.TryParse(Environment.GetEnvironmentVariable("METRO_FF_R"), out int r) ? r : 2;

    /// <summary>Frazione minima di pixel misurati nella finestra (sotto: bordo o zona incerta).</summary>
    public double MinFill { get; init; } = double.TryParse(Environment.GetEnvironmentVariable("METRO_FF_FILL"),
        System.Globalization.CultureInfo.InvariantCulture, out double mf) ? mf : 0.5;

    /// <summary>Salto massimo (mm) dentro la finestra.</summary>
    public double MaxJump { get; init; } = 2.0;

    /// <summary>Correzione di scala della profondita' dello scanner (1 = come arriva).</summary>
    public double DepthScale { get; init; } = 1;

    public FrameData Process(byte[] compressed, double time)
    {
        var ff = new FullFieldFrame(compressed);
        var markers = FindMarkers(ff, out var ml);
        var segs = new List<LaserSegment>();
        var zs = new List<float>();
        var u = new List<float>();
        var v = new List<float>();
        var d = new List<float>();
        const int W = FullFieldFrame.W, H = FullFieldFrame.H;
        var raw = new float[W * H];
        for (int i = 0; i < raw.Length; i++)
            raw[i] = (float)(BitConverter.ToUInt16(ff.Raw, 2 * i) / 100.0 * DepthScale);
        int rad = Radius;
        // profondita' lisciata dei punti tenuti, sulla griglia a passo Step: da qui le normali per l'aggancio sulla forma
        int gw = (W + Step - 1) / Step, gh = (H + Step - 1) / Step;
        var sm = new float[gw * gh];
        for (int y = 0; y < H; y += Step)
        {
            u.Clear(); v.Clear(); d.Clear();
            for (int x = 0; x < W; x += Step)
            {
                double z = raw[y * W + x];
                if (!(z > MinZ && z < MaxZ))
                    continue;
                // bordi delle zone misurate e salti di profondita' fuori; dentro, media della finestra (2r+1)^2
                if (rad > 0)
                {
                    if (x < rad || y < rad || x >= W - rad || y >= H - rad)
                        continue;
                    double sum = 0;
                    int n = 0;
                    bool ok = true;
                    for (int yy = y - rad; yy <= y + rad && ok; yy++)
                        for (int xx = x - rad; xx <= x + rad; xx++)
                        {
                            float q = raw[yy * W + xx];
                            if (!(q > MinZ))
                                continue;
                            if (Math.Abs(q - z) > MaxJump)
                            {
                                ok = false;
                                break;
                            }
                            sum += q;
                            n++;
                        }
                    if (!ok || n < MinFill * (2 * rad + 1) * (2 * rad + 1))
                        continue;
                    z = sum / n;
                }
                // centro del pixel 800x600 nelle coordinate 1600x1200 della taratura
                double X = 2 * x + 0.5, Y = 2 * y + 0.5;
                if (NearMarker(ml, X, Y))
                    continue;
                u.Add((float)((X - _cx) / _f));
                v.Add((float)((Y - _cy) / _f));
                d.Add((float)z);
                sm[(y / Step) * gw + x / Step] = (float)z;
                if ((x / Step) % 4 == 0)
                    zs.Add((float)z);
            }
            if (u.Count >= 4)
                segs.Add(new LaserSegment([.. u], [.. v], [0], [1000], [[.. d]]));
        }
        zs.Sort();
        if (zs.Count < 20)
            zs = markers.Select(m => (float)m.Z).Order().ToList();
        var (txyz, tnrm) = TrackPoints(sm, gw, gh);
        var (fxyz, fdesc) = Features(ff, raw);
        return new FrameData(time, markers, segs, zs.Count == 0 ? double.NaN : zs[zs.Count / 2], [.. zs])
        {
            TrackXyz = txyz, TrackNrm = tnrm, FeatXyz = fxyz, FeatDesc = fdesc,
        };
    }

    /// <summary>
    /// Punti e normali per l'aggancio: i punti della griglia lisciata, normale dal prodotto vettoriale delle
    /// differenze a +-2 celle in x e y (+-1 dove mancano). Via i punti senza i 4 vicini o su un salto di profondita'.
    /// </summary>
    /// <summary>METRO_FEAT=0 spegne l'aggancio sul disegno.</summary>
    public static bool UseFeatures { get; set; } = Environment.GetEnvironmentVariable("METRO_FEAT") != "0";
    readonly ORB _orb = ORB.Create(700);
    readonly CLAHE _clahe = Cv2.CreateCLAHE(3.0, new Size(8, 8));

    /// <summary>
    /// Dettagli del disegno sull'immagine IR sinistra senza motivo (scura: prima contrasto 1%-99,5%, poi CLAHE).
    /// Si tengono solo quelli con profondita' misurata e senza salti attorno (3x3): il punto 3D deve essere affidabile.
    /// </summary>
    (float[]? Xyz, byte[]? Desc) Features(FullFieldFrame ff, float[] raw)
    {
        if (!UseFeatures)
            return (null, null);
        const int W = FullFieldFrame.W, H = FullFieldFrame.H;
        using var ir = ff.Ir(0);
        var hist = new int[256];
        unsafe
        {
            byte* px = (byte*)ir.Data;
            for (int i = 0; i < W * H; i += 5)
                hist[px[i]]++;
        }
        int tot = (W * H + 4) / 5, acc = 0, lo = 0, hi = 255;
        for (int b = 0; b < 256; b++)
        {
            acc += hist[b];
            if (acc <= tot / 100)
                lo = b;
            if (acc <= tot - tot / 200)
                hi = b;
        }
        hi = Math.Max(hi, lo + 4);
        using var st = new Mat();
        ir.ConvertTo(st, MatType.CV_8UC1, 255.0 / (hi - lo), -255.0 * lo / (hi - lo));
        using var eq = new Mat();
        _clahe.Apply(st, eq);
        using var desc = new Mat();
        _orb.DetectAndCompute(eq, null, out var kps, desc);
        if (kps.Length == 0 || desc.Rows != kps.Length || desc.Cols != 32)
            return ([], []);
        var all = new byte[kps.Length * 32];
        for (int r = 0; r < kps.Length; r++)
            System.Runtime.InteropServices.Marshal.Copy(desc.Ptr(r), all, r * 32, 32);
        var xyz = new List<float>(kps.Length * 3);
        var keep = new List<byte>(kps.Length * 32);
        Span<float> zs = stackalloc float[9];
        for (int k = 0; k < kps.Length; k++)
        {
            double fx = kps[k].Pt.X, fy = kps[k].Pt.Y;
            int x = (int)Math.Round(fx), y = (int)Math.Round(fy);
            if (x < 1 || y < 1 || x >= W - 1 || y >= H - 1)
                continue;
            int n = 0;
            for (int dy = -1; dy <= 1; dy++)
                for (int dx = -1; dx <= 1; dx++)
                {
                    float q = raw[(y + dy) * W + x + dx];
                    if (q > MinZ && q < MaxZ)
                        zs[n++] = q;
                }
            if (n < 6)
                continue;
            zs[..n].Sort();
            if (zs[n - 1] - zs[0] > 1.5f)
                continue;                   // bordo o salto: profondita' non affidabile
            double z = zs[n / 2];
            double X = 2 * fx + 0.5, Y = 2 * fy + 0.5;
            xyz.Add((float)((X - _cx) / _f * z)); xyz.Add((float)((Y - _cy) / _f * z)); xyz.Add((float)z);
            for (int b = 0; b < 32; b++)
                keep.Add(all[k * 32 + b]);
        }
        return ([.. xyz], [.. keep]);
    }

    const int MaxTrackPoints = 12000;

    (float[] Xyz, float[] Nrm) TrackPoints(float[] sm, int gw, int gh)
    {
        var xyz = new List<float>(3 * 16384);
        var nrm = new List<float>(3 * 16384);
        V3 P(int gx, int gy, double z) => new((2.0 * gx * Step + 0.5 - _cx) / _f * z, (2.0 * gy * Step + 0.5 - _cy) / _f * z, z);
        int dmax = Math.Max(1, 4 / Step), dmin = Math.Max(1, dmax / 2);
        for (int gy = dmax; gy < gh - dmax; gy++)
            for (int gx = dmax; gx < gw - dmax; gx++)
            {
                double z = sm[gy * gw + gx];
                if (z <= 0)
                    continue;
                // vicini a 4 px (normale piu' stabile); dove mancano, a 2 px
                int d = dmax;
                double zl = 0, zr = 0, zu = 0, zd = 0;
                for (; d >= dmin; d -= dmin)
                {
                    zl = sm[gy * gw + gx - d]; zr = sm[gy * gw + gx + d]; zu = sm[(gy - d) * gw + gx]; zd = sm[(gy + d) * gw + gx];
                    if (zl > 0 && zr > 0 && zu > 0 && zd > 0
                        && Math.Abs(zl - z) < 3 && Math.Abs(zr - z) < 3 && Math.Abs(zu - z) < 3 && Math.Abs(zd - z) < 3)
                        break;
                }
                if (d < dmin)
                    continue;
                var p = P(gx, gy, z);
                var n = (P(gx + d, gy, zr) - P(gx - d, gy, zl)).Cross(P(gx, gy + d, zd) - P(gx, gy - d, zu));
                double nl = n.Length;
                if (nl < 1e-9)
                    continue;
                n *= 1 / nl;
                if (n.Dot(p) > 0)
                    n *= -1;                    // verso lo scanner
                // superfici quasi di taglio: profondita' poco affidabile
                if (-n.Dot(p) / p.Length < 0.25)
                    continue;
                xyz.Add((float)p.X); xyz.Add((float)p.Y); xyz.Add((float)p.Z);
                nrm.Add((float)n.X); nrm.Add((float)n.Y); nrm.Add((float)n.Z);
            }
        // al massimo MaxTrackPoints (i fotogrammi restano in memoria fino a fine scansione)
        int cnt = xyz.Count / 3, k = (cnt + MaxTrackPoints - 1) / MaxTrackPoints;
        if (k <= 1)
            return ([.. xyz], [.. nrm]);
        // passo dispari: le righe hanno lunghezze diverse, cosi' i punti tenuti non si allineano in colonne
        k |= 1;
        var ox = new float[3 * ((cnt + k - 1) / k)];
        var on = new float[ox.Length];
        for (int i = 0, o = 0; i < cnt; i += k, o += 3)
        {
            ox[o] = xyz[3 * i]; ox[o + 1] = xyz[3 * i + 1]; ox[o + 2] = xyz[3 * i + 2];
            on[o] = nrm[3 * i]; on[o + 1] = nrm[3 * i + 1]; on[o + 2] = nrm[3 * i + 2];
        }
        return (ox, on);
    }

    static bool NearMarker(List<(Point2f Center, float Radius)> ml, double x, double y)
    {
        foreach (var (c, r) in ml)
        {
            double dx = x - c.X, dy = y - c.Y, rr = r * 1.6 + 3;
            if (dx * dx + dy * dy < rr * rr)
                return true;
        }
        return false;
    }

    V3[] FindMarkers(FullFieldFrame ff, out List<(Point2f Center, float Radius)> ml)
    {
        using var l8 = ff.Ir(0);
        using var r8 = ff.Ir(1);
        using var l = new Mat();
        using var r = new Mat();
        Cv2.Resize(l8, l, new Size(1600, 1200), 0, 0, InterpolationFlags.Linear);
        Cv2.Resize(r8, r, new Size(1600, 1200), 0, 0, InterpolationFlags.Linear);
        ml = Markers.Find(l);
        var mr = Markers.Find(r);
        return Triangulate(ml, mr);
    }

    V3[] Triangulate(List<(Point2f Center, float Radius)> ml, List<(Point2f Center, float Radius)> mr)
    {
        bool DispOk(double dx)
        {
            double dd = dx + _dcx;
            return dd > _f * _b / MaxZ && dd < _f * _b / MinZ;
        }
        return Markers.MatchWithNeighbors(ml, mr, 1.5, DispOk)
            .Select(p =>
            {
                double z = _f * _b / (p.L.X - p.R.X + _dcx);
                return new V3((p.L.X - _cx) * z / _f, (p.L.Y - _cy) * z / _f, z);
            }).ToArray();
    }

    /// <summary>
    /// Controllo della taratura su una tavola a cerchi scuri: per ogni cerchio trovato in tutte e due le immagini IR,
    /// profondita' stereo (nostra taratura) contro profondita' dello scanner attorno al cerchio, e scarto verticale.
    /// </summary>
    public List<(double Zs, double Zf, double Dy, double X, double Y)> CheckDots(byte[] compressed)
    {
        var ff = new FullFieldFrame(compressed);
        using var l8 = ff.Ir(0);
        using var r8 = ff.Ir(1);
        using var l = new Mat();
        using var r = new Mat();
        Cv2.Resize(l8, l, new Size(1600, 1200), 0, 0, InterpolationFlags.Linear);
        Cv2.Resize(r8, r, new Size(1600, 1200), 0, 0, InterpolationFlags.Linear);
        var dl = Markers.FindDark(l);
        var dr = Markers.FindDark(r);
        bool DispOk(double dx)
        {
            double dd = dx + _dcx;
            return dd > _f * _b / MaxZ && dd < _f * _b / MinZ;
        }
        var res = new List<(double, double, double, double, double)>();
        foreach (var (pl, pr) in Markers.Match(dl, dr, 3, DispOk))
        {
            double zs = _f * _b / (pl.X - pr.X + _dcx);
            // profondita' dello scanner: mediana nell'anello attorno al cerchio (dentro al cerchio puo' mancare)
            var ring = new List<double>();
            int cu = (int)(pl.X / 2), cv = (int)(pl.Y / 2);
            for (int y = cv - 8; y <= cv + 8; y++)
                for (int x = cu - 8; x <= cu + 8; x++)
                {
                    if (x < 0 || y < 0 || x >= FullFieldFrame.W || y >= FullFieldFrame.H)
                        continue;
                    double z = ff.Depth(x, y);
                    if (z > 0)
                        ring.Add(z);
                }
            if (ring.Count < 10)
                continue;
            ring.Sort();
            res.Add((zs, ring[ring.Count / 2], pl.Y - pr.Y, pl.X, pl.Y));
        }
        return res;
    }
}
