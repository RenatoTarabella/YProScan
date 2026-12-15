using OpenCvSharp;

namespace MetroYPro.Core;

/// <summary>Marker retroriflettenti: macchie chiare, tonde o ellittiche, nelle immagini rettificate.</summary>
public static class Markers
{
    /// <summary>
    /// Marker dell'immagine. <paramref name="quality"/> (se dato) riceve per ogni marker, nello stesso ordine, quanto e'
    /// "sporco": la frazione di pixel molto piu' chiari del marker (linea laser che lo attraversa) e la rotondita'
    /// della macchia. <paramref name="diag"/>: misure per la diagnostica (METRO_MKDIAG).
    /// </summary>
    public static List<(Point2f Center, float Radius)> Find(Mat rectified, int threshold = -1, List<float[]>? diag = null,
        List<(float Hot, float Circularity)>? quality = null)
    {
        if (threshold < 0)
            threshold = FindThreshold;
        using var bin = new Mat();
        Cv2.Threshold(rectified, bin, threshold, 255, ThresholdTypes.Binary);
        Cv2.FindContours(bin, out var contours, out _, RetrievalModes.External, ContourApproximationModes.ApproxNone);
        var list = new List<(Point2f, float)>();
        foreach (var c in contours)
        {
            double area = Cv2.ContourArea(c);
            if (area < 25 || area > 5000 || c.Length < 6)
                continue;
            double per = Cv2.ArcLength(c, true);
            double circ = 4 * Math.PI * area / (per * per);
            if (circ < 0.55)
                continue;
            var m = Cv2.Moments(c);
            var center = new Point2f((float)(m.M10 / m.M00), (float)(m.M01 / m.M00));
            float rad = (float)Math.Sqrt(area / Math.PI);
            var weighted = RefineCenter(rectified, c, threshold, center, out float hotFrac);
            if (!OldCentroid)
            {
                if (SymmetricCenters && SymmetricCenter(rectified, center, rad) is { } sc)
                    center = sc;
                else
                    center = EdgeCenters && EdgeCenter(rectified, center, rad) is { } ec ? ec : weighted;
            }
            list.Add((center, rad));
            quality?.Add((hotFrac, (float)circ));
            diag?.Add(Features(rectified, c, new Point2f((float)(m.M10 / m.M00), (float)(m.M01 / m.M00)), center, rad, threshold, circ));
        }
        return list;
    }

    /// <summary>
    /// Misure di un marker per la diagnostica dell'aggancio (METRO_MKDIAG): x, y, raggio, livello (mediana dentro),
    /// frazione di pixel "di linea" dentro (oltre 1,25 volte il livello), massimo dentro, rotondita', rapporto degli
    /// assi, spostamento del centro pesato dal baricentro (dx, dy), frazione di pixel sopra soglia nell'anello fuori.
    /// </summary>
    static float[] Features(Mat img, Point[] c, Point2f moment, Point2f center, float rad, int threshold, double circ)
    {
        var br = Cv2.BoundingRect(c);
        var big = new Rect(br.X - 8, br.Y - 8, br.Width + 16, br.Height + 16) & new Rect(0, 0, img.Cols, img.Rows);
        using var mask = new Mat(big.Size, MatType.CV_8UC1, Scalar.All(0));
        Cv2.DrawContours(mask, [c.Select(p => new Point(p.X - big.X, p.Y - big.Y)).ToArray()], -1, Scalar.All(255), -1);
        using var k = Cv2.GetStructuringElement(MorphShapes.Ellipse, new Size(5, 5));
        using var d1 = new Mat();
        using var d2 = new Mat();
        Cv2.Dilate(mask, d1, k);                  // +2 px
        Cv2.Dilate(d1, d2, k, iterations: 2);     // +6 px
        var ins = new List<byte>();
        int ring = 0, ringOn = 0;
        for (int y = 0; y < big.Height; y++)
            for (int x = 0; x < big.Width; x++)
            {
                byte v = img.At<byte>(big.Y + y, big.X + x);
                if (mask.At<byte>(y, x) != 0)
                    ins.Add(v);
                else if (d1.At<byte>(y, x) == 0 && d2.At<byte>(y, x) != 0)
                {
                    ring++;
                    if (v >= threshold)
                        ringOn++;
                }
            }
        ins.Sort();
        double level = ins.Count > 0 ? ins[ins.Count / 2] : 0;
        int hot = ins.Count(v => v > 1.25 * level);
        var e = c.Length >= 5 ? Cv2.FitEllipse(c) : default;
        double ratio = e.Size.Width > 0 && e.Size.Height > 0 ? Math.Max(e.Size.Width, e.Size.Height) / Math.Min(e.Size.Width, e.Size.Height) : 0;
        return [center.X, center.Y, rad, (float)level, ins.Count > 0 ? (float)hot / ins.Count : 0, ins.Count > 0 ? ins[^1] : 0,
            (float)circ, (float)ratio, center.X - moment.X, center.Y - moment.Y, ring > 0 ? (float)ringOn / ring : 0];
    }

    /// <summary>Un marker trovato, con le misure per la diagnostica.</summary>
    public sealed record Diag(Point2f Moment, Point2f Weighted, Point2f? Edge, float Radius, double Level, double Background,
        double Noise, double Circularity, double MaxInside, double AxisRatio);

    /// <summary>
    /// Diagnostica dei marker di un'immagine rettificata: livello (mediana dentro), fondo e rumore (anello fuori),
    /// rotondita' della macchia, pixel piu' chiaro dentro (linea laser), e i tre centri (baricentro, pesato, dal bordo).
    /// </summary>
    public static List<Diag> Diagnose(Mat rectified)
    {
        using var bin = new Mat();
        Cv2.Threshold(rectified, bin, FindThreshold, 255, ThresholdTypes.Binary);
        Cv2.FindContours(bin, out var contours, out _, RetrievalModes.External, ContourApproximationModes.ApproxNone);
        var list = new List<Diag>();
        foreach (var c in contours)
        {
            double area = Cv2.ContourArea(c);
            if (area < 25 || area > 5000 || c.Length < 6)
                continue;
            double per = Cv2.ArcLength(c, true);
            double circ = 4 * Math.PI * area / (per * per);
            if (circ < 0.55)
                continue;
            var m = Cv2.Moments(c);
            var c0 = new Point2f((float)(m.M10 / m.M00), (float)(m.M01 / m.M00));
            float rad = (float)Math.Sqrt(area / Math.PI);
            var br = Cv2.BoundingRect(c);
            var big = new Rect(br.X - 12, br.Y - 12, br.Width + 24, br.Height + 24) & new Rect(0, 0, rectified.Cols, rectified.Rows);
            var ins = new List<double>();
            var ring = new List<double>();
            double mx = 0;
            for (int y = big.Y; y < big.Bottom; y++)
                for (int x = big.X; x < big.Right; x++)
                {
                    double d = Math.Sqrt((x - c0.X) * (x - c0.X) + (y - c0.Y) * (y - c0.Y));
                    byte v = rectified.At<byte>(y, x);
                    if (d < 0.7 * rad)
                    {
                        ins.Add(v);
                        mx = Math.Max(mx, v);
                    }
                    else if (d > rad + 5 && d < rad + 11)
                        ring.Add(v);
                }
            if (ins.Count < 8 || ring.Count < 8)
                continue;
            ins.Sort();
            ring.Sort();
            double bg = ring[ring.Count / 2];
            // rumore del fondo: meta' dell'intervallo tra i quartili (le linee laser nell'anello non contano)
            double noise = (ring[ring.Count * 3 / 4] - ring[ring.Count / 4]) / 1.35;
            var e = c.Length >= 5 ? Cv2.FitEllipse(c) : default;
            double ratio = e.Size.Width > 0 ? Math.Max(e.Size.Width, e.Size.Height) / Math.Min(e.Size.Width, e.Size.Height) : 0;
            list.Add(new Diag(c0, RefineCenter(rectified, c, FindThreshold, c0, out _), EdgeCenter(rectified, c0, rad), rad,
                ins[ins.Count / 2], bg, noise, circ, mx, ratio));
        }
        return list;
    }

    /// <summary>Soglia di luminosita' dei marker (METRO_MARKER_THR, di serie 45: con 60 si perdevano 2/3 dei marker, 07/11/2026).</summary>
    public static int FindThreshold { get; set; } = int.TryParse(Environment.GetEnvironmentVariable("METRO_MARKER_THR"), out int mt) ? mt : 45;

    /// <summary>
    /// Soglia per tipo di oggetto. In Shiny l'esposizione bassa fa i marker scuri (livello ~67 su 255, fondo 16): 32
    /// (prova del 23/11/2026 sulla registrazione cross_shiny: 5821 -> 6336 fotogrammi agganciati, rms p50 0,357 -> 0,324).
    /// METRO_MARKER_THR vale sempre su tutte.
    /// </summary>
    public static int ThresholdFor(bool shiny) =>
        int.TryParse(Environment.GetEnvironmentVariable("METRO_MARKER_THR"), out int mt) ? mt : shiny ? 32 : 45;

    /// <summary>METRO_CENTROID=sym: centro "simmetrico" (vedi <see cref="SymmetricCenter"/>).</summary>
    public static bool SymmetricCenters { get; set; } = Environment.GetEnvironmentVariable("METRO_CENTROID") == "sym";

    /// <summary>
    /// Centro del disco indipendente da quanto e' chiaro il marker e dalle linee laser che lo attraversano:
    /// - ogni pixel pesa da 0 (fondo) a 1 (livello del marker): il bordo conta per la sua parte, il disco in modo uniforme,
    ///   e un marker debole si misura come uno forte (con la soglia fissa quello debole veniva ritagliato in cima);
    /// - i pixel molto piu' chiari del marker (linea laser) e i loro vicini si tolgono, e si toglie anche il pixel
    ///   opposto rispetto al centro: cosi' togliere la riga non sposta il baricentro dall'altra parte.
    /// Tre giri, ogni volta attorno al centro appena trovato. Null se il marker non si distingue dal fondo.
    /// </summary>
    static unsafe Point2f? SymmetricCenter(Mat img, Point2f c0, float r0)
    {
        if (r0 < 3)
            return null;
        int w = img.Cols, h = img.Rows;
        long stp = img.Step();
        byte* data = (byte*)img.Data;
        int R = (int)Math.Ceiling(1.45 * r0 + 4), ring0 = (int)(r0 + 5), ring1 = (int)(r0 + 11);
        int margin = Math.Max(R, ring1) + 3;
        if (c0.X - margin < 0 || c0.Y - margin < 0 || c0.X + margin >= w || c0.Y + margin >= h)
            return null;
        int cx0 = (int)Math.Round(c0.X), cy0 = (int)Math.Round(c0.Y);
        var ins = new List<byte>(256);
        var ring = new List<byte>(512);
        for (int y = -ring1; y <= ring1; y++)
            for (int x = -ring1; x <= ring1; x++)
            {
                int d2 = x * x + y * y;
                byte v = data[(cy0 + y) * stp + cx0 + x];
                if (d2 < 0.36 * r0 * r0)
                    ins.Add(v);
                else if (d2 > ring0 * ring0 && d2 <= ring1 * ring1)
                    ring.Add(v);
            }
        if (ins.Count < 6 || ring.Count < 12)
            return null;
        ins.Sort();
        ring.Sort();
        double level = ins[ins.Count / 2], bg = ring[ring.Count / 2];
        if (level - bg < 12)
            return null;
        double cap = level + Math.Max(25, 0.35 * (level - bg)), span = level - bg;
        // pixel "di linea": sopra il tetto, allargati di 2 px
        int side = 2 * (R + 3) + 1, off = R + 3;
        Span<bool> hot = side * side <= 4096 ? stackalloc bool[side * side] : new bool[side * side];
        hot.Clear();
        for (int y = -R - 1; y <= R + 1; y++)
            for (int x = -R - 1; x <= R + 1; x++)
                if (data[(cy0 + y) * stp + cx0 + x] > cap)
                    for (int dy = -2; dy <= 2; dy++)
                        for (int dx = -2; dx <= 2; dx++)
                            hot[(y + dy + off) * side + x + dx + off] = true;
        double cx = c0.X, cy = c0.Y;
        for (int it = 0; it < 3; it++)
        {
            double sw = 0, sx = 0, sy = 0;
            for (int y = -R; y <= R; y++)
                for (int x = -R; x <= R; x++)
                {
                    double px = cx0 + x, py = cy0 + y;
                    double ddx = px - cx, ddy = py - cy;
                    if (ddx * ddx + ddy * ddy > (1.45 * r0 + 2) * (1.45 * r0 + 2))
                        continue;
                    if (hot[(y + off) * side + x + off])
                        continue;
                    // il pixel opposto rispetto al centro attuale
                    int mx = (int)Math.Round(2 * cx - px) - cx0, my = (int)Math.Round(2 * cy - py) - cy0;
                    if (Math.Abs(mx) > R + 2 || Math.Abs(my) > R + 2 || hot[(my + off) * side + mx + off])
                        continue;
                    double v = (data[(cy0 + y) * stp + cx0 + x] - bg) / span;
                    if (v <= 0.08)
                        continue;               // rumore del fondo
                    if (v > 1)
                        v = 1;
                    sw += v;
                    sx += v * px;
                    sy += v * py;
                }
            if (sw < 0.5 * Math.PI * r0 * r0 * 0.4)
                return null;                    // resta meno di meta' disco: non ci si fida
            cx = sx / sw;
            cy = sy / sw;
        }
        if (Math.Abs(cx - c0.X) > 0.6 * r0 || Math.Abs(cy - c0.Y) > 0.6 * r0)
            return null;
        return new Point2f((float)cx, (float)cy);
    }

    /// <summary>
    /// METRO_CENTROID=edge: centro dal bordo (ellisse) invece che pesato con la luminosita'. Di serie spento: provato il
    /// 21/11/2026 su due scansioni Dark e due General, lo scarto di aggancio non cambia (Dark 0,362 -> 0,366 mm,
    /// General 0,155 -> 0,154) e in Dark si scartano piu' fotogrammi (665 -> 871).
    /// </summary>
    public static bool EdgeCenters { get; set; } = Environment.GetEnvironmentVariable("METRO_CENTROID") == "edge";

    /// <summary>
    /// Centro dal bordo: lungo 64 raggi dal centro si cerca dove la luminosita' scende a meta' tra marker e fondo, e
    /// sui punti trovati si adatta un'ellisse. I raggi dove passa una linea laser (pixel molto piu' chiari del marker
    /// vicino al bordo, o di nuovo chiaro subito fuori) si scartano: la linea non sposta piu' il centro. Serve in
    /// Dark, dove le linee attraversano i marker e li rigano di bianco. Null se il bordo non e' affidabile.
    /// </summary>
    static unsafe Point2f? EdgeCenter(Mat img, Point2f c0, float r0)
    {
        const int Rays = 64;
        if (r0 < 4)
            return null;
        int w = img.Cols, h = img.Rows;
        long stp = img.Step();
        byte* data = (byte*)img.Data;
        double maxRho = 2.0 * r0 + 4;
        if (c0.X - maxRho < 1 || c0.Y - maxRho < 1 || c0.X + maxRho > w - 2 || c0.Y + maxRho > h - 2)
            return null;
        double Px(double x, double y)
        {
            int x0 = (int)x, y0 = (int)y;
            double fx = x - x0, fy = y - y0;
            byte* p = data + y0 * stp + x0;
            return (p[0] * (1 - fx) + p[1] * fx) * (1 - fy) + (p[stp] * (1 - fx) + p[stp + 1] * fx) * fy;
        }
        // livello del marker (mediana vicino al centro) e del fondo (mediana nell'anello fuori)
        var ins = new List<double>(Rays * 4);
        var outs = new List<double>(Rays * 4);
        Span<double> cs = stackalloc double[Rays];
        Span<double> sn = stackalloc double[Rays];
        for (int k = 0; k < Rays; k++)
        {
            double a = 2 * Math.PI * k / Rays;
            cs[k] = Math.Cos(a);
            sn[k] = Math.Sin(a);
            for (double f = 0.15; f < 0.6; f += 0.15)
                ins.Add(Px(c0.X + cs[k] * f * r0, c0.Y + sn[k] * f * r0));
            for (double rho = 1.6 * r0 + 2; rho <= maxRho; rho += 1)
                outs.Add(Px(c0.X + cs[k] * rho, c0.Y + sn[k] * rho));
        }
        ins.Sort();
        outs.Sort();
        double level = ins[ins.Count / 2], bg = outs[outs.Count / 2];
        if (level - bg < 12)
            return null;
        double half = (level + bg) / 2, cap = level + Math.Max(25, 0.35 * (level - bg));
        var pts = new List<Point2f>(Rays);
        const double Step = 0.5;
        int nS = (int)((maxRho - 0.35 * r0) / Step);
        Span<double> prof = nS <= 256 ? stackalloc double[nS] : new double[nS];
        for (int k = 0; k < Rays; k++)
        {
            for (int i = 0; i < nS; i++)
            {
                double rho = 0.35 * r0 + i * Step;
                prof[i] = Px(c0.X + cs[k] * rho, c0.Y + sn[k] * rho);
            }
            // primo punto dove si scende sotto la meta' e ci si resta per 1,5 px
            int cross = -1;
            for (int i = 1; i < nS - 3; i++)
                if (prof[i - 1] >= half && prof[i] < half && prof[i + 1] < half && prof[i + 2] < half)
                {
                    cross = i;
                    break;
                }
            if (cross < 0)
                continue;
            // linea laser: pixel molto chiari da 2 px prima del bordo, o di nuovo sopra la meta' fino a 5 px dopo
            bool dirty = false;
            for (int i = Math.Max(0, cross - 4); i < Math.Min(nS, cross + 10) && !dirty; i++)
                dirty = i < cross ? prof[i] > cap : prof[i] >= half;
            // e niente pixel "bruciati" piu' dentro lungo lo stesso raggio: la riga bianca allarga il bordo
            for (int i = 0; i < cross - 4 && !dirty; i++)
                dirty = prof[i] > cap + 40;
            if (dirty)
                continue;
            double t = (prof[cross - 1] - half) / Math.Max(1e-6, prof[cross - 1] - prof[cross]);
            double rc = 0.35 * r0 + (cross - 1 + t) * Step;
            pts.Add(new Point2f((float)(c0.X + cs[k] * rc), (float)(c0.Y + sn[k] * rc)));
        }
        if (pts.Count < 24)
            return null;
        RotatedRect e = default;
        for (int round = 0; round < 3; round++)
        {
            if (pts.Count < 20)
                return null;
            e = Cv2.FitEllipse(pts);
            double a = e.Size.Width / 2, b = e.Size.Height / 2;
            if (!(a > 1) || !(b > 1))
                return null;
            double ang = e.Angle * Math.PI / 180, ca = Math.Cos(ang), sa = Math.Sin(ang), mean = (a + b) / 2;
            var keep = new List<Point2f>(pts.Count);
            foreach (var q in pts)
            {
                double dx = q.X - e.Center.X, dy = q.Y - e.Center.Y;
                double u = (dx * ca + dy * sa) / a, v = (-dx * sa + dy * ca) / b;
                if (Math.Abs(Math.Sqrt(u * u + v * v) - 1) * mean < 0.6)
                    keep.Add(q);
            }
            if (keep.Count == pts.Count)
                break;
            pts = keep;
        }
        // i punti rimasti devono coprire il giro: con un arco solo l'ellisse scappa
        Span<bool> sect = stackalloc bool[8];
        foreach (var q in pts)
            sect[(int)((Math.Atan2(q.Y - c0.Y, q.X - c0.X) + Math.PI) / (2 * Math.PI) * 8) % 8] = true;
        int covered = 0;
        foreach (bool bq in sect)
            if (bq)
                covered++;
        double minAx = Math.Min(e.Size.Width, e.Size.Height) / 2, maxAx = Math.Max(e.Size.Width, e.Size.Height) / 2;
        double shift = Math.Sqrt((e.Center.X - c0.X) * (e.Center.X - c0.X) + (e.Center.Y - c0.Y) * (e.Center.Y - c0.Y));
        if (pts.Count < 20 || covered < 6 || shift > 0.5 * r0 || minAx < 0.4 * r0 || maxAx > 1.8 * r0)
            return null;
        return e.Center;
    }

    /// <summary>
    /// Tetto dei pixel dentro il marker nel calcolo del centro, in multipli del livello del marker (METRO_MK_CAP).
    /// Di serie 1: tutto quello che supera il livello (linea laser, riflessi) pesa come il resto del disco. Fino al
    /// 25/11/2026 era 1,25 e quel 25% in piu' bastava a tirare il centro verso la linea: scarto di aggancio (mediana)
    /// 0,246 -> 0,204 mm sulla Cross Dark del mouse, 0,155 -> 0,110 sulla statuetta in General, 0,328 -> 0,290 in Shiny.
    /// </summary>
    public static double CapFactor { get; set; } = double.TryParse(Environment.GetEnvironmentVariable("METRO_MK_CAP"),
        System.Globalization.CultureInfo.InvariantCulture, out double cf) ? cf : 1.0;

    /// <summary>METRO_CENTROID=old: centro come baricentro della macchia binaria (com'era prima del 06/11/2026).</summary>
    public static bool OldCentroid { get; set; } = Environment.GetEnvironmentVariable("METRO_CENTROID") == "old";

    /// <summary>
    /// Centro al decimo di pixel: baricentro pesato con la luminosita' sopra il fondo, nella macchia allargata
    /// di 2 px (il bordo sfumato conta per la sua parte). I pixel molto piu' chiari del marker (la linea laser
    /// che lo attraversa) si riportano al livello del marker: non lo spostano piu' verso la linea.
    /// <paramref name="hot"/>: frazione dei pixel della macchia oltre 1,25 volte il livello (0 = marker uniforme).
    /// </summary>
    static Point2f RefineCenter(Mat img, Point[] contour, int threshold, Point2f fallback, out float hot)
    {
        hot = 0;
        var r = Cv2.BoundingRect(contour);
        r = new Rect(r.X - 3, r.Y - 3, r.Width + 6, r.Height + 6) & new Rect(0, 0, img.Cols, img.Rows);
        if (r.Width < 3 || r.Height < 3)
            return fallback;
        using var mask = new Mat(r.Size, MatType.CV_8UC1, Scalar.All(0));
        Cv2.DrawContours(mask, [contour.Select(p => new Point(p.X - r.X, p.Y - r.Y)).ToArray()], -1, Scalar.All(255), -1);
        using var big = new Mat();
        using var k5 = Cv2.GetStructuringElement(MorphShapes.Ellipse, new Size(5, 5));
        Cv2.Dilate(mask, big, k5);
        using var roi = new Mat(img, r);
        // livello del marker: mediana dei pixel dentro la macchia
        var inside = new List<byte>();
        for (int y = 0; y < r.Height; y++)
            for (int x = 0; x < r.Width; x++)
                if (mask.At<byte>(y, x) != 0)
                    inside.Add(roi.At<byte>(y, x));
        if (inside.Count < 10)
            return fallback;
        inside.Sort();
        double level = inside[inside.Count / 2];
        double bg = Math.Min(threshold * 0.5, level * 0.5);
        double cap = level * CapFactor;
        int nHot = 0;
        foreach (byte v in inside)
            if (v > level * 1.25)
                nHot++;
        hot = (float)nHot / inside.Count;
        double sw = 0, sx = 0, sy = 0;
        for (int y = 0; y < r.Height; y++)
            for (int x = 0; x < r.Width; x++)
            {
                if (big.At<byte>(y, x) == 0)
                    continue;
                // nella fascia di bordo (fuori dalla macchia) niente sopra il livello: una linea laser li' non pesa
                double v = Math.Min(roi.At<byte>(y, x), mask.At<byte>(y, x) != 0 ? cap : level) - bg;
                if (v <= 0)
                    continue;
                sw += v;
                sx += v * x;
                sy += v * y;
            }
        return sw > 0 ? new Point2f((float)(r.X + sx / sw), (float)(r.Y + sy / sw)) : fallback;
    }

    /// <summary>
    /// Maschera dei marker per togliere i punti laser che ci cadono sopra: piu' permissiva di <see cref="Find"/>
    /// (anche marker attraversati dalla linea o piu' scuri). Apertura di 7 px (via le linee sottili), soglia,
    /// macchie piccole a forma di ellisse (un oggetto chiaro grande non entra), allargate di qualche pixel.
    /// </summary>
    public static Mat Mask(Mat rectified, int threshold = -1, int grow = 4)
    {
        using var k7 = Cv2.GetStructuringElement(MorphShapes.Ellipse, new Size(7, 7));
        using var open = new Mat();
        Cv2.MorphologyEx(rectified, open, MorphTypes.Open, k7);
        using var bin = new Mat();
        Cv2.Threshold(open, bin, threshold < 0 ? MaskThreshold : threshold, 255, ThresholdTypes.Binary);
        Cv2.FindContours(bin, out var contours, out _, RetrievalModes.External, ContourApproximationModes.ApproxNone);
        var mask = new Mat(rectified.Size(), MatType.CV_8UC1, Scalar.All(0));
        foreach (var c in contours)
        {
            double area = Cv2.ContourArea(c);
            if (area < 15 || area > 6000 || c.Length < 5)
                continue;
            var e = Cv2.FitEllipse(c);
            double ellArea = Math.PI * e.Size.Width * e.Size.Height / 4;
            // asse minore >= 10 px: i tratti di linea laser piu' grossi (6-7 px dopo l'apertura) restano fuori
            if (ellArea <= 0 || area / ellArea < 0.8 || Math.Min(e.Size.Width, e.Size.Height) < 10)
                continue;
            Cv2.Ellipse(mask, new RotatedRect(e.Center, new Size2f(e.Size.Width + 2 * grow, e.Size.Height + 2 * grow), e.Angle),
                Scalar.All(255), -1);
        }
        return mask;
    }

    public static int MaskThreshold { get; set; } =
        int.TryParse(Environment.GetEnvironmentVariable("METRO_MASK_THR"), out int t) ? t : 35;

    /// <summary>
    /// Cerchi scuri su fondo chiaro (tavola di calibrazione di ceramica): soglia locale adattiva,
    /// macchie tonde. Gli anelli codificati non sono tondi pieni e restano fuori; il loro punto centrale entra.
    /// </summary>
    public static List<(Point2f Center, float Radius)> FindDark(Mat rectified, int minArea = 20, int maxArea = 3000)
    {
        // 1. via le linee laser (sottili e chiare): apertura con un disco di 7 px
        using var k7 = Cv2.GetStructuringElement(MorphShapes.Ellipse, new Size(7, 7));
        using var noLines = new Mat();
        Cv2.MorphologyEx(rectified, noLines, MorphTypes.Open, k7);
        // 2. macchie scure piu' piccole di ~31 px in rilievo (black-hat), 3. soglia automatica
        using var k31 = Cv2.GetStructuringElement(MorphShapes.Ellipse, new Size(31, 31));
        using var bh = new Mat();
        Cv2.MorphologyEx(noLines, bh, MorphTypes.BlackHat, k31);
        using var bin = new Mat();
        Cv2.Threshold(bh, bin, 0, 255, ThresholdTypes.Binary | ThresholdTypes.Otsu);
        Cv2.FindContours(bin, out var contours, out _, RetrievalModes.External, ContourApproximationModes.ApproxNone);
        var list = new List<(Point2f, float)>();
        foreach (var c in contours)
        {
            double area = Cv2.ContourArea(c);
            if (area < minArea || area > maxArea || c.Length < 6)
                continue;
            double per = Cv2.ArcLength(c, true);
            if (4 * Math.PI * area / (per * per) < 0.6)
                continue;
            var m = Cv2.Moments(c);
            list.Add((new Point2f((float)(m.M10 / m.M00), (float)(m.M01 / m.M00)), (float)Math.Sqrt(area / Math.PI)));
        }
        return list;
    }

    /// <summary>
    /// Come <see cref="Match"/>, poi i marker ambigui (piu' candidati nella stessa riga): si sceglie il candidato con la
    /// disparita' piu' vicina a quella delle coppie sicure vicine nell'immagine (entro <paramref name="maxDispDiff"/> px),
    /// solo se e' l'unico cosi' vicino. Serve dove i marker sono fitti e molti cadono sulla stessa riga.
    /// </summary>
    public static List<(Point2f L, Point2f R)> MatchWithNeighbors(List<(Point2f Center, float Radius)> left,
        List<(Point2f Center, float Radius)> right, double maxDy, Func<double, bool> disparityOk, double maxDispDiff = 25)
    {
        var sure = Match(left, right, maxDy, disparityOk);
        if (sure.Count < 3)
            return sure;
        var usedL = sure.Select(p => p.L).ToHashSet();
        var usedR = sure.Select(p => p.R).ToHashSet();
        var res = new List<(Point2f L, Point2f R)>(sure);
        foreach (var (l, _) in left)
        {
            if (usedL.Contains(l))
                continue;
            // disparita' attesa: media delle 3 coppie sicure piu' vicine nell'immagine sinistra
            var near = sure.OrderBy(p => (p.L.X - l.X) * (p.L.X - l.X) + (p.L.Y - l.Y) * (p.L.Y - l.Y)).Take(3).ToList();
            double expected = near.Average(p => p.L.X - p.R.X);
            var cand = right.Where(r => !usedR.Contains(r.Center) && Math.Abs(r.Center.Y - l.Y) < maxDy
                    && disparityOk(l.X - r.Center.X) && Math.Abs(l.X - r.Center.X - expected) < maxDispDiff)
                .ToList();
            if (cand.Count != 1)
                continue;
            res.Add((l, cand[0].Center));
            usedR.Add(cand[0].Center);
        }
        return res;
    }

    /// <summary>Coppie sinistra/destra: stessa riga (|dy| piccolo), disparita' in un intervallo; solo coppie univoche.</summary>
    public static List<(Point2f L, Point2f R)> Match(List<(Point2f Center, float Radius)> left,
        List<(Point2f Center, float Radius)> right, double maxDy, Func<double, bool> disparityOk)
    {
        var pairs = new List<(Point2f, Point2f)>();
        foreach (var (l, _) in left)
        {
            var cand = right.Where(r => Math.Abs(r.Center.Y - l.Y) < maxDy && disparityOk(l.X - r.Center.X)).ToList();
            if (cand.Count != 1)
                continue;
            var r0 = cand[0].Center;
            // univoca anche al contrario
            if (left.Count(o => Math.Abs(o.Center.Y - r0.Y) < maxDy && disparityOk(o.Center.X - r0.X)) != 1)
                continue;
            pairs.Add((l, r0));
        }
        return pairs;
    }
}
