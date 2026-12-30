using System.Runtime.CompilerServices;
using System.Runtime.Intrinsics;
using System.Runtime.Intrinsics.X86;
using OpenCvSharp;

namespace MetroYPro.Core;

/// <summary>
/// Calibrazione stereo dello scanner (camparam.yaml scaricato da /data/camparam/).
/// Due camere 1600x1200; nel fotogramma JPEG 1600x2400 la sinistra e' sopra, la destra sotto.
/// La rettifica e' ricalcolata con stereoRectify e confrontata con pL/pR del file.
/// </summary>
public sealed class StereoCalibration : IDisposable
{
    public Size ImageSize { get; }
    public Mat K1 { get; } = new();
    public Mat D1 { get; } = new();
    public Mat K2 { get; } = new();
    public Mat D2 { get; } = new();
    public Mat R { get; } = new();
    public Mat T { get; } = new();

    /// <summary>pL, pR, Q come scritti dallo scanner.</summary>
    public Mat FileP1 { get; } = new();
    public Mat FileP2 { get; } = new();
    public Mat FileQ { get; } = new();

    // rettifica calcolata
    public Mat R1 { get; } = new();
    public Mat R2 { get; } = new();
    public Mat P1 { get; } = new();
    public Mat P2 { get; } = new();
    public Mat Q { get; } = new();

    readonly Mat _map1L = new(), _map2L = new(), _map1R = new(), _map2R = new();

    /// <summary>Focale rettificata (px) e base (mm).</summary>
    public double F => P1.At<double>(0, 0);
    public double Baseline => -P2.At<double>(0, 3) / P2.At<double>(0, 0);
    /// <summary>Differenza dei centri ottici rettificati cx2 - cx1 (px): entra nella disparita'.</summary>
    public double DeltaCx => P2.At<double>(0, 2) - P1.At<double>(0, 2);

    public StereoCalibration(string yamlPath)
    {
        using var fs = new FileStorage(yamlPath, FileStorage.Modes.Read);
        ImageSize = new Size(int.Parse(fs["width"]!.ReadString()), int.Parse(fs["height"]!.ReadString()));
        fs["cameraMatrixL"]!.ReadMat().CopyTo(K1);
        fs["distCoeffL"]!.ReadMat().CopyTo(D1);
        fs["cameraMatrixR"]!.ReadMat().CopyTo(K2);
        fs["distCoeffR"]!.ReadMat().CopyTo(D2);
        fs["steroRotation"]!.ReadMat().CopyTo(R);
        fs["steroTranslation"]!.ReadMat().CopyTo(T);
        fs["pL"]!.ReadMat().CopyTo(FileP1);
        fs["pR"]!.ReadMat().CopyTo(FileP2);
        fs["Q"]!.ReadMat().CopyTo(FileQ);

        Cv2.StereoRectify(K1, D1, K2, D2, ImageSize, R, T, R1, R2, P1, P2, Q,
            StereoRectificationFlags.None, alpha: -1, newImageSize: ImageSize, out _, out _);

        Cv2.InitUndistortRectifyMap(K1, D1, R1, P1, ImageSize, MatType.CV_32FC1, _map1L, _map2L);
        Cv2.InitUndistortRectifyMap(K2, D2, R2, P2, ImageSize, MatType.CV_32FC1, _map1R, _map2R);
        InitFast();
    }

    /// <summary>Divide il fotogramma 1600x2400 in sinistra (sopra) e destra (sotto) e le rettifica.</summary>
    public (Mat Left, Mat Right) Rectify(Mat stacked)
    {
        int h = ImageSize.Height, w = ImageSize.Width;
        if (_fastL is not null && _fastR is not null && stacked.Type() == MatType.CV_8UC1 && stacked.IsContinuous()
            && stacked.Cols == w && stacked.Rows == 2 * h && stacked.Step() == w)
        {
            var fl = new Mat(h, w, MatType.CV_8UC1);
            var fr = new Mat(h, w, MatType.CV_8UC1);
            _fastL.Apply(stacked, 0, fl);
            _fastR.Apply(stacked, h, fr);
            return (fl, fr);
        }
        return RectifyOpenCv(stacked);
    }

    /// <summary>La rettifica fatta da OpenCV (remap): quella di sempre, e il riferimento per quella veloce.</summary>
    (Mat Left, Mat Right) RectifyOpenCv(Mat stacked)
    {
        int h = ImageSize.Height;
        using var top = new Mat(stacked, new Rect(0, 0, ImageSize.Width, h));
        using var bottom = new Mat(stacked, new Rect(0, h, ImageSize.Width, h));
        var l = new Mat();
        var r = new Mat();
        Cv2.Remap(top, l, _map1L, _map2L, InterpolationFlags.Linear);
        Cv2.Remap(bottom, r, _map1R, _map2R, InterpolationFlags.Linear);
        return (l, r);
    }

    /// <summary>Vero se la rettifica usa il conto veloce (falso: remap di OpenCV; METRO_FAST_REMAP=0 lo spegne).</summary>
    public bool FastRectify => _fastL is not null && _fastR is not null;

    FastRemap? _fastL, _fastR;

    /// <summary>
    /// Prepara la rettifica veloce e la prova contro remap di OpenCV su immagini di rumore (ogni pixel, tutti i
    /// valori): si usa solo se esce identica byte per byte, se no resta remap.
    /// </summary>
    void InitFast()
    {
        if (Environment.GetEnvironmentVariable("METRO_FAST_REMAP") == "0" || !FastRemap.Supported)
            return;
        try
        {
            int h = ImageSize.Height, w = ImageSize.Width;
            var fl = new FastRemap(_map1L, _map2L, w, h, 2 * h, 0);
            var fr = new FastRemap(_map1R, _map2R, w, h, 2 * h, h);
            var rnd = new Random(20261230);
            var bytes = new byte[2 * h * w];
            for (int round = 0; round < 3; round++)
            {
                rnd.NextBytes(bytes);
                if (round == 2)                               // tutto bianco: i bordi e l'arrotondamento al massimo
                    Array.Fill(bytes, (byte)255);
                using var noise = new Mat(2 * h, w, MatType.CV_8UC1);
                System.Runtime.InteropServices.Marshal.Copy(bytes, 0, noise.Data, bytes.Length);
                var (a, b) = RectifyOpenCv(noise);
                using var c = new Mat(h, w, MatType.CV_8UC1);
                using var d = new Mat(h, w, MatType.CV_8UC1);
                fl.Apply(noise, 0, c);
                fr.Apply(noise, h, d);
                using var diff = new Mat();
                Cv2.Absdiff(a, c, diff);
                int bad = Cv2.CountNonZero(diff);
                Cv2.Absdiff(b, d, diff);
                bad += Cv2.CountNonZero(diff);
                a.Dispose();
                b.Dispose();
                if (bad != 0)
                    return;
            }
            _fastL = fl;
            _fastR = fr;
        }
        catch (Exception)
        {
            // resta remap di OpenCV
        }
    }

    public void Dispose()
    {
        foreach (var m in new[] { K1, D1, K2, D2, R, T, FileP1, FileP2, FileQ, R1, R2, P1, P2, Q, _map1L, _map2L, _map1R, _map2R })
            m.Dispose();
    }
}

/// <summary>
/// Rettifica di una camera senza remap di OpenCV, con lo stesso risultato byte per byte.
/// remap con interpolazione lineare su immagini a 8 bit lavora cosi': la posizione nella sorgente si arrotonda a 1/32
/// di pixel (parte intera sx, sy e frazioni fx, fy da 0 a 31) e il pixel esce dalla media pesata dei quattro vicini,
/// in interi: ((32-fy)((32-fx) p00 + fx p01) + fy ((32-fx) p10 + fx p11) + 512) / 1024; un vicino fuori dall'immagine
/// vale 0. Qui posizioni e frazioni si calcolano una volta sola (con convertMaps di OpenCV, cosi' l'arrotondamento e'
/// il suo) e a ogni fotogramma restano solo le quattro letture e la media, 16 pixel alla volta (8 senza AVX-512).
/// remap ci metteva 4,2 ms a immagine su un core (o 1,3 ms tenendone occupati quattro).
/// StereoCalibration la usa solo dopo averla provata uguale a remap su immagini di rumore.
/// </summary>
sealed unsafe class FastRemap
{
    public static bool Supported => Avx2.IsSupported;

    readonly int _w, _h;
    readonly int[] _idx;            // per ogni pixel di uscita: posizione di p00 nel fotogramma intero (0 se non e' "dentro")
    readonly ushort[] _fxy;         // fy * 32 + fx
    readonly int[] _zeroRuns;       // coppie (inizio, lunghezza) di pixel di uscita tutti fuori dalla sorgente: 0
    readonly int[] _edge;           // pixel di uscita a cavallo del bordo: (indice, sx, sy) da fare uno per uno
    readonly int _rowOffset, _step;

    /// <summary>
    /// map1, map2: le mappe CV_32FC1 di initUndistortRectifyMap. La sorgente e' la camera alta h righe che comincia
    /// alla riga rowOffset del fotogramma intero (largo w, alto totalRows).
    /// </summary>
    public FastRemap(Mat map1, Mat map2, int w, int h, int totalRows, int rowOffset)
    {
        _w = w;
        _h = h;
        _step = w;
        _rowOffset = rowOffset;
        using var m1 = new Mat();
        using var m2 = new Mat();
        Cv2.ConvertMaps(map1, map2, m1, m2, MatType.CV_16SC2, false);
        if (m1.Type() != MatType.CV_16SC2 || m2.Type() != MatType.CV_16UC1 || m1.Rows != h || m1.Cols != w)
            throw new InvalidOperationException("mappe inattese");
        _idx = new int[w * h];
        _fxy = new ushort[w * h];
        var zero = new List<int>();
        var edge = new List<int>();
        int runStart = -1;
        long last = (long)totalRows * w;                       // fine del fotogramma intero
        for (int y = 0; y < h; y++)
        {
            short* p1 = (short*)m1.Ptr(y);
            ushort* p2 = (ushort*)m2.Ptr(y);
            for (int x = 0; x < w; x++)
            {
                int o = y * w + x, sx = p1[2 * x], sy = p1[2 * x + 1];
                _fxy[o] = (ushort)(p2[x] & 1023);
                long pos = (long)(rowOffset + sy) * w + sx;
                bool inside = sx >= 0 && sx + 1 < w && sy >= 0 && sy + 1 < h
                    && pos + w + 2 <= last;                    // le letture a 2 byte restano dentro il fotogramma
                bool outside = sx >= w || sx + 1 < 0 || sy >= h || sy + 1 < 0;
                if (outside)
                {
                    if (runStart < 0)
                        runStart = o;
                }
                else if (runStart >= 0)
                {
                    zero.Add(runStart);
                    zero.Add(o - runStart);
                    runStart = -1;
                }
                if (inside)
                    _idx[o] = (int)pos;
                else if (!outside)
                {
                    edge.Add(o);
                    edge.Add(sx);
                    edge.Add(sy);
                }
            }
        }
        if (runStart >= 0)
        {
            zero.Add(runStart);
            zero.Add(w * h - runStart);
        }
        _zeroRuns = [.. zero];
        _edge = [.. edge];
    }

    /// <summary>Rettifica la camera dal fotogramma intero (8 bit, continuo, largo w) in dst (h x w, 8 bit, continuo).</summary>
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
    public void Apply(Mat stacked, int rowOffset, Mat dst)
    {
        if (rowOffset != _rowOffset || !dst.IsContinuous())
            throw new ArgumentException("immagine inattesa");
        byte* src = stacked.DataPointer, d = dst.DataPointer;
        int n = _w * _h, step = _step;
        fixed (int* idx = _idx)
        fixed (ushort* fxy = _fxy)
        {
            int o = 0;
            // I quattro vicini di ogni pixel si leggono uno per uno (p00 p01 dalla riga sopra, p10 p11 da quella sotto,
            // messi in un intero da 4 byte); la media pesata si fa poi su 16 o 8 pixel insieme. La lettura "gather"
            // dei processori qui e' molto piu' lenta delle letture semplici (provato: 3 ms a immagine contro 0,5).
            if (Avx512BW.IsSupported)
            {
                var m5 = Vector512.Create(31);
                var c32 = Vector512.Create(32);
                var half = Vector512.Create(512);
                for (; o + 16 <= n; o += 16)
                {
                    int* ip = idx + o;
                    var quads = Vector512.Create(
                        Vector256.Create(Vector128.Create(Quad(src, ip[0], step), Quad(src, ip[1], step), Quad(src, ip[2], step), Quad(src, ip[3], step)),
                            Vector128.Create(Quad(src, ip[4], step), Quad(src, ip[5], step), Quad(src, ip[6], step), Quad(src, ip[7], step))),
                        Vector256.Create(Vector128.Create(Quad(src, ip[8], step), Quad(src, ip[9], step), Quad(src, ip[10], step), Quad(src, ip[11], step)),
                            Vector128.Create(Quad(src, ip[12], step), Quad(src, ip[13], step), Quad(src, ip[14], step), Quad(src, ip[15], step))));
                    var f = Avx512F.ConvertToVector512Int32(Vector256.Load(fxy + o));
                    var fx = f & m5;
                    var fy = Vector512.ShiftRightLogical(f, 5);
                    var wx1 = (c32 - fx) | Vector512.ShiftLeft(fx, 8);
                    var wx = (wx1 | Vector512.ShiftLeft(wx1, 16)).AsSByte();                // byte: 32-fx, fx, 32-fx, fx
                    var wy = ((c32 - fy) | Vector512.ShiftLeft(fy, 16)).AsInt16();         // word: 32-fy, fy
                    // word: (32-fx) p00 + fx p01, (32-fx) p10 + fx p11
                    var tb = Avx512BW.MultiplyAddAdjacent(quads.AsByte(), wx);
                    var v = Vector512.ShiftRightLogical(Avx512BW.MultiplyAddAdjacent(tb, wy) + half, 10);
                    Avx512F.ConvertToVector128Byte(v).Store(d + o);
                }
            }
            else
            {
                var m5 = Vector256.Create(31);
                var c32 = Vector256.Create(32);
                var half = Vector256.Create(512);
                var pick = Vector256.Create((byte)0, 4, 8, 12, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80,
                    0, 4, 8, 12, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80, 0x80);
                for (; o + 8 <= n; o += 8)
                {
                    int* ip = idx + o;
                    var quads = Vector256.Create(Vector128.Create(Quad(src, ip[0], step), Quad(src, ip[1], step), Quad(src, ip[2], step), Quad(src, ip[3], step)),
                        Vector128.Create(Quad(src, ip[4], step), Quad(src, ip[5], step), Quad(src, ip[6], step), Quad(src, ip[7], step)));
                    var f = Avx2.ConvertToVector256Int32(Vector128.Load(fxy + o));
                    var fx = f & m5;
                    var fy = Vector256.ShiftRightLogical(f, 5);
                    var wx1 = (c32 - fx) | Vector256.ShiftLeft(fx, 8);
                    var wx = (wx1 | Vector256.ShiftLeft(wx1, 16)).AsSByte();
                    var wy = ((c32 - fy) | Vector256.ShiftLeft(fy, 16)).AsInt16();
                    var tb = Avx2.MultiplyAddAdjacent(quads.AsByte(), wx);
                    var v = Vector256.ShiftRightLogical(Avx2.MultiplyAddAdjacent(tb, wy) + half, 10);
                    var packed = Avx2.Shuffle(v.AsByte(), pick);
                    *(uint*)(d + o) = packed.AsUInt32().GetElement(0);
                    *(uint*)(d + o + 4) = packed.AsUInt32().GetElement(4);
                }
            }
            for (; o < n; o++)
            {
                byte* p = src + idx[o];
                int fx = fxy[o] & 31, fy = fxy[o] >> 5;
                d[o] = (byte)(((32 - fy) * ((32 - fx) * p[0] + fx * p[1]) + fy * ((32 - fx) * p[step] + fx * p[step + 1]) + 512) >> 10);
            }
        }
        // tutti fuori: 0
        var zr = _zeroRuns;
        for (int i = 0; i < zr.Length; i += 2)
            new Span<byte>(d + zr[i], zr[i + 1]).Clear();
        // a cavallo del bordo: i vicini fuori valgono 0
        var e = _edge;
        byte* cam = src + (long)_rowOffset * step;
        for (int i = 0; i < e.Length; i += 3)
        {
            int o2 = e[i], sx = e[i + 1], sy = e[i + 2];
            int fx = _fxy[o2] & 31, fy = _fxy[o2] >> 5;
            int p00 = At(cam, sx, sy), p01 = At(cam, sx + 1, sy), p10 = At(cam, sx, sy + 1), p11 = At(cam, sx + 1, sy + 1);
            d[o2] = (byte)(((32 - fy) * ((32 - fx) * p00 + fx * p01) + fy * ((32 - fx) * p10 + fx * p11) + 512) >> 10);
        }
    }

    /// <summary>I quattro vicini in un intero: byte p00, p01 (riga sopra), p10, p11 (riga sotto).</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    static uint Quad(byte* src, int pos, int step) => *(ushort*)(src + pos) | ((uint)*(ushort*)(src + pos + step) << 16);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    int At(byte* cam, int x, int y) => (uint)x < (uint)_w && (uint)y < (uint)_h ? cam[(long)y * _step + x] : 0;
}
