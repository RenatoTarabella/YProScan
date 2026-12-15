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
    }

    /// <summary>Divide il fotogramma 1600x2400 in sinistra (sopra) e destra (sotto) e le rettifica.</summary>
    public (Mat Left, Mat Right) Rectify(Mat stacked)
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

    public void Dispose()
    {
        foreach (var m in new[] { K1, D1, K2, D2, R, T, FileP1, FileP2, FileQ, R1, R2, P1, P2, Q, _map1L, _map2L, _map1R, _map2R })
            m.Dispose();
    }
}
