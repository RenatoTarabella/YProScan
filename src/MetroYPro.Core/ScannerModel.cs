using System.Text.RegularExpressions;

namespace MetroYPro.Core;

/// <summary>
/// Scanner models that speak the same Wi-Fi protocol (lighttpd on 192.168.179.1, zx_cmd.cgi / zx_media.cgi).
/// They differ in camera size, stream settings and register values: see docs/pop4/wifi-streams.md for the POP 4.
/// </summary>
public enum ScannerModel { MetroYPro, Pop4 }

public static class ScannerModels
{
    /// <summary>
    /// The model from the size of its stereo cameras, as written in its camparam.yaml:
    /// 1600x1200 on the MetroY Pro, 1280x1024 on the POP 4.
    /// </summary>
    public static ScannerModel FromImageSize(int width, int height) =>
        width == 1280 && height == 1024 ? ScannerModel.Pop4 : ScannerModel.MetroYPro;

    /// <summary>The model from a downloaded camparam.yaml (width and height keys); MetroY Pro if they cannot be read.</summary>
    public static ScannerModel FromCalibrationFile(string yamlPath)
    {
        string text = File.ReadAllText(yamlPath);
        int Read(string key)
        {
            var m = Regex.Match(text, $@"^{key}:\s*""?(\d+)""?", RegexOptions.Multiline);
            return m.Success ? int.Parse(m.Groups[1].Value) : 0;
        }
        return FromImageSize(Read("width"), Read("height"));
    }

    public static string Name(this ScannerModel model) => model switch
    {
        ScannerModel.Pop4 => "Revopoint POP 4",
        _ => "Revopoint MetroY Pro",
    };

    /// <summary>
    /// Scan modes the app can run on the model. POP 4: no parallel lines exist; its full-field mode sends fringe
    /// images without depth from the scanner (not the MetroY Pro's Full Field), not supported yet.
    /// </summary>
    public static bool Supports(this ScannerModel model, ScannerClient.ScanMode mode) => model switch
    {
        ScannerModel.Pop4 => mode is ScannerClient.ScanMode.Cross or ScannerClient.ScanMode.Single,
        _ => true,
    };

    /// <summary>Why a scan mode cannot be used on the model (null if it can): missing on the scanner, or not supported yet.</summary>
    public static string? UnsupportedReason(this ScannerModel model, ScannerClient.ScanMode mode) => (model, mode) switch
    {
        _ when model.Supports(mode) => null,
        (ScannerModel.Pop4, ScannerClient.ScanMode.Parallel) => "The POP 4 has no Parallel Lines mode.",
        (ScannerModel.Pop4, ScannerClient.ScanMode.FullField) =>
            "Full Field is not supported on the POP 4 yet: its full-field and VCSEL modes send camera images without " +
            "depth, which this app cannot turn into 3D yet.",
        _ => $"{mode} is not supported on the {model.Name()} yet.",
    };

    /// <summary>
    /// Whether the app's bundled laser planes are also used for 3D when the connected scanner has not been calibrated
    /// in the app yet. Only for the MetroY Pro: for the POP 4 they are only the starting point of the in-app
    /// calibration, and every POP 4 is calibrated before it makes 3D.
    /// </summary>
    public static bool HasBundledPlanes(this ScannerModel model) => model == ScannerModel.MetroYPro;

    /// <summary>
    /// Whether Shape tracking can be used on the model (in the modes that allow it). Not on the POP 4 yet: in Cross its
    /// line direction flips every frame, and Shape tracking needs consecutive frames whose lines cross. Live, the PC
    /// drops about half the frames, so neighbours often share a direction: on a recorded scan (2026-12-15) it tracked
    /// 7 of 758 frames live, and offline 793 of 1648 with every frame but 2 of 824 with every second one.
    /// </summary>
    public static bool ShapeTrackingWorks(this ScannerModel model) => model != ScannerModel.Pop4;

    /// <summary>Folder of the model's bundled laser planes under calib/ (the MetroY Pro's are at the top).</summary>
    public static string CalibFolder(this ScannerModel model) => model == ScannerModel.Pop4 ? "pop4" : "";

    /// <summary>
    /// Scanning distances of the model. MetroY Pro: the app's own. POP 4: Revo Scan's range, 170-370 mm, with its
    /// bands: too near below 230, excellent 230-280, good 280-320, far 320-350, too far above 350.
    /// </summary>
    public static ScanDistances Distances(this ScannerModel model) => model == ScannerModel.Pop4
        ? new(170, 370, 230, 230, 320, 350, [170, 210, 250, 290, 330, 370])
        : new(150, 450, 200, 250, 350, 400, [180, 240, 300, 360, 420, 500]);

    /// <summary>Names of the object types General, Dark and Shiny in the model's own app (Revo Scan for the POP 4).</summary>
    public static string[] ObjectTypeNames(this ScannerModel model) => model == ScannerModel.Pop4
        ? ["Normal", "Dark/Black", "Metallic/Shiny"]
        : ["General", "Dark", "Shiny"];

    /// <summary>
    /// The register behind the app's brightness slider in the laser modes. MetroY Pro: camera exposure (0x911).
    /// POP 4: camera gain (0x903, 16 = x1, 0x10-0xA0). Its lights are pulsed inside the exposure, so 0x911 500 to 3000
    /// only moves the image from 21 to 24 (and slows the frames), while gain x1 to x10 moves it from 21 to 70
    /// (docs/pop4/POP4_USB_PROTOCOL.md, section 8).
    /// </summary>
    public static BrightnessControl Brightness(this ScannerModel model) => model == ScannerModel.Pop4
        ? new("Gain", 16, 160, 4, v => $"x{v / 16.0:0.##}")
        : new("Exposure", 100, 3000, 50, v => v.ToString());
}

/// <summary>
/// Scanning distances (mm) of a model's line modes: the ends of the app's distance gauge, its zones (red below
/// TooClose, yellow to CloseOk, green to FarOk, yellow to TooFar, red above) and the distance bands the laser
/// calibration asks for (CalibrationEdges, one band between each pair).
/// </summary>
public sealed record ScanDistances(double Min, double Max, double TooClose, double CloseOk, double FarOk, double TooFar,
    double[] CalibrationEdges);

/// <summary>Label, range, slider step and display text of a model's brightness control (raw register values).</summary>
public sealed record BrightnessControl(string Label, int Min, int Max, int Step, Func<int, string> Format);
