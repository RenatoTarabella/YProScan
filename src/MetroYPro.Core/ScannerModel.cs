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

    /// <summary>Folder of the model's bundled laser planes under calib/ (the MetroY Pro's are at the top).</summary>
    public static string CalibFolder(this ScannerModel model) => model == ScannerModel.Pop4 ? "pop4" : "";
}
