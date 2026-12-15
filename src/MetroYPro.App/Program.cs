using Avalonia;

namespace MetroYPro.App;

internal static class Program
{
    [STAThread]
    public static void Main(string[] args)
    {
        OpenCvSharp.Cv2.SetNumThreads(4);   // non occupare tutti i core
        BuildAvaloniaApp().StartWithClassicDesktopLifetime(args);
    }

    public static AppBuilder BuildAvaloniaApp() =>
        AppBuilder.Configure<App>()
            .UsePlatformDetect()
            .WithInterFont()
            .LogToTrace();
}
