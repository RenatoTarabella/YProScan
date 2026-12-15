using Avalonia;
using Avalonia.Controls.ApplicationLifetimes;
using Avalonia.Markup.Xaml;
using MetroYPro.App.Views;

namespace MetroYPro.App;

public partial class App : Application
{
    public override void Initialize() => AvaloniaXamlLoader.Load(this);

    public override void OnFrameworkInitializationCompleted()
    {
        if (ApplicationLifetime is IClassicDesktopStyleApplicationLifetime desktop)
        {
            var win = new MainWindow();
            desktop.MainWindow = win;
            // metroypro --replay <cartella fotogrammi> [--snapshot out.png]
            var a = desktop.Args ?? [];
            int r = Array.IndexOf(a, "--replay"), sn = Array.IndexOf(a, "--snapshot");
            if (r >= 0 && r + 1 < a.Length)
                win.Opened += async (_, _) => await win.AutoRunAsync(a[r + 1], sn >= 0 && sn + 1 < a.Length ? a[sn + 1] : null);
        }

        base.OnFrameworkInitializationCompleted();
    }
}
