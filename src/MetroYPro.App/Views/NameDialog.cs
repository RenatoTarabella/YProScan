using Avalonia;
using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Layout;
using Avalonia.Media;

namespace MetroYPro.App.Views;

/// <summary>Chiede il nome del progetto di scansione. Ritorna null se annullato.</summary>
public sealed class NameDialog : Window
{
    readonly TextBox _box;
    readonly TextBlock _hint;

    NameDialog(string title, string prompt, string suggested, Func<string, string?> validate)
    {
        Title = title;
        Width = 460;
        SizeToContent = SizeToContent.Height;
        CanResize = false;
        WindowStartupLocation = WindowStartupLocation.CenterOwner;
        Background = (IBrush?)Application.Current?.FindResource("WindowBackBrush") ?? Brushes.Black;

        _box = new TextBox { Text = suggested };
        _hint = new TextBlock { Foreground = Brushes.IndianRed, FontSize = 12, TextWrapping = TextWrapping.Wrap };
        var ok = new Button { Content = "Start", Classes = { "accent" }, IsDefault = true, MinWidth = 90 };
        var cancel = new Button { Content = "Cancel", IsCancel = true, MinWidth = 90 };
        ok.Click += (_, _) =>
        {
            var name = (_box.Text ?? "").Trim();
            if (validate(name) is { } err)
            {
                _hint.Text = err;
                return;
            }
            Close(name);
        };
        cancel.Click += (_, _) => Close(null);

        var host = new LayoutTransformControl
        {
            Child = new StackPanel
            {
                Margin = new Thickness(18),
                Spacing = 10,
                Children =
                {
                    new TextBlock { Text = prompt, TextWrapping = TextWrapping.Wrap },
                    _box,
                    _hint,
                    new StackPanel
                    {
                        Orientation = Orientation.Horizontal,
                        HorizontalAlignment = HorizontalAlignment.Right,
                        Spacing = 8,
                        Children = { cancel, ok },
                    },
                },
            },
        };
        Content = host;
        UiZoom.Attach(this, host);
        Opened += (_, _) =>
        {
            _box.Focus();
            _box.SelectAll();
        };
    }

    public static Task<string?> AskAsync(Window owner, string title, string prompt, string suggested, Func<string, string?> validate) =>
        new NameDialog(title, prompt, suggested, validate).ShowDialog<string?>(owner);
}
