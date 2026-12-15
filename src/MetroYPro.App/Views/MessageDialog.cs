using Avalonia;
using Avalonia.Controls;
using Avalonia.Layout;
using Avalonia.Media;

namespace MetroYPro.App.Views;

/// <summary>Finestra con un testo e uno o due pulsanti. Ritorna vero se si sceglie il primo (quello di conferma).</summary>
public sealed class MessageDialog : Window
{
    MessageDialog(string title, string text, string okText, string? cancelText)
    {
        Title = title;
        Width = 520;
        SizeToContent = SizeToContent.Height;
        CanResize = false;
        WindowStartupLocation = WindowStartupLocation.CenterOwner;
        Background = (IBrush?)Application.Current?.FindResource("WindowBackBrush") ?? Brushes.Black;

        var ok = new Button { Content = okText, Classes = { "accent" }, IsDefault = true, MinWidth = 100 };
        ok.Click += (_, _) => Close(true);
        var buttons = new StackPanel { Orientation = Orientation.Horizontal, HorizontalAlignment = HorizontalAlignment.Right, Spacing = 8 };
        if (cancelText is not null)
        {
            var cancel = new Button { Content = cancelText, IsCancel = true, MinWidth = 100 };
            cancel.Click += (_, _) => Close(false);
            buttons.Children.Add(cancel);
        }
        buttons.Children.Add(ok);

        var host = new LayoutTransformControl
        {
            Child = new StackPanel
            {
                Margin = new Thickness(18),
                Spacing = 14,
                Children =
                {
                    new TextBlock { Text = text, TextWrapping = TextWrapping.Wrap, LineHeight = 20 },
                    buttons,
                },
            },
        };
        Content = host;
        UiZoom.Attach(this, host);
    }

    MessageDialog(string title, string text, string[] choices)
    {
        Title = title;
        Width = 560;
        SizeToContent = SizeToContent.Height;
        CanResize = false;
        WindowStartupLocation = WindowStartupLocation.CenterOwner;
        Background = (IBrush?)Application.Current?.FindResource("WindowBackBrush") ?? Brushes.Black;
        var buttons = new StackPanel { Orientation = Orientation.Horizontal, HorizontalAlignment = HorizontalAlignment.Right, Spacing = 8 };
        // la prima scelta e' quella consigliata (a destra, tasto Invio); l'ultima vale anche per Esc
        for (int i = choices.Length - 1; i >= 0; i--)
        {
            int index = i;
            var b = new Button { Content = choices[i], MinWidth = 100, IsDefault = i == 0, IsCancel = i == choices.Length - 1 };
            if (i == 0)
                b.Classes.Add("accent");
            b.Click += (_, _) => Close(index);
            buttons.Children.Add(b);
        }
        var host = new LayoutTransformControl
        {
            Child = new StackPanel
            {
                Margin = new Thickness(18),
                Spacing = 14,
                Children =
                {
                    new TextBlock { Text = text, TextWrapping = TextWrapping.Wrap, LineHeight = 20 },
                    buttons,
                },
            },
        };
        Content = host;
        UiZoom.Attach(this, host);
    }

    /// <summary>Piu' scelte: ritorna l'indice del pulsante premuto (l'ultimo se si chiude la finestra).</summary>
    public static async Task<int> ChooseAsync(Window owner, string title, string text, params string[] choices)
    {
        var res = await new MessageDialog(title, text, choices).ShowDialog<int?>(owner);
        return res ?? choices.Length - 1;
    }

    public static Task<bool> AskAsync(Window owner, string title, string text, string okText, string? cancelText = "Cancel") =>
        new MessageDialog(title, text, okText, cancelText).ShowDialog<bool>(owner);
}
