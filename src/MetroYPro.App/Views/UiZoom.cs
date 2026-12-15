using Avalonia.Controls;
using Avalonia.Input;
using Avalonia.Interactivity;
using Avalonia.Media;
using MetroYPro.App.Services;

namespace MetroYPro.App.Views;

/// <summary>
/// Zoom dell'interfaccia: Ctrl+ / Ctrl- (anche tastierino), Ctrl 0 e Ctrl+rotella.
/// LayoutTransformControl rifa' il layout alla nuova scala: il testo resta nitido.
/// </summary>
public static class UiZoom
{
    const double Min = 0.8, Max = 3.0, Step = 0.1;

    public static double Scale { get; private set; } = AppSettings.DefaultUiScale;

    public static event Action? Changed;

    public static void Set(double value)
    {
        value = Math.Round(Math.Clamp(value, Min, Max), 2);
        if (value == Scale)
            return;
        Scale = value;
        Changed?.Invoke();
    }

    public static void Attach(Window window, LayoutTransformControl host)
    {
        void Apply() => host.LayoutTransform = new ScaleTransform(Scale, Scale);

        void OnKey(object? s, KeyEventArgs e)
        {
            if (!e.KeyModifiers.HasFlag(KeyModifiers.Control))
                return;
            switch (e.Key)
            {
                case Key.OemPlus or Key.Add:
                    Set(Scale + Step);
                    break;
                case Key.OemMinus or Key.Subtract:
                    Set(Scale - Step);
                    break;
                case Key.D0 or Key.NumPad0:
                    Set(AppSettings.DefaultUiScale);
                    break;
                default:
                    return;
            }
            e.Handled = true;
        }

        void OnWheel(object? s, PointerWheelEventArgs e)
        {
            if (!e.KeyModifiers.HasFlag(KeyModifiers.Control) || e.Delta.Y == 0)
                return;
            Set(Scale + (e.Delta.Y > 0 ? Step : -Step));
            e.Handled = true;
        }

        Apply();
        Changed += Apply;
        window.AddHandler(InputElement.KeyDownEvent, OnKey, RoutingStrategies.Tunnel);
        window.AddHandler(InputElement.PointerWheelChangedEvent, OnWheel, RoutingStrategies.Tunnel);
        window.Closed += (_, _) => Changed -= Apply;
    }
}
