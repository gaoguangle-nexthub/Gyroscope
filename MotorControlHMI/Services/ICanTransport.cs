using MotorControlHMI.Models;

namespace MotorControlHMI.Services;

internal interface ICanTransport : IAsyncDisposable
{
    string DisplayName { get; }
    bool IsConnected { get; }

    event EventHandler<CanFrame>? FrameReceived;
    event EventHandler<string>? LineReceived;
    event EventHandler<string>? Faulted;

    Task ConnectAsync(
        string portName,
        CanBitrateOption bitrate,
        CancellationToken cancellationToken);

    Task DisconnectAsync();

    Task SendFrameAsync(CanFrame frame, CancellationToken cancellationToken);
}
