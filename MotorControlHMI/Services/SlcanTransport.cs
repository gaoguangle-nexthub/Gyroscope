using System.IO.Ports;
using System.Text;
using MotorControlHMI.Models;
using MotorControlHMI.Protocol;

namespace MotorControlHMI.Services;

internal sealed class SlcanTransport : ICanTransport
{
    private readonly object stateGate = new();
    private readonly SemaphoreSlim writeGate = new(1, 1);
    private SerialPort? serialPort;
    private CancellationTokenSource? readCancellation;
    private Task? readTask;
    private volatile bool isConnected;

    public string DisplayName => "CANable2 / SLCAN";
    public bool IsConnected => isConnected;

    public event EventHandler<CanFrame>? FrameReceived;
    public event EventHandler<string>? LineReceived;
    public event EventHandler<string>? Faulted;

    public async Task ConnectAsync(
        string portName,
        CanBitrateOption bitrate,
        CancellationToken cancellationToken)
    {
        ArgumentException.ThrowIfNullOrWhiteSpace(portName);
        await DisconnectAsync().ConfigureAwait(false);

        var port = new SerialPort(portName, 115200, Parity.None, 8, StopBits.One)
        {
            Handshake = Handshake.None,
            DtrEnable = false,
            RtsEnable = false,
            ReadTimeout = 500,
            WriteTimeout = 500,
            Encoding = Encoding.ASCII
        };

        try
        {
            cancellationToken.ThrowIfCancellationRequested();
            port.Open();
            port.DiscardInBuffer();
            port.DiscardOutBuffer();

            // Configure the adapter before opening the CAN channel.
            port.Write("C\r");
            await Task.Delay(80, cancellationToken).ConfigureAwait(false);
            port.Write($"{bitrate.SlcanCode}\r");
            await Task.Delay(80, cancellationToken).ConfigureAwait(false);
            port.Write("M0\r");
            await Task.Delay(80, cancellationToken).ConfigureAwait(false);
            port.Write("O\r");
            await Task.Delay(180, cancellationToken).ConfigureAwait(false);
        }
        catch
        {
            try
            {
                if (port.IsOpen)
                {
                    port.Write("C\r");
                }
            }
            catch
            {
            }

            port.Dispose();
            throw;
        }

        lock (stateGate)
        {
            serialPort = port;
            readCancellation = new CancellationTokenSource();
            isConnected = true;
            readTask = Task.Run(
                () => ReadLoopAsync(port, readCancellation.Token),
                CancellationToken.None);
        }

        LineReceived?.Invoke(
            this,
            $"已打开 {portName}，{bitrate.Name}，CAN 通道已置为正常模式");
    }

    public async Task DisconnectAsync()
    {
        SerialPort? port;
        CancellationTokenSource? cancellation;
        Task? reading;

        lock (stateGate)
        {
            port = serialPort;
            cancellation = readCancellation;
            reading = readTask;
            serialPort = null;
            readCancellation = null;
            readTask = null;
            isConnected = false;
        }

        cancellation?.Cancel();

        if (port is not null)
        {
            try
            {
                if (port.IsOpen)
                {
                    await writeGate.WaitAsync().ConfigureAwait(false);
                    try
                    {
                        port.Write("C\r");
                    }
                    finally
                    {
                        writeGate.Release();
                    }
                }
            }
            catch
            {
                // A physically removed adapter may already be unavailable.
            }

            try
            {
                port.Close();
            }
            catch
            {
            }

            port.Dispose();
        }

        if (reading is not null)
        {
            try
            {
                await reading.ConfigureAwait(false);
            }
            catch
            {
            }
        }

        cancellation?.Dispose();
    }

    public async Task SendFrameAsync(CanFrame frame, CancellationToken cancellationToken)
    {
        cancellationToken.ThrowIfCancellationRequested();

        SerialPort port;
        lock (stateGate)
        {
            if (!isConnected || serialPort is null)
            {
                throw new InvalidOperationException("CANable2 尚未连接。");
            }

            port = serialPort;
        }

        var text = MotorProtocol.FormatSlcanFrame(frame);
        await writeGate.WaitAsync(cancellationToken).ConfigureAwait(false);
        try
        {
            port.Write(text);
        }
        catch (Exception exception)
        {
            isConnected = false;
            Faulted?.Invoke(this, $"CAN 发送失败：{exception.Message}");
            throw;
        }
        finally
        {
            writeGate.Release();
        }

        LineReceived?.Invoke(this, $"TX  {formatForLog(frame)}");
    }

    public async ValueTask DisposeAsync()
    {
        await DisconnectAsync().ConfigureAwait(false);
        writeGate.Dispose();
    }

    private async Task ReadLoopAsync(SerialPort port, CancellationToken cancellationToken)
    {
        var buffer = new byte[2048];
        var line = new StringBuilder(128);

        try
        {
            while (!cancellationToken.IsCancellationRequested)
            {
                var bytesRead = await port.BaseStream
                    .ReadAsync(buffer.AsMemory(), cancellationToken)
                    .ConfigureAwait(false);
                if (bytesRead == 0)
                {
                    continue;
                }

                for (var index = 0; index < bytesRead; index++)
                {
                    var value = (char)buffer[index];
                    if (value == '\r' || value == '\n')
                    {
                        ProcessLine(line.ToString());
                        line.Clear();
                    }
                    else if (value >= ' ' && value <= '~' && line.Length < 512)
                    {
                        line.Append(value);
                    }
                }
            }
        }
        catch (OperationCanceledException) when (cancellationToken.IsCancellationRequested)
        {
        }
        catch (Exception exception)
        {
            if (!cancellationToken.IsCancellationRequested)
            {
                isConnected = false;
                Faulted?.Invoke(this, $"CANable2 连接中断：{exception.Message}");
            }
        }
    }

    private void ProcessLine(string text)
    {
        var trimmed = text.Trim('\0', ' ', '\r', '\n');
        if (trimmed.Length == 0)
        {
            return;
        }

        if (trimmed is "F" or "\a")
        {
            LineReceived?.Invoke(this, "CAN 适配器报告总线错误");
            return;
        }

        if (!MotorProtocol.TryParseSlcanFrame(
                trimmed,
                DateTimeOffset.Now,
                out var frame))
        {
            LineReceived?.Invoke(this, $"适配器响应：{trimmed}");
            return;
        }

        LineReceived?.Invoke(this, $"RX  {formatForLog(frame)}");
        FrameReceived?.Invoke(this, frame);
    }

    private static string formatForLog(CanFrame frame)
    {
        var id = frame.IsExtended ? $"{frame.Id:X8}" : $"{frame.Id:X3}";
        return $"0x{id} [{frame.Data.Length}] {Convert.ToHexString(frame.Data)}";
    }
}
