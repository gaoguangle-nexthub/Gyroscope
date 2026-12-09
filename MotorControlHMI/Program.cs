using MotorControlHMI.Diagnostics;
using MotorControlHMI.Models;
using MotorControlHMI.Services;
using MotorControlHMI.UI;

namespace MotorControlHMI;

internal static class Program
{
    [STAThread]
    private static void Main(string[] args)
    {
        if (args.Any(
                argument => string.Equals(
                    argument,
                    "--self-test",
                    StringComparison.OrdinalIgnoreCase)))
        {
            var report = SelfTest.Run();
            var reportPath = Path.Combine(
                AppContext.BaseDirectory,
                "protocol-self-test.txt");
            File.WriteAllText(reportPath, report);
            Environment.ExitCode = report.StartsWith("PASS", StringComparison.Ordinal)
                ? 0
                : 1;
            return;
        }

        if (args.Any(
                argument => string.Equals(
                    argument,
                    "--probe",
                    StringComparison.OrdinalIgnoreCase)))
        {
            RunHardwareProbe(args);
            return;
        }

        if (args.Any(
                argument => string.Equals(
                    argument,
                    "--dual-motor-test",
                    StringComparison.OrdinalIgnoreCase)))
        {
            RunDualMotorExperiment(args);
            return;
        }

        if (args.Any(
                argument => string.Equals(
                    argument,
                    "--bus-inspect",
                    StringComparison.OrdinalIgnoreCase)))
        {
            RunDualMotorExperiment(args, inspectOnly: true);
            return;
        }

        if (args.Any(
                argument => string.Equals(
                    argument,
                    "--repair-ids",
                    StringComparison.OrdinalIgnoreCase)))
        {
            RunDualMotorExperiment(args, inspectOnly: true, rebindIds: true);
            return;
        }

        if (args.Any(
                argument => string.Equals(
                    argument,
                    "--one-turn-test",
                    StringComparison.OrdinalIgnoreCase)))
        {
            RunDualMotorExperiment(args, oneTurn: true);
            return;
        }

        if (args.Any(
                argument => string.Equals(
                    argument,
                    "--single-wheel-move",
                    StringComparison.OrdinalIgnoreCase)))
        {
            RunSingleWheelMove(args);
            return;
        }

        if (args.Any(
                argument => string.Equals(
                    argument,
                    "--map-wheels",
                    StringComparison.OrdinalIgnoreCase)))
        {
            RunWheelIdentityMapping(args);
            return;
        }

        if (args.Any(
                argument => string.Equals(
                    argument,
                    "--multi-motor",
                    StringComparison.OrdinalIgnoreCase)) ||
            args.Any(
                argument => string.Equals(
                    argument,
                    "--flybox",
                    StringComparison.OrdinalIgnoreCase)))
        {
            RunFlyBoxWorkbench();
            return;
        }

        ApplicationConfiguration.Initialize();
        var demo = args.Any(
            argument => string.Equals(
                argument,
                "--demo",
                StringComparison.OrdinalIgnoreCase));
        var singleMotorConsole = args.Any(
            argument => string.Equals(
                argument,
                "--single-motor",
                StringComparison.OrdinalIgnoreCase));
        if (demo || singleMotorConsole)
        {
            Application.Run(new MainForm(demo));
            return;
        }

        RunFlyBoxWorkbench();
    }

    private static void RunFlyBoxWorkbench()
    {
        ApplicationConfiguration.Initialize();
        try
        {
            Application.Run(new MultiMotorWorkbenchForm());
        }
        catch (Exception exception)
        {
            var reportPath = Path.Combine(
                AppContext.BaseDirectory,
                "flybox-startup-error.txt");
            File.WriteAllText(reportPath, exception.ToString());
            MessageBox.Show(
                exception.GetBaseException().Message,
                "飞箱调试台启动失败",
                MessageBoxButtons.OK,
                MessageBoxIcon.Error);
        }
    }

    private static void RunHardwareProbe(string[] args)
    {
        var portIndex = Array.FindIndex(
            args,
            argument => string.Equals(
                argument,
                "--port",
                StringComparison.OrdinalIgnoreCase));
        var port = portIndex >= 0 && portIndex + 1 < args.Length
            ? args[portIndex + 1]
            : "COM4";
        var allBitrates = args.Any(
            argument => string.Equals(
                argument,
                "--all-bitrates",
                StringComparison.OrdinalIgnoreCase));
        var reportPath = Path.Combine(
            AppContext.BaseDirectory,
            "hardware-probe-report.txt");
        var lines = new List<string>();
        void AddLine(string text)
        {
            lock (lines)
            {
                lines.Add($"{DateTimeOffset.Now:HH:mm:ss.fff}  {text}");
            }
        }

        var bitrates = allBitrates
            ? CanBitrateOption.All
            : [CanBitrateOption.All[0]];
        var found = false;
        try
        {
            foreach (var bitrate in bitrates)
            {
                var transport = new SlcanTransport();
                var controller = new MotorController(transport);
                controller.FrameReceived += (_, frame) =>
                    AddLine(
                        $"RX 0x{frame.Id:X3} [{frame.Data.Length}] {Convert.ToHexString(frame.Data)}");
                controller.DiagnosticReceived += (_, text) => AddLine(text);
                controller.StatusChanged += (_, text) => AddLine($"状态 {text}");
                controller.ErrorRaised += (_, text) => AddLine($"错误 {text}");

                try
                {
                    var scanEnd = allBitrates ? 63 : 255;
                    AddLine(
                        $"打开 {port}，{bitrate.Name}，先监听心跳；随后扫描设备 ID 0～{scanEnd}");
                    controller.ConnectAsync(
                            port,
                            bitrate,
                            MotorProfile.Default,
                            CancellationToken.None)
                        .GetAwaiter()
                        .GetResult();
                    var result = controller.InitializeMotorAsync(
                            new MotorInitializationOptions(
                                HeartbeatTimeoutMilliseconds: allBitrates ? 600 : 2500,
                                ProbeDelayMilliseconds: allBitrates ? 60 : 100,
                                ScanStartId: 0,
                                ScanEndId: scanEnd),
                            CancellationToken.None)
                        .GetAwaiter()
                        .GetResult();
                    AddLine(
                        $"结果 {bitrate.Name}: Heartbeat={result.HeartbeatSeen}, " +
                        $"DeviceId={result.DeviceId?.ToString() ?? "none"}, " +
                        $"PositionResponse={result.PositionResponded}");
                    AddLine(result.Message);
                    if (result.DeviceId is not null)
                    {
                        found = true;
                        break;
                    }
                }
                catch (Exception exception)
                {
                    AddLine($"{bitrate.Name} 探测异常 {exception.Message}");
                }
                finally
                {
                    try
                    {
                        controller.DisposeAsync().AsTask().GetAwaiter().GetResult();
                    }
                    catch
                    {
                    }
                }
            }

            Environment.ExitCode = found ? 0 : 2;
        }
        catch (Exception exception)
        {
            AddLine($"探测异常 {exception}");
            Environment.ExitCode = 1;
        }
        finally
        {
            File.WriteAllLines(reportPath, lines);
        }
    }

    private static void RunDualMotorExperiment(
        string[] args,
        bool inspectOnly = false,
        bool rebindIds = false,
        bool oneTurn = false)
    {
        var portIndex = Array.FindIndex(
            args,
            argument => string.Equals(
                argument,
                "--port",
                StringComparison.OrdinalIgnoreCase));
        var port = portIndex >= 0 && portIndex + 1 < args.Length
            ? args[portIndex + 1]
            : "COM4";
        var reportPath = Path.Combine(
            AppContext.BaseDirectory,
            inspectOnly
                ? "dual-motor-inspect.txt"
                : oneTurn
                    ? "dual-motor-one-turn.txt"
                    : "dual-motor-experiment.txt");

        try
        {
            var report = DualMotorExperiment.RunAsync(
                    port,
                    CancellationToken.None,
                    runMotion: !inspectOnly,
                    rebindIds: rebindIds,
                    oneTurn: oneTurn)
                .GetAwaiter()
                .GetResult();
            File.WriteAllText(reportPath, report);
            var passed = inspectOnly ||
                         report.Contains("结论：PASS", StringComparison.Ordinal);
            Environment.ExitCode = passed ? 0 : 2;
        }
        catch (Exception exception)
        {
            var failure =
                $"{DateTimeOffset.Now:HH:mm:ss.fff}  双电机实验异常：{exception}\r\n";
            File.WriteAllText(reportPath, failure);
            Console.Error.Write(failure);
            Environment.ExitCode = 1;
        }
    }

    private static void RunSingleWheelMove(string[] args)
    {
        string ReadOption(string name, string fallback)
        {
            var index = Array.FindIndex(
                args,
                argument => string.Equals(
                    argument,
                    name,
                    StringComparison.OrdinalIgnoreCase));
            return index >= 0 && index + 1 < args.Length
                ? args[index + 1]
                : fallback;
        }

        var port = ReadOption("--port", "COM4");
        var deviceId = int.Parse(
            ReadOption("--device-id", "1"),
            System.Globalization.CultureInfo.InvariantCulture);
        var distanceMeters = double.Parse(
            ReadOption("--distance-m", "0.3"),
            System.Globalization.CultureInfo.InvariantCulture);
        var wheelHundredthsMm = ushort.Parse(
            ReadOption("--wheel-hundredths-mm", "7500"),
            System.Globalization.CultureInfo.InvariantCulture);
        var speed = uint.Parse(
            ReadOption("--speed-tenths-mm-s", "500"),
            System.Globalization.CultureInfo.InvariantCulture);
        var acceleration = uint.Parse(
            ReadOption("--accel-tenths-mm-s2", "1000"),
            System.Globalization.CultureInfo.InvariantCulture);
        var reportPath = Path.Combine(
            AppContext.BaseDirectory,
            "single-wheel-move.txt");

        try
        {
            var report = SingleWheelMove.RunAsync(
                    port,
                    deviceId,
                    distanceMeters,
                    wheelHundredthsMm,
                    speed,
                    acceleration,
                    home: args.Any(argument => string.Equals(
                        argument,
                        "--home",
                        StringComparison.OrdinalIgnoreCase)),
                    CancellationToken.None)
                .GetAwaiter()
                .GetResult();
            File.WriteAllText(reportPath, report);
            Environment.ExitCode = report.Contains(
                "结论：PASS",
                StringComparison.Ordinal)
                ? 0
                : 2;
        }
        catch (Exception exception)
        {
            var failure =
                $"{DateTimeOffset.Now:HH:mm:ss.fff}  单轮测试异常：{exception}\r\n";
            File.WriteAllText(reportPath, failure);
            Console.Error.Write(failure);
            Environment.ExitCode = 1;
        }
    }

    private static void RunWheelIdentityMapping(string[] args)
    {
        string ReadOption(string name)
        {
            var index = Array.FindIndex(
                args,
                argument => string.Equals(
                    argument,
                    name,
                    StringComparison.OrdinalIgnoreCase));
            return index >= 0 && index + 1 < args.Length
                ? args[index + 1]
                : throw new ArgumentException($"缺少参数 {name}");
        }

        var portIndex = Array.FindIndex(
            args,
            argument => string.Equals(
                argument,
                "--port",
                StringComparison.OrdinalIgnoreCase));
        var port = portIndex >= 0 && portIndex + 1 < args.Length
            ? args[portIndex + 1]
            : "COM4";
        var leftSerialNumber = Convert.FromHexString(ReadOption("--left-sn"));
        var rightSerialNumber = Convert.FromHexString(ReadOption("--right-sn"));
        var reportPath = Path.Combine(
            AppContext.BaseDirectory,
            "wheel-identity-mapping.txt");

        try
        {
            var report = WheelIdentityMapping.RemapAsync(
                    port,
                    leftSerialNumber,
                    rightSerialNumber,
                    CancellationToken.None)
                .GetAwaiter()
                .GetResult();
            File.WriteAllText(reportPath, report);
            Environment.ExitCode = report.Contains(
                "结论：PASS",
                StringComparison.Ordinal)
                ? 0
                : 2;
        }
        catch (Exception exception)
        {
            var failure =
                $"{DateTimeOffset.Now:HH:mm:ss.fff}  左右轮映射异常：{exception}\r\n";
            File.WriteAllText(reportPath, failure);
            Console.Error.Write(failure);
            Environment.ExitCode = 1;
        }
    }
}
