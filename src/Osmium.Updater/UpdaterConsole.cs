using System.Globalization;
using System.Text;
using Osmium.Update;

namespace Osmium.Updater;

internal sealed class UpdaterConsole : IProgress<UpdateProgress>
{
    internal const int Success = 0;
    internal const int Cancelled = 1;
    internal const int Failed = 2;

    private readonly Lock _sync = new();
    private readonly bool _quiet;
    private UpdateStage? _stage;
    private int _percent = -1;

    public UpdaterConsole(bool quiet)
    {
        _quiet = quiet;
        if (quiet) return;
        try { Console.OutputEncoding = new UTF8Encoding(false); }
        catch (IOException) { }
    }

    public void Write(string key)
    {
        if (!_quiet) Console.WriteLine(UpdaterStrings.Get(key));
    }

    public void Failure(Exception error)
    {
        UpdaterDiagnostics.Record(_stage?.ToString() ?? "Startup", error);
        if (_quiet) return;
        Console.Error.WriteLine(error is ServiceRestartException
            ? UpdaterStrings.Get("FastUpdate_ServiceRestartFailed")
            : UpdaterStrings.Format("FastUpdate_Failed", $"0x{error.HResult:X8}"));
    }

    public void Report(UpdateProgress value)
    {
        if (_quiet) return;
        lock (_sync)
        {
            int percent = value.Total > 0 ? (int)Math.Clamp(100d * value.Current / value.Total, 0, 100) : -1;
            if (_stage == value.Stage && (percent == _percent ||
                (percent >= 0 && percent < 100 && percent != 0 && percent < _percent + 5))) return;
            _stage = value.Stage;
            _percent = percent;
            string stage = UpdaterStrings.Get("FastUpdate_" + value.Stage);
            Console.WriteLine(percent < 0 ? stage : $"{stage} {(percent / 100d).ToString("P0", CultureInfo.CurrentCulture)}");
        }
    }

    public async Task<int> RunAsync(string? version, Func<CancellationToken, Task<int>> run)
    {
        if (!_quiet && version != null) Console.WriteLine(UpdaterStrings.Format("FastUpdate_Version", version));
        Write("FastUpdate_Starting");
        using var cancellation = new CancellationTokenSource();
        void Cancel(object? sender, ConsoleCancelEventArgs args)
        {
            args.Cancel = true;
            cancellation.Cancel();
        }

        if (!_quiet) Console.CancelKeyPress += Cancel;
        try
        {
            return await run(cancellation.Token);
        }
        catch (OperationCanceledException) when (cancellation.IsCancellationRequested)
        {
            return Cancelled;
        }
        catch (Exception error)
        {
            Failure(error);
            return Failed;
        }
        finally
        {
            if (!_quiet) Console.CancelKeyPress -= Cancel;
        }
    }
}
