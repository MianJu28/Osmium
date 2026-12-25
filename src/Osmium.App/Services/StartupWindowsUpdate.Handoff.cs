using System.ComponentModel;
using System.Diagnostics;
using System.Globalization;
using System.IO.Pipes;
using System.Reflection.PortableExecutable;
using Osmium.Core.Network;
using Osmium.Update;

namespace Osmium.App.Services;

internal static partial class StartupWindowsUpdate
{
    private static bool HasConsoleUpdater()
    {
        if (!File.Exists(Updater)) return false;
        ReleaseIndex.RequirePlainPath(Updater);
        using var reader = new PEReader(File.OpenRead(Updater));
        return reader.PEHeaders.PEHeader?.Subsystem == Subsystem.WindowsCui;
    }

    private static async Task<RemoteUpdateStatus> StartUpdaterAsync(string action, bool atStartup,
        CancellationToken token, Func<RemoteUpdateStatus?>? getBlockedStatus = null)
    {
        if (!HasConsoleUpdater()) throw new NotSupportedException();
        token.ThrowIfCancellationRequested();
        Guid id = Guid.NewGuid();
        using var pipe = new NamedPipeServerStream(UpdateHandoff.PipeName(id), PipeDirection.InOut, 1,
            PipeTransmissionMode.Byte, PipeOptions.Asynchronous | PipeOptions.CurrentUserOnly);
        using var current = Process.GetCurrentProcess();
        var info = new ProcessStartInfo(Updater)
        {
            UseShellExecute = false,
            WorkingDirectory = Path.GetDirectoryName(Updater)!,
            CreateNoWindow = true,
            ArgumentList =
            {
                action,
                current.Id.ToString(CultureInfo.InvariantCulture),
                current.StartTime.ToUniversalTime().Ticks.ToString(CultureInfo.InvariantCulture),
                "--handoff",
                id.ToString("N")
            }
        };
        if (atStartup) info.ArgumentList.Add("--startup");
        info.ArgumentList.Add("--quiet");

        using var child = Process.Start(info) ?? throw new IOException();
        bool accepted = false;
        using var deadline = CancellationTokenSource.CreateLinkedTokenSource(token);
        deadline.CancelAfter(TimeSpan.FromSeconds(8));
        try
        {
            child.Exited += OnChildExited;
            child.EnableRaisingEvents = true;
            if (child.HasExited) throw new IOException("Updater exited before initialization.", child.ExitCode);
            await ReadReadyAsync(pipe, deadline.Token).ConfigureAwait(getBlockedStatus != null);
            deadline.Token.ThrowIfCancellationRequested();
            if (getBlockedStatus?.Invoke() is { } blocked) return blocked;
            if (child.HasExited) throw new IOException("Updater exited before handoff.", child.ExitCode);
            await pipe.WriteAsync(new byte[] { UpdateHandoff.Accepted }, deadline.Token).ConfigureAwait(false);
            byte[] confirmation = new byte[1];
            await pipe.ReadExactlyAsync(confirmation, deadline.Token).ConfigureAwait(false);
            if (confirmation[0] != UpdateHandoff.Confirmed) throw new InvalidDataException();
            accepted = true;
            return RemoteUpdateStatus.Started;
        }
        finally
        {
            child.Exited -= OnChildExited;
            if (!accepted)
            {
                try { if (!child.HasExited) child.Kill(); }
                catch (InvalidOperationException) { }
                catch (Win32Exception) { }
            }
        }

        void OnChildExited(object? sender, EventArgs args)
        {
            try { deadline.Cancel(); }
            catch (ObjectDisposedException) { }
        }
    }

    private static async Task ReadReadyAsync(NamedPipeServerStream pipe, CancellationToken token)
    {
        await pipe.WaitForConnectionAsync(token).ConfigureAwait(false);
        byte[] status = new byte[1];
        await pipe.ReadExactlyAsync(status, token).ConfigureAwait(false);
        if (status[0] != UpdateHandoff.Ready) throw new InvalidDataException();
    }
}
