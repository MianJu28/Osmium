using System.ComponentModel;
using System.Diagnostics;
using System.Globalization;
using System.IO.Pipes;
using System.Runtime.InteropServices;
using Osmium.Update;
using static Osmium.Updater.UpdaterConsole;

namespace Osmium.Updater;

internal static class Program
{
    private static readonly string Root = Path.TrimEndingDirectorySeparator(Path.GetFullPath(Path.Combine(AppContext.BaseDirectory, "..")));
    private static readonly string State = ReleaseIndex.StateDirectory(Root);
    private static readonly string Architecture = RuntimeInformation.ProcessArchitecture == System.Runtime.InteropServices.Architecture.Arm64 ? "arm64" : "x64";

    private static async Task<int> Main(string[] args)
    {
        bool quiet = args is [.., "--quiet"];
        if (quiet) args = args[..^1];
        var output = new UpdaterConsole(quiet);
        try
        {
            if (args is ["--help"] or ["-h"])
            {
                output.Write("FastUpdate_Help");
                return Success;
            }

            ReleaseIndex.RequirePlainPath(Root);
            if (args is ["--commit", var state, var hash]) return await CommitAsync(state, hash, output);
            if (args is ["--recover"])
            {
                if (!UpdateTransaction.IsProtectedInstall(Root) || !UpdateTransaction.IsElevated) return Failed;
                return await output.RunAsync(null, token => RecoverAsync(output, token));
            }

            bool startup = args is [.., "--startup"];
            if (startup) args = args[..^1];
            if (args is [] or ["--launch"]) return await LaunchAsync(startup, output);
            if (args is [("--update" or "--apply" or "--launch"), var pid, var ticks, "--handoff", var pipe] &&
                int.TryParse(pid, NumberStyles.None, CultureInfo.InvariantCulture, out int parentId) &&
                parentId > 0 && parentId != Environment.ProcessId &&
                long.TryParse(ticks, NumberStyles.None, CultureInfo.InvariantCulture, out long started) &&
                Guid.TryParseExact(pipe, "N", out var handoff))
            {
                using var parent = Process.GetProcessById(parentId);
                if (parent.StartTime.ToUniversalTime().Ticks != started) return Failed;
                if (args[0] is "--update" or "--apply")
                {
                    var pending = await UpdateHandoff.ReadAsync(State, CancellationToken.None) ?? throw new InvalidDataException();
                    var release = ReleaseIndex.Verify(pending.Envelope, Architecture);
                    await AcceptHandoffAsync(parent, handoff);
                    return await UpdateAsync(pending.Envelope, release, startup, args[0] == "--apply", output);
                }

                await AcceptHandoffAsync(parent, handoff);
                return await LaunchAsync(startup, output);
            }
            output.Write("FastUpdate_Help");
            return Failed;
        }
        catch (Exception error)
        {
            output.Failure(error);
            return Failed;
        }
    }

    private static async Task AcceptHandoffAsync(Process parent, Guid handoff)
    {
        using (var deadline = new CancellationTokenSource(TimeSpan.FromSeconds(8)))
        using (var pipe = new NamedPipeClientStream(".", UpdateHandoff.PipeName(handoff), PipeDirection.InOut,
                   PipeOptions.Asynchronous | PipeOptions.CurrentUserOnly))
        {
            await pipe.ConnectAsync(deadline.Token);
            if (parent.HasExited) throw new InvalidOperationException();
            await pipe.WriteAsync(new byte[] { UpdateHandoff.Ready }, deadline.Token);
            byte[] status = new byte[1];
            await pipe.ReadExactlyAsync(status, deadline.Token);
            if (status[0] != UpdateHandoff.Accepted) throw new InvalidDataException();
            await pipe.WriteAsync(new byte[] { UpdateHandoff.Confirmed }, deadline.Token);
        }
        using var timeout = new CancellationTokenSource(TimeSpan.FromSeconds(20));
        await parent.WaitForExitAsync(timeout.Token);
    }

    private static async Task<int> LaunchAsync(bool startup, UpdaterConsole output)
    {
        if (WindowsUpdateLocation.IsInstalling(Root)) return Cancelled;
        if (WindowsUpdateLocation.RequiresRecovery(Root))
        {
            int result = await output.RunAsync(null, token => RecoverInstallAsync(output, token));
            if (result != Success) return result;
        }
        StartOsmium(startup);
        return Success;
    }

    private static Task<int> RecoverInstallAsync(UpdaterConsole output, CancellationToken token) =>
        UpdateTransaction.IsProtectedInstall(Root) && !UpdateTransaction.IsElevated
            ? ElevatedAsync("--recover")
            : RecoverAsync(output, token);

    private static async Task<int> UpdateAsync(UpdateEnvelope envelope, WindowsRelease release,
        bool startup, bool prepared, UpdaterConsole output)
    {
        string workspace = UpdateHandoff.PackageDirectory(State, release);
        int result = await output.RunAsync(release.Version, async token =>
        {
            ReleaseIndex.RequirePlainPath(UpdateHandoff.LockPath(State));
            using var gate = new FileStream(UpdateHandoff.LockPath(State), FileMode.OpenOrCreate, FileAccess.ReadWrite, FileShare.None);
            var current = await UpdateHandoff.ReadAsync(State, token);
            if (current?.Envelope != envelope) throw new InvalidDataException();
            if (WindowsUpdateLocation.RequiresRecovery(Root))
            {
                int recovered = await RecoverInstallAsync(output, token);
                if (recovered != Success) return recovered;
            }

            await InstalledService.WaitForIdleAsync(output, token);
            if (!prepared)
            {
                using var client = new HttpClient(new HttpClientHandler { AllowAutoRedirect = false }) { Timeout = Timeout.InfiniteTimeSpan };
                await new UpdateDownloadClient(client).PrepareAsync(release, Root, workspace, output, token);
            }

            token.ThrowIfCancellationRequested();
            if (UpdateTransaction.IsProtectedInstall(Root) && !UpdateTransaction.IsElevated)
            {
                output.Report(new(UpdateStage.Installing, 0, 0));
                int applied = await ElevatedAsync("--commit", State, release.Index.Sha256);
                if (applied != Success) return applied;
            }
            else await ApplyAsync(workspace, envelope, output, token);

            File.Delete(UpdateHandoff.PendingPath(State));
            CleanCompletedPackage(workspace);
            return Success;
        });

        if (!WindowsUpdateLocation.IsInstalling(Root) && !WindowsUpdateLocation.RequiresRecovery(Root))
            StartOsmium(startup, skipUpdate: result != Success, failed: result == Failed && prepared);
        return result;
    }

    private static async Task<int> CommitAsync(string state, string expectedIndex, UpdaterConsole output)
    {
        if (!UpdateTransaction.IsProtectedInstall(Root) || !UpdateTransaction.IsElevated) return Failed;
        ReleaseIndex.RequirePlainPath(state);
        var pending = await UpdateHandoff.ReadAsync(state, CancellationToken.None) ?? throw new InvalidDataException();
        var release = ReleaseIndex.Verify(pending.Envelope, Architecture);
        if (release.Index.Sha256 != expectedIndex) throw new InvalidDataException();
        string workspace = UpdateHandoff.PackageDirectory(state, release);
        return await output.RunAsync(release.Version, async token =>
        {
            await ApplyAsync(workspace, pending.Envelope, output, token);
            return Success;
        });
    }

    private static async Task<int> RecoverAsync(IProgress<UpdateProgress> progress, CancellationToken token)
    {
        using var transaction = OpenInstallLock();
        using var service = InstalledService.Open(Root);
        try
        {
            if (service != null && UpdateTransaction.HasJournal(Root)) await service.StopAsync(progress, token);
            await Task.Run(() => UpdateTransaction.Recover(Root), token);

            if (service == null && !WindowsUpdateLocation.OwnsSystemService(Root))
            {
                string marker = WindowsUpdateLocation.ServiceRestartPath(Root);
                ReleaseIndex.RequirePlainPath(marker);
                File.Delete(marker);
            }
            return Success;
        }
        finally { if (service != null) await service.RestoreAsync(); }
    }

    private static async Task ApplyAsync(string workspace, UpdateEnvelope envelope, IProgress<UpdateProgress> progress, CancellationToken token)
    {
        using var transaction = OpenInstallLock();
        using var service = InstalledService.Open(Root);
        try
        {
            if (service != null) await service.StopAsync(progress, token);
            await Task.Run(() => UpdateTransaction.InstallAsync(Root, workspace, envelope, Architecture, progress, token), token);
        }
        finally { if (service != null) await service.RestoreAsync(); }
    }

    private static FileStream OpenInstallLock()
    {
        string path = WindowsUpdateLocation.InstallLock(Root);
        ReleaseIndex.RequirePlainPath(path);
        return new FileStream(path, FileMode.OpenOrCreate, FileAccess.ReadWrite, FileShare.None);
    }

    private static void CleanCompletedPackage(string workspace)
    {
        if (!string.Equals(Path.GetDirectoryName(workspace), Path.Combine(State, "packages"), StringComparison.OrdinalIgnoreCase) ||
            !ReleaseIndex.IsHash(Path.GetFileName(workspace))) return;
        try
        {
            ReleaseIndex.RequirePlainPath(workspace);
            Directory.Delete(workspace, recursive: true);
        }
        catch (IOException) { }
        catch (UnauthorizedAccessException) { }
    }

    private static async Task<int> ElevatedAsync(params string[] args)
    {
        try
        {
            var info = new ProcessStartInfo(Environment.ProcessPath!)
            {
                UseShellExecute = true,
                Verb = "runas",
                WindowStyle = ProcessWindowStyle.Hidden,
                WorkingDirectory = AppContext.BaseDirectory
            };
            foreach (string arg in args) info.ArgumentList.Add(arg);
            info.ArgumentList.Add("--quiet");
            using var child = Process.Start(info) ?? throw new IOException();
            await child.WaitForExitAsync();
            return child.ExitCode;
        }
        catch (Win32Exception error) when (error.NativeErrorCode == 1223) { return Cancelled; }
    }

    private static void StartOsmium(bool startup, bool skipUpdate = false, bool failed = false)
    {
        string executable = ReleaseIndex.FilePath(Root, "Osmium.exe");
        var info = new ProcessStartInfo(executable) { WorkingDirectory = Root, UseShellExecute = false };
        if (startup) info.ArgumentList.Add("--startup");
        if (skipUpdate) info.ArgumentList.Add("--skip-update");
        if (failed) info.ArgumentList.Add("--update-failed");
        using var process = Process.Start(info) ?? throw new IOException();
    }
}
