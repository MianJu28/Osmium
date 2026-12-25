using System.Text.Json;

namespace Osmium.Update;

public sealed record PendingUpdate(string Origin, UpdateEnvelope Envelope);

public static class UpdateHandoff
{
    public const byte Ready = 1;
    public const byte Accepted = 2;
    public const byte Confirmed = 3;
    public static string PipeName(Guid id) => $"Osmium.Updater.{id:N}";

    public static string PendingPath(string state) => Path.Combine(state, "pending.json");
    public static string LockPath(string state) => Path.Combine(state, "apply.lock");
    public static string PackageDirectory(string state, WindowsRelease release) => Path.Combine(state, "packages", release.Index.Sha256);

    public static async Task<PendingUpdate?> ReadAsync(string state, CancellationToken token)
    {
        string file = PendingPath(state);
        ReleaseIndex.RequirePlainPath(file);
        if (!File.Exists(file)) return null;
        await using var input = new FileStream(file, FileMode.Open, FileAccess.Read, FileShare.Read, 4096, FileOptions.Asynchronous);
        if (input.Length > ReleaseIndex.EnvelopeLimit) throw new InvalidDataException();
        byte[] bytes = new byte[checked((int)input.Length)];
        await input.ReadExactlyAsync(bytes, token).ConfigureAwait(false);
        return JsonSerializer.Deserialize<PendingUpdate>(bytes, ReleaseIndex.Json) ?? throw new InvalidDataException();
    }

    public static async Task SaveAsync(string state, PendingUpdate update, CancellationToken token)
    {
        ReleaseIndex.RequirePlainPath(state);
        Directory.CreateDirectory(state);
        byte[] bytes = JsonSerializer.SerializeToUtf8Bytes(update, ReleaseIndex.Json);
        await ReleaseIndex.WriteAtomicAsync(PendingPath(state), bytes, token).ConfigureAwait(false);
    }
}
