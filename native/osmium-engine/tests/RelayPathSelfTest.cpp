#include "RelayPathPolicy.h"

#include <cassert>
#include <optional>

namespace
{
    bool RunProbe(uint16_t droppedPerWindow, bool peerReady, bool paced = false)
    {
        using namespace osmium;
        uint64_t now = 1;
        std::optional<proto::P2pPathProbePayload> onWire;
        const relaypath::ProbeResult expected(paced);
        const bool verified = relaypath::VerifyProbe(
            [&] { return now; },
            [&](const proto::P2pPathProbePayload& outgoing)
            {
                if (outgoing.sample < expected.windowSize * expected.windows &&
                    outgoing.sample % expected.windowSize < droppedPerWindow) return;
                onWire = outgoing;
                onWire->hdr.type = static_cast<uint8_t>(proto::AppPacketType::P2pPathProbe);
                onWire->ready = peerReady && outgoing.ready;
            },
            [&](std::vector<uint8_t>& incoming)
            {
                now += 4;
                if (!onWire) return 0;
                incoming.resize(sizeof(*onWire));
                std::memcpy(incoming.data(), &*onWire, incoming.size());
                onWire.reset();
                return static_cast<int>(incoming.size());
            },
            [] { return false; }, paced);
        if (paced && verified) assert(now >= 3000);
        return verified;
    }

    enum class Reply { Echo, Stale, Lost, Commit, WrongToken, Legacy, NoResponse, Relay };

    bool RunStandby(Reply reply, uint64_t& now, osmium::relaypath::StandbyPolicy& policy)
    {
        using namespace osmium;
        const uint8_t token[16]{1};
        proto::P2pStandbyPayload peer{};
        bool sent = false;
        uint8_t serial = 0;
        return relaypath::HoldDirectStandby(
            [&] { return now; },
            [&](const proto::P2pStandbyPayload& outgoing)
            {
                if (reply == Reply::Legacy) assert(!outgoing.ready);
                peer = outgoing;
                peer.hdr.type = static_cast<uint8_t>(proto::AppPacketType::P2pPathProbe);
                if (reply == Reply::Legacy) peer.hdr.flags = 0;
                const auto ack = static_cast<uint8_t>(outgoing.hdr.reserved);
                const auto echo = reply == Reply::Stale && ack > 1 ? 1 : ack;
                peer.hdr.reserved = static_cast<uint16_t>((echo << 8) | ++serial);
                sent = true;
            },
            [&](std::vector<uint8_t>& bytes, bool switching)
            {
                now += 40;
                if (reply == Reply::NoResponse) return 0;
                if (switching && (reply == Reply::Commit || reply == Reply::WrongToken))
                {
                    if (now < 1600) return 0;
                    proto::P2pUpgradeHeader msg{};
                    msg.hdr.type = static_cast<uint8_t>(proto::AppPacketType::P2pUpgradeControl);
                    msg.op = static_cast<uint8_t>(proto::P2pUpgradeOp::DirectCommitted);
                    msg.roundId = 1;
                    msg.probeToken[0] = reply == Reply::Commit ? 1 : 2;
                    bytes.resize(sizeof(msg));
                    std::memcpy(bytes.data(), &msg, sizeof(msg));
                }
                else
                {
                    if (!sent || (reply == Reply::Lost && now >= 80 && now < 320)) return 0;
                    sent = false;
                    bytes.resize(sizeof(peer));
                    std::memcpy(bytes.data(), &peer, sizeof(peer));
                }
                return static_cast<int>(bytes.size());
            },
            [] { return true; }, [&] { return now < 4500; }, [](uint64_t) {},
            reply == Reply::Relay ? nullptr : token, policy);
    }

    void CheckLegacyReady(bool fromRelay, bool dropHostReplies)
    {
        using namespace osmium;
        unsigned readySent = 0;
        for (const auto role : {proto::PeerRole::Host, proto::PeerRole::Client})
        {
            uint64_t now = 1;
            const bool promoted = relaypath::ConfirmLegacyRelayUpgrade(fromRelay, role,
                [&] { return now; },
                [&](const proto::P2pPathProbePayload& packet) { readySent += packet.ready; },
                [&](std::vector<uint8_t>& bytes)
                {
                    now += 40;
                    if (dropHostReplies && role == proto::PeerRole::Client) return 0;
                    proto::P2pPathProbePayload packet{};
                    packet.hdr.type = static_cast<uint8_t>(proto::AppPacketType::P2pPathProbe);
                    packet.sample = UINT16_MAX;
                    packet.ready = 1;
                    bytes.resize(sizeof(packet));
                    std::memcpy(bytes.data(), &packet, sizeof(packet));
                    return static_cast<int>(bytes.size());
                },
                [&] { return now < 2500; });
            assert(promoted == fromRelay);
        }
        if (!fromRelay) assert(readySent == 0);
    }

    void CheckMixedVersions()
    {
        using namespace osmium;
        constexpr uint8_t legacy = proto::kPeerCapAdaptiveRoute | proto::kPeerCapDirectRecovery;
        constexpr uint8_t persistent = legacy | proto::kPeerCapPersistentRoutes;
        relaypath::StandbyPolicy session;

        // The old one-way ready exchange cannot be used to leave a direct path.
        // Neither initiating a probe nor accepting an offer may depend on a reply.
        assert(!session.CanProbe(false, true, legacy));
        assert(!session.CanProbe(false, false, persistent));
        assert(session.CanProbe(true, true, legacy));
        CheckLegacyReady(false, true);
        CheckLegacyReady(true, false);

        // Lost packets are retryable. Only an authenticated legacy standby
        // packet stops further direct probes, including urgent IPv4 retries.
        uint64_t now = 0;
        assert(!RunStandby(Reply::NoResponse, now, session));
        unsigned attempts = 0;
        for (int cycle = 0; cycle < 5; ++cycle)
        {
            if (!session.CanProbe(false, true, persistent)) continue;
            ++attempts;
            assert(!RunStandby(Reply::Legacy, now, session));
        }
        assert(attempts == 1);
        assert(session.CanProbe(true, true, persistent));
        now = 0;
        assert(RunStandby(Reply::Relay, now, session));
        assert(!session.CanProbe(false, true, persistent));
        assert(relaypath::StandbyPolicy{}.CanProbe(false, true, persistent));
    }

    void CheckHandoff()
    {
        using namespace osmium;
        for (auto reply : {Reply::Echo, Reply::Lost, Reply::Commit, Reply::Relay})
        {
            uint64_t now = 0;
            relaypath::StandbyPolicy policy;
            assert(RunStandby(reply, now, policy));
            if (reply == Reply::Lost) assert(now >= 620);
            if (reply == Reply::Commit) assert(now == 1600);
        }
        for (auto reply : {Reply::Legacy, Reply::Stale, Reply::WrongToken})
        {
            uint64_t now = 0;
            relaypath::StandbyPolicy policy;
            assert(!RunStandby(reply, now, policy));
            assert(now < 4500);
        }

        uint8_t token[16]{1};
        unsigned elapsed = 0, lastSent = 0;
        relaypath::AnnounceDirectCommit(1, token,
            [&](const proto::P2pUpgradeHeader& msg)
            {
                assert(msg.probeToken[0] == 1 && msg.roundId == 1);
                lastSent = elapsed;
            },
            [&](unsigned ms) { elapsed += ms; return elapsed >= 1600; });
        assert(lastSent >= 1500 && elapsed == 1600);
    }
}

int main()
{
    CheckMixedVersions();
    CheckHandoff();
    assert(RunProbe(0, true));
    assert(RunProbe(5, true));
    assert(RunProbe(6, true));
    assert(!RunProbe(11, true));
    assert(!RunProbe(0, false));
    assert(RunProbe(1, true, true));
    assert(RunProbe(2, true, true));
    assert(!RunProbe(3, true, true));
    assert(!RunProbe(0, false, true));

    osmium::relaypath::RelayCycleBudget cycles;
    for (int i = 0; i < 5; ++i) assert(!cycles.RecordReturn(true));
    assert(cycles.RecordReturn(true));
    assert(osmium::relaypath::RelayCycleBudget{}.RecordReturn(false));
    assert(osmium::relaypath::RetryDelayMs(15000, 0) == 15000);
    assert(osmium::relaypath::RetryDelayMs(15000, 999) == 90000);
    assert(osmium::relaypath::NextProbeRound(UINT16_MAX) == 1);
    assert(osmium::relaypath::IsNewProbeRound(1, UINT16_MAX));
    assert(!osmium::relaypath::IsNewProbeRound(UINT16_MAX, 1));

    using osmium::relaypath::IdleDirectKeepaliveDue;
    assert(!IdleDirectKeepaliveDue(2000, 0, 0));
    assert(!IdleDirectKeepaliveDue(1999, 1000, 0));
    assert(IdleDirectKeepaliveDue(2000, 1000, 0));
    assert(!IdleDirectKeepaliveDue(2500, 1000, 2000));
    assert(IdleDirectKeepaliveDue(3000, 1000, 2000));
    assert(!IdleDirectKeepaliveDue(1800, 2100, 0));

    constexpr uint64_t promotedAt = 1000;
    using osmium::relaypath::DirectUnreachable;
    assert(!DirectUnreachable(8999, promotedAt));
    assert(DirectUnreachable(9000, promotedAt));
    assert(!DirectUnreachable(9000, 8900));

    using osmium::relaypath::SevereDirectLoss;
    assert(!SevereDirectLoss(3000, 2990, 0, 200, false, false));
    assert(!SevereDirectLoss(3000, 2990, 4800, 15, false, true));
    assert(!SevereDirectLoss(3000, 2990, 4800, 39, false, false)); // needs 40 samples when not stalled
    assert(SevereDirectLoss(3000, 2990, 4800, 16, false, true));
    assert(!SevereDirectLoss(3000, 1200, 4800, 50, false, false));
    assert(!SevereDirectLoss(3000, 2990, 3400, 50, false, false)); // ipv4 needs >=35%
    assert(!SevereDirectLoss(3000, 2990, 1800, 50, true, false));  // ipv6 needs >=25%
    assert(SevereDirectLoss(3000, 2990, 2600, 50, true, false));

    osmium::relaypath::DirectHealth loss;
    assert(!loss.ShouldReturn(3000, promotedAt, 3000, 3000, 2500, false));
    assert(!loss.ShouldReturn(13000, promotedAt, 13000, 13000, 2500, false));
    assert(!loss.ShouldReturn(14000, promotedAt, 14000, 14000, 2500, true));
    assert(!loss.ShouldReturn(23999, promotedAt, 23999, 23999, 2500, true));
    assert(!loss.ShouldReturn(33999, promotedAt, 33999, 30999, 2500, true));
    assert(loss.ShouldReturn(34000, promotedAt, 34000, 33900, 2500, true));
    assert(!loss.ShouldReturn(24100, promotedAt, 24100, 24100, 100, true));

    osmium::relaypath::DirectHealth noMedia;
    assert(!noMedia.ShouldReturn(8999, promotedAt, promotedAt, 8899, 0, false));
    assert(!noMedia.ShouldReturn(9000, promotedAt, promotedAt, 0, 0, false));
    assert(noMedia.ShouldReturn(9000, promotedAt, promotedAt, 8900, 0, false));
    assert(noMedia.ShouldReturn(9000, promotedAt, 0, 8900, 0, false));
    assert(!noMedia.ShouldReturn(9100, promotedAt, 9000, 9000, 0, false));

    osmium::relaypath::DirectHealth afterSwitch{2000};
    assert(!afterSwitch.ShouldReturn(4600, 3000, 4600, 4600, 2500, true));
    assert(!afterSwitch.ShouldReturn(23000, 3000, 23000, 23000, 2500, true));

    osmium::relaypath::DirectHealth reassembly;
    assert(!reassembly.ShouldReturn(3000, promotedAt, 3000, 3000, 0, true));
    assert(!reassembly.ShouldReturn(21000, promotedAt, 21000, 20900, 0, true));

    osmium::relaypath::MediaPathHealth live;
    assert(live.Update(3000, 2990, 0, 21) == 0);
    assert(live.Update(3200, 3190, 7309, 21) == 0);      // 2s hysteresis
    assert(live.Update(5200, 5190, 7309, 21) == 3200);
    assert(live.Update(6000, 5990, 5900, 21) == 3200);  // 59% still poor, persists
    assert(live.Update(6300, 6290, 0, 21) == 0);
    assert(live.Update(7000, 5000, 0, 21) == 5000);
    assert(live.Update(7020, 7010, 0, 21) == 0);
    assert(live.Update(7400, 7390, 0, 330) == 0);
    assert(live.Update(7500, 7490, 320, 330) == 0);      // 3.2% + high rtt below new bar
    assert(live.Update(7500, 7490, 1300, 330) == 0);     // hysteresis
    assert(live.Update(9500, 9490, 1300, 330) == 7500);
}
