#pragma once

#include "OsmiumNatPunch.h"
#include "SessionHealth.h"

#include <algorithm>
#include <array>
#include <atomic>
#include <cstdint>

namespace osmium::relaypath
{
    enum class P2pFailure : uint8_t
    {
        None,
        DelayedAndLossy,
        RepeatedLoss,
        HighLatency,
        NoPong,
        NoVideo
    };

    class P2pPathQuality
    {
    public:
        static constexpr uint64_t kPingIntervalMs = 250;
        static constexpr int kUnclassified = 32;

    private:
        static constexpr uint64_t kHandoffTargetMs = 2000;
        static constexpr uint64_t kObservationMs = kHandoffTargetMs / 2;

        struct Probe
        {
            uint64_t sentUs = 0;
            uint64_t sentMs = 0;
            uint64_t received = 0;
            uint64_t lost = 0;
            uint64_t lastVideoMs = 0;
            uint32_t rttMs = 0;
            int videoProgress = -1;
            uint64_t sequence = 0;
            uint64_t gaps = 0;
        };

        std::array<Probe, kObservationMs / kPingIntervalMs> probes{};
        std::atomic<P2pFailure> failure{P2pFailure::None};
        std::atomic<int> hint{-1};

    public:
        void Configure(int value) { hint.store(value >= 0 && value <= kUnclassified ? value : -1, std::memory_order_release); }
        bool Enabled() const { return hint.load(std::memory_order_acquire) >= 0; }
        natpunch::MainlandProfile Profile() const
        {
            return natpunch::MainlandProfile::Decode(hint.load(std::memory_order_acquire));
        }
        P2pFailure Failure() const { return failure.load(std::memory_order_acquire); }

        void Reset()
        {
            probes = {};
            failure.store(P2pFailure::None, std::memory_order_release);
        }

        void Pong(uint64_t sentUs, uint32_t rttMs, uint8_t flags, uint16_t progress)
        {
            if (!Enabled() || !sentUs) return;
            for (auto& probe : probes)
            {
                if (probe.sentUs != sentUs || probe.rttMs) continue;
                probe.rttMs = rttMs;
                if (flags == recovery::progressFlag) probe.videoProgress = progress & 255;
                break;
            }
        }

        void Ping(uint64_t sentUs, uint64_t now, uint64_t received, uint64_t lost, uint64_t videoMs,
                  uint64_t first = 0, uint64_t latest = 0, uint64_t receivedMask = 0)
        {
            if (!Enabled() || Failure() != P2pFailure::None) return;
            const auto& last = probes.back();
            if (last.sentUs && (now < last.sentMs || now - last.sentMs > 2 * kPingIntervalMs ||
                received < last.received || latest < last.sequence)) Reset();
            Probe current{sentUs, now, received, lost, videoMs};
            if (latest && latest >= first)
            {
                current.sequence = latest;
                const auto range = latest - first;
                current.gaps = ~receivedMask & (range >= 63 ? UINT64_MAX : (uint64_t{1} << (range + 1)) - 1);
                const auto advance = latest - last.sequence;
                if (advance < 64)
                {
                    auto persistent = current.gaps & (last.gaps << advance);
                    while (persistent)
                    {
                        ++current.lost;
                        persistent &= persistent - 1;
                    }
                }
            }
            if (current.lost < last.lost)
                for (auto& probe : probes) probe.lost = (std::min)(probe.lost, current.lost);
            if (const auto reason = Evaluate(current); reason != P2pFailure::None)
                failure.store(reason, std::memory_order_release);
            for (std::size_t i = 1; i < probes.size(); ++i) probes[i - 1] = probes[i];
            probes.back() = current;
        }

    private:
        P2pFailure Evaluate(const Probe& current) const
        {
            const auto network = hint.load(std::memory_order_acquire);
            const bool unclassified = network == kUnclassified;
            const auto profile = natpunch::MainlandProfile::Decode(network);
            const auto elevated = unclassified ? 250u : profile.ElevatedRttMs();
            unsigned replies = 0, slow = 0, verySlow = 0, delayed = 0;
            unsigned lossyIntervals = 0, videoChanges = 0;
            uint64_t received = 0, lost = 0;
            int progress = -1;
            for (std::size_t i = 0; i < probes.size(); ++i)
            {
                const auto& probe = probes[i];
                if (!probe.sentUs) continue;
                const auto& next = i + 1 < probes.size() ? probes[i + 1] : current;
                const auto good = next.received - probe.received;
                const auto missing = next.lost - probe.lost;
                received += good;
                lost += missing;
                if (missing >= 2 && missing * 100 >= (good + missing) * 3) ++lossyIntervals;
                if (!probe.rttMs) continue;
                ++replies;
                if (probe.rttMs >= elevated) ++slow;
                if (probe.rttMs >= 250) ++verySlow;
                if (probe.rttMs >= 450) ++delayed;
                if (probe.videoProgress < 0) continue;
                if (progress >= 0 && progress != probe.videoProgress) ++videoChanges;
                progress = probe.videoProgress;
            }

            const auto total = received + lost;
            const unsigned lossThreshold = profile.crossCarrier && lossyIntervals >= 2 ? 3 : 4;
            if (received >= 24 && lost >= 3 && lost * 100 >= total * lossThreshold &&
                (slow >= 2 || (!unclassified && verySlow && received >= 64 && lost * 100 >= total * 12)))
                return P2pFailure::DelayedAndLossy;
            if (received >= 32 && lossyIntervals >= 2 && lost * 100 >= total * 12)
                return P2pFailure::RepeatedLoss;
            if (!unclassified && (verySlow >= 3 || delayed >= 2)) return P2pFailure::HighLatency;

            const auto& first = probes.front();
            if (first.sentUs && current.sentMs - first.sentMs >= kObservationMs - 50)
            {
                if (!replies) return P2pFailure::NoPong;
                if (videoChanges >= 2 && current.lastVideoMs == first.lastVideoMs)
                    return P2pFailure::NoVideo;
            }
            return P2pFailure::None;
        }
    };
}
