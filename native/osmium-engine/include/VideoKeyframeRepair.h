#pragma once

#include <algorithm>
#include <cstdint>

namespace osmium::video
{
    constexpr bool IsVideoReassemblyStalled(uint64_t nowMs, uint64_t lastRenderedMs,
                                           uint64_t lastVideoPacketMs, uint64_t rttMs)
    {
        const uint64_t stallMs = (std::clamp)(rttMs * 4 + 500, uint64_t{1000}, uint64_t{2500});
        return lastRenderedMs != 0 && lastVideoPacketMs > lastRenderedMs && lastVideoPacketMs <= nowMs &&
               nowMs - lastVideoPacketMs < stallMs && nowMs - lastRenderedMs >= stallMs;
    }

    struct KeyframeNackTiming
    {
        uint64_t reorderedMs;
        uint64_t stalledMs;
        uint64_t retryMs;
    };

    constexpr KeyframeNackTiming NackTiming(bool lan, uint32_t frameId, uint64_t rttMs)
    {
        if (lan && frameId == 1 && rttMs <= 50)
            return {12, (std::max)(uint64_t{18}, rttMs / 2 + 12), (std::max)(uint64_t{35}, rttMs + 20)};
        return {(std::clamp)(rttMs / 5 + 20, uint64_t{25}, uint64_t{55}),
                (std::clamp)(rttMs / 2 + 75, uint64_t{90}, uint64_t{220}),
                (std::clamp)(rttMs + 80, uint64_t{120}, uint64_t{380})};
    }

    inline uint64_t KeyframeRepairTimeoutMs(uint64_t rttMs)
    {
        return (std::clamp)(rttMs * 4 + 350, uint64_t{500}, uint64_t{1400});
    }

    // When the path is losing a lot of packets, waiting for a slow repair only
    // freezes playback. Cap the repair window by observed loss so severe-loss
    // episodes jump to a keyframe quickly instead of stalling for seconds.
    // lossX100 is percent * 100 (e.g. 1200 == 12%).
    inline uint64_t MaxRepairWindowMs(uint32_t lossX100)
    {
        // Smoothness-first: give NACK/whole-frame resend a brief chance, then
        // fall back to a keyframe instead of letting the picture stall.
        if (lossX100 >= 800) return 500;    // >=8%: jump to keyframe fast
        if (lossX100 >= 300) return 700;    // >=3%: moderate
        return 1000;                        // clean path: short repair window
    }

    // A P frame can be retried across a direct-path socket rebuild; keep it
    // around long enough for late repair traffic instead of purging it while a
    // repair is still in flight.
    inline uint64_t PFrameRepairTimeoutMs(uint64_t rttMs)
    {
        return (std::clamp)(rttMs * 6 + 400, uint64_t{600}, uint64_t{2000});
    }

    inline uint64_t KeyframeRepairDeadlineMs(uint64_t firstMs, uint64_t lastChunkMs,
                                            uint64_t lastNackMs, uint64_t rttMs,
                                            uint64_t maxWindowMs = 1000)
    {
        const uint64_t grace = (std::clamp)(rttMs + 100, uint64_t{150}, uint64_t{400});
        const uint64_t latest = firstMs + maxWindowMs;
        const uint64_t base = (std::min)(firstMs + KeyframeRepairTimeoutMs(rttMs), latest);
        const uint64_t progress = (std::max)(lastChunkMs, lastNackMs);
        return (std::clamp)(progress + grace, base, latest);
    }

    inline uint64_t PFrameRepairDeadlineMs(uint64_t firstMs, uint64_t lastChunkMs,
                                          uint64_t lastNackMs, uint64_t rttMs,
                                          uint64_t maxWindowMs = 1000)
    {
        const uint64_t grace = (std::clamp)(rttMs + 100, uint64_t{150}, uint64_t{400});
        const uint64_t latest = firstMs + maxWindowMs;
        const uint64_t base = (std::min)(firstMs + PFrameRepairTimeoutMs(rttMs), latest);
        const uint64_t progress = (std::max)(lastChunkMs, lastNackMs);
        return (std::clamp)(progress + grace, base, latest);
    }
}
