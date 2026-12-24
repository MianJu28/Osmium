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

    // Repair window derived from the NACK retry schedule rather than an
    // arbitrary RTT multiplier + constant. One NACK round is retryMs
    // (from NackTiming); allow 3 rounds on a clean path, 2 at moderate loss,
    // and 1 at high loss, plus half a retry interval for reassembly/decode
    // jitter. This keeps the picture responsive when the path is lossy while
    // still giving clean-path repairs a reasonable chance to succeed.
    // lossX100 is percent * 100 (e.g. 1200 == 12%).
    inline uint64_t RepairWindowMs(uint32_t lossX100, bool lan, uint32_t frameId, uint64_t rttMs)
    {
        const uint64_t retryMs = NackTiming(lan, frameId, rttMs).retryMs;
        const unsigned rounds = lossX100 >= 800U ? 1U : (lossX100 >= 300U ? 2U : 3U);
        const uint64_t jitter = retryMs / 2;
        return (std::min)(rounds * retryMs + jitter, uint64_t{1200});
    }

    inline uint64_t MaxRepairWindowMs(uint32_t lossX100)
    {
        // Upper bound used by callers for resend/IDR suppression windows.
        // Derived from the same NACK-round model (typical WAN RTT ~ 60 ms).
        return RepairWindowMs(lossX100, false, 2, 60);
    }

    // Keep the API compatible with existing callers: base = repair window,
    // and progress (last NACK / last chunk) can extend the deadline by one
    // grace interval, capped at the same window.
    inline uint64_t KeyframeRepairTimeoutMs(uint64_t rttMs)
    {
        return RepairWindowMs(0, false, 1, rttMs);
    }

    inline uint64_t PFrameRepairTimeoutMs(uint64_t rttMs)
    {
        return RepairWindowMs(0, false, 2, rttMs);
    }

    inline uint64_t KeyframeRepairDeadlineMs(uint64_t firstMs, uint64_t lastChunkMs,
                                            uint64_t lastNackMs, uint64_t rttMs,
                                            uint64_t maxWindowMs = 1000)
    {
        const uint64_t window = (std::min)(RepairWindowMs(0, false, 1, rttMs), maxWindowMs);
        const uint64_t grace = (std::clamp)(rttMs + 100, uint64_t{150}, uint64_t{400});
        const uint64_t latest = firstMs + window;
        const uint64_t progress = (std::max)(lastChunkMs, lastNackMs);
        return (std::clamp)(progress + grace, firstMs, latest);
    }

    inline uint64_t PFrameRepairDeadlineMs(uint64_t firstMs, uint64_t lastChunkMs,
                                          uint64_t lastNackMs, uint64_t rttMs,
                                          uint64_t maxWindowMs = 1000)
    {
        const uint64_t window = (std::min)(RepairWindowMs(0, false, 2, rttMs), maxWindowMs);
        const uint64_t grace = (std::clamp)(rttMs + 100, uint64_t{150}, uint64_t{400});
        const uint64_t latest = firstMs + window;
        const uint64_t progress = (std::max)(lastChunkMs, lastNackMs);
        return (std::clamp)(progress + grace, firstMs, latest);
    }
}
