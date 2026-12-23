#pragma once

#include "OsmiumFec.h"
#include <algorithm>
#include <cmath>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <vector>

namespace osmium::video
{
    struct FecProtection
    {
        int percent;
        int minimum;
    };

    class VideoFecPolicy
    {
    public:
        void Reset()
        {
            std::lock_guard lock(m_Mutex);
            Clear();
        }

        void Observe(uint64_t nowMs, bool lan, uint32_t rttMs, uint32_t lossPermille)
        {
            std::lock_guard lock(m_Mutex);
            if (lan != m_Lan || nowMs < m_LastMs || nowMs - m_LastMs >= kFeedbackTimeoutMs)
                Clear();
            if (lossPermille || !rttMs || rttMs > (lan ? 35U : 180U) ||
                (m_MinRttMs && rttMs > m_MinRttMs + (std::max)(lan ? 10U : 20U, m_MinRttMs / 3)))
            {
                Clear();
                return;
            }
            if (m_LastMs == nowMs) return;
            m_Lan = lan;
            m_LastMs = nowMs;
            if (!m_MinRttMs || rttMs < m_MinRttMs) m_MinRttMs = rttMs;
            if (!m_Samples) m_FirstMs = nowMs;
            const unsigned required = lan ? 6U : 12U;
            if (m_Samples < required) ++m_Samples;
            if (m_Samples >= required && nowMs - m_FirstMs >= (lan ? 1500ULL : 3000ULL))
                m_ReducedUntilMs.store(nowMs + kFeedbackTimeoutMs, std::memory_order_relaxed);
        }

        FecProtection Select(uint64_t nowMs, bool lan, uint32_t lossPermille, bool keyFrame,
                             int congestion, size_t chunks) const
        {
            const int loss = static_cast<int>((std::min)(lossPermille, 1000U));
            if (!keyFrame && !loss && !congestion && nowMs < m_ReducedUntilMs.load(std::memory_order_relaxed))
            {
                if (lan && chunks == 1) return {0, 0};
                // Even on a clean WAN path the ping feedback lags brief bursts
                // of 3-6% packet loss. Keeping a modest floor of parity lets
                // FEC absorb those bursts before they turn into NACKs or a
                // keyframe jump.
                return {lan ? 2 : 12, 1};
            }
            if (lan) return {std::clamp(10 + loss * 2 / 10, 10, 40), 1};
            // On WAN the feedback is the loss the FEC has to repair. The ping
            // loss field is 6 bits of 2 permille, so a saturated reading means
            // "at least 12.6%": size protection for a worse path instead of
            // silently under-covering it. Parity comes from the binomial tail
            // for the block's data shard count, targeting 0.1% residual frame
            // loss: a small P frame needs proportionally more parity than a
            // large key frame, and a fixed ratio either under-covers P frames
            // (IDR storm) or wastes bandwidth on key frames.
            const int effectiveLoss = loss >= 120 ? std::max(loss, 300) : loss;
            const int blockData = BlockDataShards(chunks);
            const int required = RequiredParityPercent(blockData, effectiveLoss);
            if (keyFrame) return {std::clamp(std::max(20, required), 20, 100), 2};
            if (congestion >= 2) return {std::clamp(std::max(25, required), 25, 100), 1};
            if (congestion == 1) return {std::clamp(std::max(25, required), 25, 140), 1};
            return {std::clamp(std::max(25, required), 25, 200), loss >= 15 ? 2 : 1};
        }

        static int BlockDataShards(size_t chunks)
        {
            if (!chunks) return 0;
            constexpr size_t maxData = 120;
            const size_t blocks = (chunks + maxData - 1) / maxData;
            return static_cast<int>((chunks + blocks - 1) / blocks);
        }

        static double BinomialTail(int n, int m, double p)
        {
            const double q = 1.0 - p;
            double term = std::pow(q, n);
            for (int i = 0; i <= m && i < n; ++i)
                term *= static_cast<double>(n - i) / (i + 1) * p / q;
            double tail = 0.0;
            for (int i = m + 1; i <= n; ++i)
            {
                tail += term;
                term *= static_cast<double>(n - i) / (i + 1) * p / q;
            }
            return tail;
        }

        static int RequiredParityPercent(int blockData, int lossPermille)
        {
            if (blockData <= 0 || lossPermille <= 0) return 0;
            const double p = std::min(0.5, lossPermille / 1000.0);
            constexpr double kTargetResidual = 0.001;
            for (int m = 1; m <= blockData * 2; ++m)
            {
                if (BinomialTail(blockData + m, m, p) <= kTargetResidual)
                    return (m * 100 + blockData - 1) / blockData;
            }
            return 200;
        }

    private:
        void Clear()
        {
            m_ReducedUntilMs.store(0, std::memory_order_relaxed);
            m_Samples = 0;
            m_MinRttMs = 0;
            m_LastMs = 0;
        }

        static constexpr uint64_t kFeedbackTimeoutMs = 1000;
        std::mutex m_Mutex;
        std::atomic<uint64_t> m_ReducedUntilMs{0};
        uint64_t m_FirstMs = 0;
        uint64_t m_LastMs = 0;
        uint32_t m_MinRttMs = 0;
        unsigned m_Samples = 0;
        bool m_Lan = false;
    };

    struct VideoFecPlan
    {
        struct Block
        {
            uint16_t start;
            uint8_t dataCount;
            uint8_t parityCount;
        };

        std::vector<Block> blocks;
        std::vector<uint8_t> parity;
        size_t shardBytes = 0;
        size_t parityTotal = 0;

        void Clear()
        {
            blocks.clear();
            parityTotal = 0;
            shardBytes = 0;
        }

        void Build(const uint8_t* data, size_t bytes, size_t chunks, FecProtection protection)
        {
            Clear();
            if (!data || !bytes || !chunks || chunks > UINT16_MAX || !protection.percent) return;
            const size_t stride = 1 + (bytes - 1) / chunks;
            if (stride > UINT16_MAX || (chunks - 1) * stride >= bytes) return;
            shardBytes = stride;
            constexpr size_t maxData = 120;
            const size_t count = (chunks + maxData - 1) / maxData;
            size_t start = 0;
            for (size_t b = 0; b < count; ++b)
            {
                const int k = static_cast<int>(chunks / count + (b < chunks % count ? 1 : 0));
                const int m = std::clamp((k * protection.percent + 99) / 100, protection.minimum,
                                         fec::kMaxBlockShards - k);
                blocks.push_back({static_cast<uint16_t>(start), static_cast<uint8_t>(k), static_cast<uint8_t>(m)});
                parityTotal += static_cast<size_t>(m);
                start += static_cast<size_t>(k);
            }
            parity.resize(parityTotal * shardBytes);
            const size_t lastOffset = (chunks - 1) * shardBytes;
            const size_t lastBytes = bytes - lastOffset;
            if (lastBytes < shardBytes)
            {
                m_Tail.assign(shardBytes, 0);
                std::memcpy(m_Tail.data(), data + lastOffset, lastBytes);
            }
            const uint8_t* inputs[fec::kMaxBlockShards];
            uint8_t* outputs[fec::kMaxBlockShards];
            size_t offset = 0;
            for (const auto& block : blocks)
            {
                for (int i = 0; i < block.dataCount; ++i)
                {
                    const size_t pos = (block.start + static_cast<size_t>(i)) * shardBytes;
                    inputs[i] = pos == lastOffset && lastBytes < shardBytes ? m_Tail.data() : data + pos;
                }
                for (int j = 0; j < block.parityCount; ++j)
                    outputs[j] = parity.data() + (offset + static_cast<size_t>(j)) * shardBytes;
                fec::Encode(inputs, block.dataCount, outputs, block.parityCount, shardBytes);
                offset += block.parityCount;
            }
        }

    private:
        std::vector<uint8_t> m_Tail;
    };
}
