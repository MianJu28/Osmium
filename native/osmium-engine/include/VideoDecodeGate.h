#pragma once

#include <algorithm>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <iterator>
#include <utility>

namespace osmium
{
    inline constexpr std::uint64_t kVideoReorderGraceMs = 30;
    inline constexpr std::size_t kVideoMaxOrderedBacklog = 4;
    
    
    // Allow a 6+ second recovery backlog at 120fps instead of dropping frames
    // once a slower path has been repaired.
    inline constexpr std::size_t kVideoMaxQueuedFrames = 768;

    constexpr std::uint64_t VideoReorderWaitMs(bool orderedRelay, std::uint64_t rttMs)
    {
        return orderedRelay ? 0 : std::clamp<std::uint64_t>(rttMs * 2 + 80, 100, 400);
    }

    
    
    template <typename Frame>
    struct VideoDecodeGate
    {
        bool waitingForKeyframe = true;

        void Reset()
        {
            waitingForKeyframe = true;
            m_RequiresKeyframe = false;
            m_HasFedFrame = false;
            m_LastFedFrameId = 0;
            m_GapSinceMs = 0;
            m_KeyframeHoldUntilMs = 0;
        }

        void RequireKeyframe()
        {
            waitingForKeyframe = true;
            m_RequiresKeyframe = true;
        }

        void SetKeyframeHoldUntil(std::uint64_t untilMs, std::uint64_t nowMs)
        {
            m_KeyframeHoldUntilMs = untilMs > nowMs ? untilMs : 0;
        }

        
        
        
        
        
        
        
        
        std::uint32_t Enqueue(std::deque<Frame>& queue, Frame&& frame,
                              std::uint64_t nowMs = 0, std::uint64_t holdKeyframeUntilMs = 0)
        {
            if (m_HasFedFrame && frame.frameId <= m_LastFedFrameId) return 1;

            const auto byId = [](const Frame& left, const Frame& right) { return left.frameId < right.frameId; };
            auto position = std::lower_bound(queue.begin(), queue.end(), frame, byId);
            if (position != queue.end() && position->frameId == frame.frameId) return 1;

            std::uint32_t dropped = 0;

            auto latestKeyIt = std::find_if(queue.rbegin(), queue.rend(),
                [](const Frame& queued) { return queued.isKeyFrame; });
            const bool hasQueuedKey = (latestKeyIt != queue.rend());
            const std::uint32_t latestQueuedKeyId = hasQueuedKey ? latestKeyIt->frameId : 0;

            if (frame.isKeyFrame && !m_RequiresKeyframe)
            {
                m_KeyframeHoldUntilMs =
                    holdKeyframeUntilMs > nowMs && queue.size() < kVideoMaxQueuedFrames
                        ? holdKeyframeUntilMs
                        : 0;
            }
            const bool holdKeyframe = !m_RequiresKeyframe && m_KeyframeHoldUntilMs > nowMs &&
                                      queue.size() < kVideoMaxQueuedFrames;

            
            
            if (!holdKeyframe && !frame.isKeyFrame && hasQueuedKey && frame.frameId < latestQueuedKeyId &&
                waitingForKeyframe)
            {
                return 1;
            }

            
            
            
            if (!holdKeyframe && frame.isKeyFrame && waitingForKeyframe)
            {
                if (position != queue.begin())
                {
                    dropped += static_cast<std::uint32_t>(position - queue.begin());
                    queue.erase(queue.begin(), position);
                    position = queue.begin();
                }
            }

            if (queue.size() >= kVideoMaxQueuedFrames)
            {
                
                auto keyRev = std::find_if(queue.rbegin(), queue.rend(),
                    [](const Frame& queued) { return queued.isKeyFrame; });
                if (keyRev != queue.rend())
                {
                    auto keyFwd = std::prev(keyRev.base());
                    if (keyFwd != queue.begin())
                    {
                        dropped += static_cast<std::uint32_t>(keyFwd - queue.begin());
                        queue.erase(queue.begin(), keyFwd);
                        position = std::lower_bound(queue.begin(), queue.end(), frame, byId);
                    }
                }
            }

            if (queue.size() >= kVideoMaxQueuedFrames)
            {
                if (waitingForKeyframe && !frame.isKeyFrame)
                {
                    
                    
                    
                    
                    if (!queue.empty() && queue.front().isKeyFrame)
                    {
                        auto dependent = std::find_if(queue.rbegin(), queue.rend(),
                            [](const Frame& queued) { return !queued.isKeyFrame; });
                        if (dependent == queue.rend() || frame.frameId > dependent->frameId) return dropped + 1;
                        queue.erase(std::prev(dependent.base()));
                        dropped += 1;
                        position = std::lower_bound(queue.begin(), queue.end(), frame, byId);
                    }
                    else
                    {
                        if (position == queue.begin()) return dropped + 1;
                        queue.pop_front();
                        dropped += 1;
                        position = std::lower_bound(queue.begin(), queue.end(), frame, byId);
                    }
                }
                else
                {
                    auto dependent = std::find_if(queue.rbegin(), queue.rend(),
                        [](const Frame& queued) { return !queued.isKeyFrame; });
                    if (dependent == queue.rend())
                    {
                        if (!frame.isKeyFrame || position == queue.begin()) return dropped + 1;
                        queue.pop_front();
                    }
                    else
                    {
                        if (!frame.isKeyFrame && frame.frameId > dependent->frameId) return dropped + 1;
                        queue.erase(std::prev(dependent.base()));
                    }
                    dropped += 1;
                    position = std::lower_bound(queue.begin(), queue.end(), frame, byId);
                }
            }

            queue.insert(position, std::move(frame));
            return dropped;
        }

        bool SelectNext(std::deque<Frame>& queue, std::uint64_t nowMs, std::uint32_t& dropped, Frame& outFrame,
                        std::uint64_t reorderGraceMs = kVideoReorderGraceMs)
        {
            if (queue.empty()) return false;

            if (waitingForKeyframe && !m_RequiresKeyframe && m_HasFedFrame &&
                queue.front().frameId == m_LastFedFrameId + 1)
            {
                
                waitingForKeyframe = false;
                m_GapSinceMs = 0;
            }

            if (!waitingForKeyframe && queue.front().frameId != m_LastFedFrameId + 1)
            {
                if (m_GapSinceMs == 0) m_GapSinceMs = nowMs;
                
                if (nowMs - m_GapSinceMs < reorderGraceMs &&
                    std::none_of(queue.rbegin(), queue.rend(), [](const Frame& frame) { return frame.isKeyFrame; }))
                    return false;
                waitingForKeyframe = true;
            }

            // Do not jump to a periodic keyframe merely because recovery left a
            // backlog: those queued frames are decodable and should drain in
            // order instead of being discarded.
            if (waitingForKeyframe)
            {
                auto key = std::find_if(queue.rbegin(), queue.rend(),
                    [](const Frame& queued) { return queued.isKeyFrame; });
                if (key != queue.rend())
                {
                    const bool holdKeyframe =
                        !m_RequiresKeyframe && m_KeyframeHoldUntilMs > nowMs &&
                        queue.size() < kVideoMaxQueuedFrames;
                    if (waitingForKeyframe && holdKeyframe) return false;
                    if (!holdKeyframe)
                    {
                        auto next = std::prev(key.base());
                        dropped += static_cast<std::uint32_t>(next - queue.begin());
                        queue.erase(queue.begin(), next);
                    }
                }
                else if (waitingForKeyframe)
                {
                    return false;
                }
            }

            outFrame = std::move(queue.front());
            queue.pop_front();
            m_HasFedFrame = true;
            m_LastFedFrameId = outFrame.frameId;
            m_GapSinceMs = 0;
            waitingForKeyframe = false;
            m_RequiresKeyframe = false;
            return true;
        }

        bool HasFedFrame() const { return m_HasFedFrame; }
        std::uint32_t LastFedFrameId() const { return m_LastFedFrameId; }
        std::uint64_t GapSinceMs() const { return m_GapSinceMs; }

    private:
        bool m_RequiresKeyframe = false;
        bool m_HasFedFrame = false;
        std::uint32_t m_LastFedFrameId = 0;
        std::uint64_t m_GapSinceMs = 0;
        std::uint64_t m_KeyframeHoldUntilMs = 0;
    };
}
