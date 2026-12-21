#pragma once

#include <algorithm>
#include <array>
#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <system_error>
#include <thread>
#include <utility>

namespace osmium::video
{
    template<class Job>
    class VideoStage
    {
    public:
        explicit VideoStage(std::function<void(Job&)> consume, void (*initialize)() = nullptr,
                            std::size_t depth = 1)
            : m_Consume(std::move(consume)), m_Depth(depth ? depth : 1)
        {
            try
            {
                m_Worker = std::thread([this, initialize] {
                    if (initialize) initialize();
                    Run();
                });
            }
            catch (const std::system_error&)
            {
            }
        }

        ~VideoStage()
        {
            if (!m_Worker.joinable()) return;
            {
                std::lock_guard lock(m_Mutex);
                m_Stopping = true;
            }
            m_Ready.notify_all();
            m_Idle.notify_all();
            m_Worker.join();
        }

        bool Threaded() const { return m_Worker.joinable(); }

        void Wait()
        {
            std::unique_lock lock(m_Mutex);
            m_Idle.wait(lock, [this] { return m_Queue.empty() && !m_Working; });
        }

        bool WaitFor(std::chrono::milliseconds timeout)
        {
            std::unique_lock lock(m_Mutex);
            return m_Idle.wait_for(lock, timeout, [this] { return m_Queue.empty() && !m_Working; });
        }

        void Submit(Job&& job)
        {
            if (!Threaded())
            {
                m_Consume(job);
                return;
            }
            {
                std::unique_lock lock(m_Mutex);
                m_Idle.wait(lock, [this] {
                    return m_Stopping || m_Queue.size() + (m_Working ? 1 : 0) < m_Depth;
                });
                if (m_Stopping) return;
                m_Queue.push_back(std::move(job));
            }
            m_Ready.notify_one();
        }

    private:
        void Run()
        {
            std::unique_lock lock(m_Mutex);
            for (;;)
            {
                m_Ready.wait(lock, [this] { return !m_Queue.empty() || m_Stopping; });
                if (m_Queue.empty()) return;
                Job job = std::move(m_Queue.front());
                m_Queue.pop_front();
                m_Working = true;
                lock.unlock();
                m_Consume(job);
                lock.lock();
                m_Working = false;
                m_Idle.notify_all();
            }
        }

        std::function<void(Job&)> m_Consume;
        std::mutex m_Mutex;
        std::condition_variable m_Ready;
        std::condition_variable m_Idle;
        std::deque<Job> m_Queue;
        std::size_t m_Depth = 1;
        bool m_Stopping = false;
        bool m_Working = false;
        std::thread m_Worker;
    };

    // Bound the cached desktop wait during interaction without changing the
    // first-frame budget, the fixed-rate policy or the idle backoff.
    constexpr int CachedFrameWaitMs(int initialMs, bool fixedRate, uint64_t nowMs, uint64_t inputMs)
    {
        if (fixedRate) return std::clamp(initialMs / 4, 1, 6);
        if (!inputMs || (nowMs >= inputMs && nowMs - inputMs >= 150)) return -1;
        return std::clamp(initialMs / 4, 1, 4);
    }

    struct StageTiming
    {
        std::uint64_t sumUs = 0;
        std::uint64_t maxUs = 0;
        std::uint32_t samples = 0;
        std::array<std::uint32_t, 513> buckets{};

        void Record(std::uint64_t elapsedUs)
        {
            sumUs += elapsedUs;
            if (elapsedUs > maxUs) maxUs = elapsedUs;
            ++samples;
            const auto bucket = elapsedUs <= 64000 ? (elapsedUs + 249) / 250 :
                256 + (elapsedUs - 64000 + 3999) / 4000;
            ++buckets[bucket < buckets.size() ? bucket : buckets.size() - 1];
        }

        double MeanMs() const { return samples ? sumUs / (1000.0 * samples) : 0.0; }
        double MaxMs() const { return maxUs / 1000.0; }

        double PercentileMs(std::uint32_t percent) const
        {
            const auto rank = (samples * percent + 99) / 100;
            std::uint32_t count = 0;
            for (std::size_t i = 0; i + 1 < buckets.size(); ++i)
            {
                count += buckets[i];
                if (count >= rank) return i <= 256 ? i * 0.25 : 64.0 + (i - 256) * 4.0;
            }
            return MaxMs();
        }
    };
}
