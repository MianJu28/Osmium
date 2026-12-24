#include "VideoReassembler.h"
#include "VideoDecodeGate.h"
#include "VideoKeyframeRepair.h"
#include "WanVideoPolicy.h"

#include <cassert>
#include <deque>
#include <vector>

int main()
{
    using namespace osmium;
    mobile::VideoReassembler reassembler;
    mobile::AssembledVideoFrame assembled;
    constexpr size_t stride = 1152;
    const std::vector<uint8_t> frame(stride * 2 + 17, 42);
    proto::VideoChunkHeader chunk{};
    chunk.frameId = 1;
    chunk.totalChunks = 3;
    chunk.isKeyFrame = 1;
    chunk.chunkIndex = 0;
    assert(!reassembler.PushChunk(&chunk, frame.data(), stride, 1000, assembled));
    chunk.chunkIndex = 2;
    assert(!reassembler.PushChunk(&chunk, frame.data() + stride * 2, 17, 1000, assembled));

    proto::VideoKeyChunkNackPayload nack{};
    bool first = false;
    assert(reassembler.CollectKeyframeNack(1050, 186, nack, first) == 0);
    assert(reassembler.CollectKeyframeNack(1168, 186, nack, first) ==
           proto::kVideoKeyChunkNackHeaderSize + sizeof(uint16_t));
    assert(first && nack.frameId == 1 && nack.missingCount == 1 && nack.missingIndices[0] == 1);
    assert(reassembler.CollectKeyframeNack(1200, 186, nack, first) == 0);

    chunk.chunkIndex = 1;
    assert(reassembler.PushChunk(&chunk, frame.data() + stride, stride, 1400, assembled));
    assert(assembled.payload == frame);
    assert(reassembler.CollectKeyframeNack(1500, 186, nack, first) == 0);

    using namespace osmium::video;
    static_assert(SelectWanVideoProfile(kWanFullProfile, kWanMinBitrateKbps, false, 24000) == 0);
    static_assert(StartWanBitrateKbps(24000) == 4500);
    static_assert(StartWanBitrateKbps(900) == 900);
    static_assert(DecreaseWanBitrateKbps(800, 55) == kWanMinBitrateKbps);
    static_assert(DecreaseWanBitrateKbps(2000, 55) == 1100);
    static_assert(WanPacingRateKbps(kWanMinBitrateKbps, 2) == 600);
    static_assert(WanPacingRateKbps(1000, 2) == 1000);
    VideoBitrateProbe probe;
    int rate = StartWanBitrateKbps(20000);
    for (uint64_t now = 250; now <= 2000; now += 250)
        rate = probe.Observe(now, 40, 0, rate, rate, rate, 20000, false, false);
    assert(rate == 20000);

    probe.Reset(0);
    assert(probe.Observe(250, 40, 0, 0, 4000, 4000, 20000, false, false) == 4000);
    assert(probe.Observe(500, 40, 0, 0, 4000, 4000, 20000, false, false) == 4000);
    assert(probe.Observe(750, 40, 0, 4000, 4000, 4000, 20000, false, false) == 4000);
    rate = probe.Observe(1000, 40, 0, 4000, 4000, 4000, 20000, false, false);
    assert(rate > 4000);
    assert(probe.Observe(1250, 40, 0, 4000, rate, 4000, 20000, false, false) == rate);
    assert(probe.Observe(1500, 40, 0, 4000, rate, 4000, 20000, false, false) == rate);
    assert(probe.Observe(1750, 85, 0, rate, rate, rate, 20000, false, false) == rate);
    assert(probe.Observe(2000, 90, 0, rate, rate, rate, 20000, false, false) == 4000);
    assert(probe.Observe(2250, 40, 0, 4000, 4000, 4000, 20000, false, false) == 4000);
    assert(probe.Observe(2500, 40, 0, 4000, 4000, 4000, 20000, false, false) == 4000);
    assert(probe.Observe(4500, 40, 0, 4000, 4000, 4000, 20000, false, false) == 4000);
    rate = probe.Observe(4750, 40, 0, 4000, 4000, 4000, 20000, false, false);
    assert(rate == 4800);
    for (uint64_t now = 5000; now <= 13000; now += 250)
        rate = probe.Observe(now, 40, 0, rate, rate, rate, 20000, false, false);
    assert(rate == 5940);
    for (uint64_t now = 13250; now <= 17000; now += 250)
        rate = probe.Observe(now, 40, 0, rate, rate, rate, 20000, false, false);
    assert(rate == 20000);

    probe.Reset(0);
    assert(probe.Observe(250, 180, 0, 4000, 4000, 4000, 6000, false, false) == 4000);
    rate = probe.Observe(750, 180, 0, 4000, 4000, 4000, 6000, false, false);
    assert(rate == 6000);
    probe.CheckTimeout(2300);
    assert(probe.Observe(2550, 180, 0, 0, rate, rate, 6000, false, false) == rate);

    probe.Reset(3000);
    assert(probe.Observe(3250, 30, 0, 4000, 4000, 4000, 8000, false, false) == 4000);
    rate = probe.Observe(3500, 30, 0, 4000, 4000, 4000, 8000, false, false);
    assert(rate == 6600);
    assert(probe.Observe(3750, 100, 0, 0, rate, rate, 8000, false, false) == rate);
    assert(probe.Observe(4000, 110, 0, 0, rate, rate, 8000, false, false) == rate);
    static_assert(IsVideoReassemblyStalled(2200, 1000, 2190, 60));
    static_assert(!IsVideoReassemblyStalled(1700, 1000, 1690, 60));
    static_assert(!IsVideoReassemblyStalled(2200, 1000, 1000, 60));
    static_assert(!IsVideoReassemblyStalled(3500, 1000, 1100, 60));
    static_assert(!IsVideoReassemblyStalled(2200, 0, 2190, 60));

    // Reproduce a large keyframe on the 1.5 Mbps route with two lost chunks.
    reassembler.Reset();
    const std::vector<uint8_t> wanFrame(52 * 1024, 37);
    constexpr size_t wanStride = proto::kMaxWanCongestedVideoChunkPayload;
    chunk.frameId = 2;
    chunk.totalChunks = static_cast<uint16_t>((wanFrame.size() + wanStride - 1) / wanStride);
    WanPacketPacer pacer;
    const uint64_t startUs = 2000000;
    uint64_t sendUs = startUs;
    for (uint16_t i = 0; i < chunk.totalChunks; ++i)
    {
        const auto offset = i * wanStride;
        const auto size = (std::min)(wanStride, wanFrame.size() - offset);
        sendUs = pacer.ReadyAt(sendUs);
        pacer.ScheduleNext(sendUs, size + sizeof(chunk) + sizeof(proto::EncryptedFrameHeader) + 28,
                           WanPacingRateKbps(1500, 2));
        if (i == 1 || i == chunk.totalChunks - 1) continue;
        chunk.chunkIndex = i;
        assert(!reassembler.PushChunk(&chunk, wanFrame.data() + offset, size, sendUs / 1000, assembled));
    }
    assert(sendUs > startUs + 150000);
    const uint64_t repairMs = sendUs / 1000 + 90;
    assert(!reassembler.PurgeStale(repairMs, 30));
    assert(reassembler.CollectKeyframeNack(repairMs, 30, nack, first) ==
           proto::kVideoKeyChunkNackHeaderSize + 2 * sizeof(uint16_t));
    assert(first && nack.frameId == 2 && nack.missingCount == 2);
    assert(nack.missingIndices[0] == 1 && nack.missingIndices[1] == chunk.totalChunks - 1);
    const uint64_t lateRepairMs = repairMs + 10;
    assert(!reassembler.PurgeStale(lateRepairMs, 30));
    for (uint16_t i = 0; i < nack.missingCount; ++i)
    {
        chunk.chunkIndex = nack.missingIndices[i];
        const auto offset = chunk.chunkIndex * wanStride;
        const auto size = (std::min)(wanStride, wanFrame.size() - offset);
        assert(reassembler.PushChunk(&chunk, wanFrame.data() + offset, size, lateRepairMs, assembled)
               == (i == nack.missingCount - 1));
    }
    assert(assembled.payload == wanFrame);
    assert(KeyframeRepairDeadlineMs(2000, 2600, 2740, 30) == 2420);
    assert(KeyframeRepairDeadlineMs(2000, 2600, 5900, 30) == 2420);

    chunk.frameId = 3;
    chunk.chunkIndex = 0;
    assert(!reassembler.PushChunk(&chunk, wanFrame.data(), wanStride, 2600, assembled));
    assert(reassembler.PurgeStale(3021, 30));

    struct GateFrame {
        uint32_t frameId;
        bool isKeyFrame;
    };
    osmium::VideoDecodeGate<GateFrame> gate;
    gate.Reset();
    std::deque<GateFrame> queue;
    gate.Enqueue(queue, GateFrame{1, true}, 1000, 0);
    GateFrame fed{};
    uint32_t dropped = 0;
    assert(gate.SelectNext(queue, 1000, dropped, fed, 30));
    for (uint32_t id = 2; id <= 10; ++id) gate.Enqueue(queue, GateFrame{id, false}, 2000, 0);
    gate.Enqueue(queue, GateFrame{11, true}, 2000, 0);
    for (uint32_t id = 2; id <= 11; ++id)
    {
        assert(gate.SelectNext(queue, 2100, dropped, fed, 30));
        assert(fed.frameId == id);
    }
    assert(dropped == 0);

    // Smoothness-first: a keyframe jump is never held for a slow repair.
    gate.Reset();
    queue.clear();
    gate.Enqueue(queue, GateFrame{1, true}, 1000, 0);
    assert(gate.SelectNext(queue, 1000, dropped, fed, 30));
    for (uint32_t id = 3; id <= 10; ++id) gate.Enqueue(queue, GateFrame{id, false}, 2000, 0);
    gate.Enqueue(queue, GateFrame{11, true}, 2000, 0);
    assert(queue.size() == 9);
    gate.SetKeyframeHoldUntil(7000, 2100);
    assert(gate.SelectNext(queue, 2100, dropped, fed, 30));
    assert(fed.frameId == 11 && dropped == 8);

    // Repair window is derived from the NACK retry schedule: 1/2/3 rounds
    // plus half a retry interval for jitter, so higher loss means a shorter
    // wait and a faster keyframe fallback.
    const uint64_t retry = NackTiming(false, 2, 30).retryMs;
    assert(RepairWindowMs(1200, false, 2, 30) == retry + retry / 2);
    assert(RepairWindowMs(500, false, 2, 30) == 2 * retry + retry / 2);
    assert(RepairWindowMs(200, false, 2, 30) == 3 * retry + retry / 2);
    assert(MaxRepairWindowMs(1200) < MaxRepairWindowMs(500));
    assert(MaxRepairWindowMs(500) < MaxRepairWindowMs(200));
    const uint64_t severeDeadline =
        KeyframeRepairDeadlineMs(1000, 1050, 1100, 30, MaxRepairWindowMs(1200));
    assert(severeDeadline <= 1000 + MaxRepairWindowMs(1200));
    const uint64_t cleanDeadline =
        PFrameRepairDeadlineMs(1000, 1050, 1100, 30, MaxRepairWindowMs(200));
    assert(cleanDeadline <= 1000 + MaxRepairWindowMs(200));
}
