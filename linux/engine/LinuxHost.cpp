#include "AdaptiveAudioEncoding.h"
#include "AndroidAudioEngine.h"
#include "MobileTransport.h"
#include "PulseStream.h"
#include "LinuxDesktop.h"
#include "VideoControlOrder.h"
#include "VideoFecPolicy.h"
#include "VideoStreamLimits.h"
#include "VideoStage.h"
#include "WanVideoPolicy.h"
#include "SessionHealth.h"

#include <dlfcn.h>

extern "C" {
#include <libavcodec/avcodec.h>
#include <libavutil/opt.h>
#include <libswscale/swscale.h>
#include <mbedtls/constant_time.h>
#include <mbedtls/platform_util.h>
}

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

namespace proto = osmium::proto;
namespace video = osmium::video;
using namespace osmium::mobile;
using namespace osmium::linux_desktop;

namespace {
using Type = proto::AppPacketType;
using Clock = std::chrono::steady_clock;
constexpr size_t kAuxLimit = 2048;
// Eight file streams can each have 1024 chunks in flight. Leave room for control packets.
constexpr size_t kMaxQueuedAuxPackets = 12 * 1024;
constexpr int kAudioSamples = 960;
constexpr auto kMouseMoveInterval = std::chrono::microseconds(16667); // 60 Hz, rounded up.

bool OnRelay(const MobileTransport& transport) {
    return transport.GetRoute() == static_cast<int>(TransportRoute::CloudRelay);
}

void ReplyAuth(MobileTransport& transport, int error, const char* message) {
    proto::AuthResponsePayload response{};
    if (!error)
        response.hdr.flags = proto::kPeerCapVideoFec | proto::kPeerCapInputStateSync | proto::kPeerCapP2pUpgrade |
                             proto::kPeerCapAdaptiveRoute | proto::kPeerCapPersistentRoutes |
                             proto::kPeerCapDirectRecovery;
    response.accepted = error == 0;
    response.errorCode = error;
    std::strncpy(response.message, message, sizeof(response.message) - 1);
    transport.SendEncrypted(Type::AuthResponse, &response, sizeof(response));
    if (response.accepted && !OnRelay(transport))
        transport.SendEncrypted(Type::AuthResponse, &response, sizeof(response));
}

struct CaptureLimits {
    int displayIndex, width, height, fps, bitrate, codec, encoder, mtu;
};

struct VideoProfile {
    int width, height, fps, bitrate;
    bool hevc;
    bool operator==(const VideoProfile&) const = default;
};

auto FirstReadyDisplay(const std::vector<DisplayInfo>& displays) {
    // Both backends list the primary first. PipeWire keeps slots for offline nodes.
    return std::find_if(displays.begin(), displays.end(), [](const auto& d) { return d.Ready(); });
}

std::optional<DisplayInfo> DesktopPair(const std::vector<DisplayInfo>& displays) {
    if (displays.size() != 2 || !displays[0].Ready() || !displays[1].Ready()) return std::nullopt;
    const int64_t width = static_cast<int64_t>(displays[0].width) + displays[1].width;
    const int height = std::max(displays[0].height, displays[1].height);
    if (width > video::kMaxStreamWidth || height > video::kMaxStreamHeight) return std::nullopt;
    return DisplayInfo{0, 0, static_cast<int>(width), height, true, {}};
}

bool CaptureDesktopPair(HostDesktop& desktop, const std::vector<DisplayInfo>& screens,
                        const DisplayInfo& bounds, DesktopFrame& frame, DesktopFrame& source) {
    frame.format = AV_PIX_FMT_BGR0;
    frame.stride = bounds.width * 4;
    frame.pixels.assign(static_cast<size_t>(frame.stride) * bounds.height + 64, 0);
    int x = 0;
    for (const auto& screen : screens) {
        if (!desktop.Capture(screen, false, source) || source.stride < screen.width * 4 ||
            source.pixels.size() < static_cast<size_t>(source.stride) * screen.height) return false;
        const bool bgr = source.format == AV_PIX_FMT_BGR0 || source.format == AV_PIX_FMT_BGRA;
        if (!bgr && source.format != AV_PIX_FMT_RGB0 && source.format != AV_PIX_FMT_RGBA) return false;
        for (int row = 0; row < screen.height; ++row) {
            auto* target = frame.pixels.data() + static_cast<size_t>(row) * frame.stride + x * 4;
            const auto* pixels = source.pixels.data() + static_cast<size_t>(row) * source.stride;
            if (bgr) {
                std::memcpy(target, pixels, static_cast<size_t>(screen.width) * 4);
            } else {
                for (int column = 0; column < screen.width; ++column, target += 4, pixels += 4) {
                    target[0] = pixels[2];
                    target[1] = pixels[1];
                    target[2] = pixels[0];
                }
            }
        }
        x += screen.width;
    }
    return true;
}

VideoProfile ChooseProfile(const DisplayInfo& display, const CaptureLimits& limits,
                           const proto::AuthRequestPayload& request, bool relay) {
    const auto cap = [](int a, int b, int limit) {
        return std::min({a > 0 ? a : limit, b > 0 ? b : limit, limit});
    };
    const int bitrate = std::max(250, cap(limits.bitrate,
        request.desiredBitrateKbps > 0 ? request.desiredBitrateKbps : 8000, relay ? 8000 : 500000));
    const int targetFps = std::max(10, cap(limits.fps, request.desiredFps > 0 ? request.desiredFps : 30,
                                          relay ? video::RelayCaptureFpsLimit(bitrate) : video::kMaxStreamFps));
    auto mode = video::FitVideoMode({display.width, display.height, targetFps},
                                    relay ? 1920 : video::kMaxStreamWidth, relay ? 1080 : video::kMaxStreamHeight);
    mode = video::FitVideoMode(mode, limits.width, limits.height);
    mode = video::FitVideoMode(mode, request.desiredWidth, request.desiredHeight);
    const int codec = limits.codec > 0 ? limits.codec : request.codecPreference;
    return {
        mode.width, mode.height, mode.fps,
        bitrate,
        codec == static_cast<int>(proto::VideoCodecId::HEVC) ||
            (codec == 0 && (mode.width > 4096 || mode.height > 4096))
    };
}

namespace {
// libyuv is used when the host has it (it is several times faster than
// swscale for full-screen BGR0 -> I420 conversion); otherwise swscale remains
// the fallback.  Resolve it at runtime so the engine does not gain a hard
// dependency on libyuv.
struct LibyuvApi {
    using ArgvToI420Matrix = int (*)(const uint8_t*, int, uint8_t*, int, uint8_t*, int, uint8_t*, int,
        const void*, int, int);
    void* handle = nullptr;
    ArgvToI420Matrix argbToI420Matrix = nullptr;
    const void* argbH709 = nullptr;
};

const LibyuvApi& GetLibyuvApi() {
    static const LibyuvApi api = [] {
        LibyuvApi result;
        result.handle = dlopen("libyuv.so.0", RTLD_NOW | RTLD_LOCAL);
        if (!result.handle) result.handle = dlopen("libyuv.so", RTLD_NOW | RTLD_LOCAL);
        if (!result.handle) return result;
        result.argbToI420Matrix = reinterpret_cast<LibyuvApi::ArgvToI420Matrix>(
            dlsym(result.handle, "ARGBToI420Matrix"));
        result.argbH709 = dlsym(result.handle, "kArgbH709Constants");
        if (!result.argbToI420Matrix || !result.argbH709) {
            dlclose(result.handle);
            result = LibyuvApi{};
        }
        return result;
    }();
    return api;
}
} // namespace

class VideoEncoder {
public:
    ~VideoEncoder() { Reset(); }

    bool Open(const VideoProfile& profile) {
        Reset();
        if (profile.hevc && OpenCodec(profile, "libx265")) return true;
        Reset();
        return OpenCodec(profile, "libx264");
    }

    void Reset() {
        avcodec_free_context(&codec_);
        for (auto*& frame : frames_) av_frame_free(&frame);
        av_packet_free(&packet_);
        sws_freeContext(converter_);
        converter_ = nullptr;
        for (auto& slice : slices_) sws_freeContext(slice.context);
        slices_.clear();
        sliceSourceWidth_ = sliceSourceHeight_ = 0;
        sliceCodecWidth_ = sliceCodecHeight_ = 0;
        sliceFormat_ = AV_PIX_FMT_NONE;
        nextPts_ = 0;
    }

    uint8_t CodecId() const {
        return static_cast<uint8_t>(codec_->codec_id == AV_CODEC_ID_HEVC
            ? proto::VideoCodecId::HEVC : proto::VideoCodecId::H264);
    }

    // FFmpeg's libx264/libx265 wrappers pick up AVCodecContext::bit_rate changes
    // on the next frame (x264_encoder_reconfig), so adaptive bitrate changes do
    // not require reopening the encoder and emitting an IDR storm.
    bool UpdateBitrate(int kbps) {
        if (!codec_ || kbps <= 0) return false;
        const int64_t bits = static_cast<int64_t>(kbps) * 1000;
        if (codec_->bit_rate == bits && codec_->rc_max_rate == bits) return true;
        codec_->bit_rate = bits;
        codec_->rc_max_rate = bits;
        codec_->rc_buffer_size = static_cast<int>(bits / 4);
        return true;
    }

    bool Send(const DesktopFrame& source, const DisplayInfo& display, bool forceKey) {
        return Convert(source, display, 0) && SendConverted(0, forceKey);
    }

    bool SendConverted(int slot, bool forceKey) {
        if (!codec_ || slot < 0 || slot >= static_cast<int>(frames_.size()) || !frames_[slot]) return false;
        auto* frame = frames_[slot];
        if (av_frame_make_writable(frame) < 0) return false;
        frame->pts = nextPts_++;
        frame->pict_type = forceKey ? AV_PICTURE_TYPE_I : AV_PICTURE_TYPE_NONE;
        return avcodec_send_frame(codec_, frame) == 0;
    }

    // Colour conversion is the largest per-frame cost on CPU-only hosts.  At
    // native resolution libyuv converts BGR0 -> I420 (BT.709 limited) in one
    // call; when it is unavailable, independent per-slice swscale contexts
    // convert rows in parallel.
    bool Convert(const DesktopFrame& source, const DisplayInfo& display, int slot = 0) {
        if (!codec_ || slot < 0 || slot >= static_cast<int>(frames_.size()) || !frames_[slot]) return false;
        auto* frame = frames_[slot];
        if (av_frame_make_writable(frame) < 0) return false;
        const auto& libyuv = GetLibyuvApi();
        if (display.width == codec_->width && display.height == codec_->height &&
            (display.width & 1) == 0 && (display.height & 1) == 0 &&
            source.format == AV_PIX_FMT_BGR0 && libyuv.argbToI420Matrix) {
            if (libyuv.argbToI420Matrix(source.pixels.data(), source.stride,
                    frame->data[0], frame->linesize[0], frame->data[1], frame->linesize[1],
                    frame->data[2], frame->linesize[2], libyuv.argbH709,
                    display.width, display.height) == 0) {
                return true;
            }
        }
        if (display.width == codec_->width && display.height == codec_->height &&
            (display.height & 1) == 0 && PrepareSlices(source, display)) {
            ConvertSlices(source, frame);
            return true;
        }
        converter_ = sws_getCachedContext(converter_, display.width, display.height, source.format,
            codec_->width, codec_->height, codec_->pix_fmt, SWS_FAST_BILINEAR, nullptr, nullptr, nullptr);
        if (!converter_) return false;
        const auto* color = sws_getCoefficients(SWS_CS_ITU709);
        sws_setColorspaceDetails(converter_, color, 1, color, 0, 0, 1 << 16, 1 << 16);
        const uint8_t* pixels[4] = {source.pixels.data()};
        const int stride[4] = {source.stride};
        return sws_scale(converter_, pixels, stride, 0, display.height, frame->data, frame->linesize)
            == codec_->height;
    }

    const AVPacket* Receive() {
        av_packet_unref(packet_);
        return avcodec_receive_packet(codec_, packet_) == 0 ? packet_ : nullptr;
    }

private:
    struct Slice {
        SwsContext* context = nullptr;
        int y = 0;
        int rows = 0;
    };

    bool PrepareSlices(const DesktopFrame& source, const DisplayInfo& display) {
        if (sliceSourceWidth_ == display.width && sliceSourceHeight_ == display.height &&
            sliceCodecWidth_ == codec_->width && sliceCodecHeight_ == codec_->height &&
            sliceFormat_ == source.format) return !slices_.empty();
        for (auto& slice : slices_) sws_freeContext(slice.context);
        slices_.clear();
        sliceSourceWidth_ = display.width;
        sliceSourceHeight_ = display.height;
        sliceCodecWidth_ = codec_->width;
        sliceCodecHeight_ = codec_->height;
        sliceFormat_ = source.format;
        const unsigned cores = std::thread::hardware_concurrency();
        int count = std::clamp(static_cast<int>(cores > 0 ? cores : 1U), 1, 4);
        count = std::max(1, std::min(count, display.height / 2));
        const auto* color = sws_getCoefficients(SWS_CS_ITU709);
        for (int i = 0; i < count; ++i) {
            const int y0 = i == 0 ? 0 : ((i * display.height / count) & ~1);
            const int y1 = i + 1 == count ? display.height : (((i + 1) * display.height / count) & ~1);
            if (y1 <= y0) continue;
            auto* context = sws_getContext(display.width, y1 - y0, source.format,
                codec_->width, y1 - y0, codec_->pix_fmt, SWS_FAST_BILINEAR, nullptr, nullptr, nullptr);
            if (!context) continue;
            sws_setColorspaceDetails(context, color, 1, color, 0, 0, 1 << 16, 1 << 16);
            slices_.push_back({context, y0, y1 - y0});
        }
        return !slices_.empty();
    }

    void ConvertSlices(const DesktopFrame& source, AVFrame* frame) {
        const auto run = [this, &source, frame](size_t index) {
            const auto& slice = slices_[index];
            const uint8_t* pixels[4] = {source.pixels.data() + static_cast<size_t>(slice.y) * source.stride};
            const int stride[4] = {source.stride};
            uint8_t* data[4] = {
                frame->data[0] + static_cast<ptrdiff_t>(slice.y) * frame->linesize[0],
                frame->data[1] + static_cast<ptrdiff_t>(slice.y / 2) * frame->linesize[1],
                frame->data[2] + static_cast<ptrdiff_t>(slice.y / 2) * frame->linesize[2],
                nullptr,
            };
            sws_scale(slice.context, pixels, stride, 0, slice.rows, data, frame->linesize);
        };
        std::vector<std::thread> workers;
        workers.reserve(slices_.size() > 1 ? slices_.size() - 1 : 0);
        for (size_t i = 1; i < slices_.size(); ++i) workers.emplace_back(run, i);
        run(0);
        for (auto& worker : workers) worker.join();
    }

    bool OpenCodec(const VideoProfile& profile, const char* name) {
        const auto* encoder = avcodec_find_encoder_by_name(name);
        if (!encoder) return false;
        codec_ = avcodec_alloc_context3(encoder);
        frames_[0] = av_frame_alloc();
        frames_[1] = av_frame_alloc();
        packet_ = av_packet_alloc();
        if (!codec_ || !frames_[0] || !frames_[1] || !packet_) return false;
        codec_->width = profile.width;
        codec_->height = profile.height;
        codec_->time_base = AVRational{1, profile.fps};
        codec_->framerate = AVRational{profile.fps, 1};
        codec_->pix_fmt = AV_PIX_FMT_YUV420P;
        codec_->colorspace = AVCOL_SPC_BT709;
        codec_->color_primaries = AVCOL_PRI_BT709;
        codec_->color_trc = AVCOL_TRC_BT709;
        codec_->color_range = AVCOL_RANGE_MPEG;
        codec_->bit_rate = static_cast<int64_t>(profile.bitrate) * 1000;
        codec_->rc_max_rate = codec_->bit_rate;
        codec_->rc_buffer_size = static_cast<int>(codec_->bit_rate / 4);
        codec_->max_b_frames = 0;
        codec_->gop_size = profile.fps * 5;
        const bool highThroughput = profile.fps > 60 || profile.width * profile.height > 1920 * 1080;
        const unsigned int cores = std::thread::hardware_concurrency();
        const unsigned int workers = highThroughput ? std::clamp(cores, 4U, 8U) : 4U;
        codec_->thread_count = static_cast<int>(workers);
        AVDictionary* opts = nullptr;
        av_dict_set(&opts, "preset", "ultrafast", 0);
        av_dict_set(&opts, "tune", "zerolatency", 0);
        av_dict_set(&opts, "forced-idr", "1", 0);
        if (encoder->id == AV_CODEC_ID_HEVC) {
            const auto pool = highThroughput && cores >= 8 ? std::min(workers, 8U) : 2U;
            const auto params = "annexb=1:repeat-headers=1:scenecut=0:pools=" + std::to_string(pool) +
                ":frame-threads=1:log-level=error";
            av_dict_set(&opts, "x265-params", params.c_str(), 0);
        } else {
            av_dict_set(&opts, "x264-params", "annexb=1:repeat-headers=1:scenecut=0", 0);
        }
        const int result = avcodec_open2(codec_, encoder, &opts);
        av_dict_free(&opts);
        if (result < 0) return false;
        for (auto* frame : frames_) {
            frame->format = codec_->pix_fmt;
            frame->width = codec_->width;
            frame->height = codec_->height;
            frame->color_range = codec_->color_range;
            frame->colorspace = codec_->colorspace;
            if (av_frame_get_buffer(frame, 32) < 0) return false;
        }
        return true;
    }

    AVCodecContext* codec_ = nullptr;
    std::array<AVFrame*, 2> frames_{};
    AVPacket* packet_ = nullptr;
    SwsContext* converter_ = nullptr;
    std::vector<Slice> slices_;
    int sliceSourceWidth_ = 0;
    int sliceSourceHeight_ = 0;
    int sliceCodecWidth_ = 0;
    int sliceCodecHeight_ = 0;
    AVPixelFormat sliceFormat_ = AV_PIX_FMT_NONE;
    int64_t nextPts_ = 0;
};

class Host {
public:
    Host(MobileTransport& transport, int flags, proto::AuthRequestPayload request, CaptureLimits limits)
        : transport(transport), request_(request), limits_(limits), viewOnly((flags & 1) != 0),
          allowCursor_((flags & 2) == 0), withCursor_(allowCursor_), shareAudio_((flags & 4) == 0) {}

    ~Host() {
        stop_.store(true);
        if (worker.joinable()) worker.join();
        mbedtls_platform_zeroize(request_.authTag, sizeof(request_.authTag));
    }

    bool Prepare(const char* x11Monitor) {
        desktop_ = wayland_ ? OpenWaylandHostDesktop(!viewOnly) : OpenX11HostDesktop(!viewOnly);
        if (!desktop_ || !desktop_->Available()) return false;
        displays_ = desktop_->Displays();
        auto selected = displays_.cend();
        if (!wayland_ && x11Monitor && *x11Monitor) {
            selected = std::find_if(displays_.cbegin(), displays_.cend(),
                [&](const auto& display) { return display.name == x11Monitor; });
        } else if (limits_.displayIndex >= 0 && static_cast<size_t>(limits_.displayIndex) < displays_.size()) {
            selected = displays_.cbegin() + limits_.displayIndex;
        }
        if (selected == displays_.end() || !selected->Ready()) selected = FirstReadyDisplay(displays_);
        if (selected == displays_.end()) return false;
        displayIndex_ = static_cast<int>(selected - displays_.begin());
        return ConfigureVideo(ChooseProfile(*selected, limits_, request_, OnRelay(transport)));
    }

    bool Stopping() const { return stop_.load() || transport.IsHostCancelled(); }
    void Run();
    int SendAux(const uint8_t* data, size_t bytes);
    int PollAux(uint8_t* data, size_t capacity);

    MobileTransport& transport;
    std::thread worker;
    std::atomic<int32_t> status{0};
    std::atomic<MobileTransport*> audioTransport{nullptr};

private:
    bool ConfigureVideo(const VideoProfile& profile) {
        if (requestedProfile_ == profile) return true;
        // Route switches (direct <-> relay) usually only change the bitrate;
        // keep the codec open and reconfigure it in place instead of emitting
        // a fresh IDR stream on every route change.
        if (profile_.width == profile.width && profile_.height == profile.height &&
            profile_.fps == profile.fps && profile_.hevc == profile.hevc &&
            requestedProfile_.width == profile.width && requestedProfile_.height == profile.height &&
            requestedProfile_.fps == profile.fps && requestedProfile_.hevc == profile.hevc) {
            requestedProfile_ = profile;
            profile_ = profile;
            encoder_.UpdateBitrate(profile.bitrate);
            return true;
        }
        requestedProfile_ = {};
        video::VideoMode mode{profile.width, profile.height, profile.fps};
        auto candidate = profile;
        if (!video::OpenVideoMode(mode, [&](const video::VideoMode& size) {
            candidate.width = size.width;
            candidate.height = size.height;
            candidate.fps = size.fps;
            return encoder_.Open(candidate);
        })) return false;
        requestedProfile_ = profile;
        profile_ = candidate;
        return true;
    }

    void RunVideo();
    bool RefreshDisplays(bool waitForFrame = true);
    void Process(const std::vector<uint8_t>& packet, uint64_t wireSequence);
    void ProcessAudio(MobileTransport& channel, const std::vector<uint8_t>& packet);
    void Audio(const float* samples, uint32_t frames);
    void SendFrame(const AVPacket& source, uint64_t capturedAt, bool desktopPair, int route, uint8_t codecId);
    void SendStatus(int displayIndex, int route, bool desktopPair);
    void Input(Type, const std::vector<uint8_t>& packet);
    void QueueMouseMove(const proto::InputMouseMovePayload& move, uint64_t wireSequence);
    void ApplyMouseMove();
    void UpdateAdaptiveBitrate(int baseBitrateKbps);
    void ServeKeyNacks(int route);
    void PaceWanPacket(size_t appPayloadBytes, uint64_t paceRateKbps, bool ipv6);
    void ResetLossRecovery();

    struct MouseMove {
        bool absolute;
        double x;
        double y;
    };

    proto::AuthRequestPayload request_;
    const CaptureLimits limits_;
    const bool viewOnly;
    const bool allowCursor_;
    bool withCursor_;
    const bool shareAudio_;
    std::atomic<bool> stop_{false};
    const bool wayland_ = IsWaylandSession();
    std::unique_ptr<HostDesktop> desktop_;
    std::mutex desktopMutex_;
    video::VideoControlOrder videoControls_;
    // Protects display selection and layout, requested video parameters, and cursor visibility.
    std::mutex videoSettingsMutex_;
    std::vector<DisplayInfo> displays_;
    int displayIndex_ = 0;
    uint32_t desktopPairRequest_ = 0;
    bool desktopPairWanted_ = false;
    std::atomic<bool> desktopPairActive_{false};
    VideoEncoder encoder_;
    VideoProfile profile_{};
    VideoProfile requestedProfile_{};
    std::atomic<bool> forceKey_{true};
    uint64_t lastKeyRequest_ = 0;
    std::atomic<uint32_t> frameId_{0};
    uint32_t displayFirstFrameId_ = 0;
    std::vector<uint8_t> videoPacket_;
    std::vector<uint8_t> fecPacket_;
    // Loss recovery / adaptive bitrate state. Feedback atomics are written by
    // the receive thread (Ping telemetry) and read by the video threads.
    video::VideoFecPolicy videoFec_;
    video::VideoFecPlan fecPlan_;
    video::WanPacketPacer wanPacer_;
    std::mutex wanPacerMutex_;
    std::atomic<uint64_t> sendNs_{0};
    std::atomic<uint32_t> sendFrames_{0};
    std::atomic<uint32_t> fecPercent_{0};
    std::atomic<uint32_t> keyFrameCount_{0};
    std::atomic<uint32_t> idrRequestCount_{0};
    std::atomic<uint32_t> keyNackCount_{0};
    std::atomic<uint32_t> clientFeedbackLossPermille_{0};
    std::atomic<uint32_t> clientFeedbackRttMs_{0};
    std::atomic<uint32_t> clientFeedbackSeq_{0};
    std::atomic<int32_t> congestionLevel_{0};
    std::atomic<int32_t> effectiveBitrateKbps_{0};
    uint32_t feedbackSeqSeen_ = 0;
    uint32_t feedbackLossPermille_ = 0;
    uint32_t feedbackRttMs_ = 0;
    uint32_t baselineRttMs_ = 0;
    video::VideoBitrateProbe bitrateProbe_;
    uint64_t lastFeedbackMs_ = 0;
    uint64_t lastCongestionCutMs_ = 0;
    uint64_t cleanSinceMs_ = 0;
    int lastCongestionKbps_ = 0;
    uint64_t lastCongestionAtMs_ = 0;
    uint64_t lastProbeTrafficMs_ = 0;
    uint32_t highRttSevereStreak_ = 0;
    uint32_t highRttMildStreak_ = 0;
    uint32_t currentLossPermille_ = 0;
    uint32_t wanLossEpisodeKbps_ = 0;
    uint32_t wanLossEpisodePermille_ = 0;
    uint32_t wanPathLossPermille_ = 0;
    uint32_t lastFrameIdAtFeedback_ = 0;
    std::atomic<uint64_t> videoTrafficBytes_{0};
    // Single-writer (receive thread) / single-reader (timing log) double buffer:
    // no mutex needed on the 500 ms telemetry path.
    proto::ClientVideoStatsPayload clientVideoStatsSlots_[2]{};
    std::atomic<int> clientVideoStatsPublished_{-1};
    std::atomic<uint32_t> clientVideoStatsSeq_{0};
    struct CachedKeyFrame {
        uint32_t frameId = 0;
        bool isKeyFrame = false;
        uint8_t codecId = 0;
        uint16_t width = 0;
        uint16_t height = 0;
        uint8_t colorFlags = 0;
        uint64_t captureTimeUs = 0;
        uint64_t sentMs = 0;
        size_t maxChunkPayload = proto::kMaxWanVideoChunkPayload;
        uint16_t totalChunks = 0;
        uint32_t totalRetransmittedChunks = 0;
        // Shared so retransmission can take a reference under keyNackMutex_
        // without copying the whole frame cache (up to 48 MB).
        std::shared_ptr<const std::vector<uint8_t>> data;
    };
    struct PendingKeyNackRequest {
        uint32_t frameId = 0;
        std::vector<uint16_t> chunkIndices;
    };
    std::mutex keyNackMutex_;
    // Keep the most recent frames (key and P) so a lost fragment of any frame
    // can be retransmitted instead of forcing a new IDR on every loss.
    std::deque<CachedKeyFrame> frameCache_;
    std::deque<PendingKeyNackRequest> pendingKeyNacks_;
    uint16_t lastAction_ = 0;
    bool hasAction_ = false;
    std::optional<MouseMove> pendingMouseMove_;
    Clock::time_point nextMouseMove_{};
    uint64_t newestMouseSequence_ = 0;
    uint64_t newestAbsoluteMouseSequence_ = 0;
    std::mutex auxMutex_;
    std::deque<std::vector<uint8_t>> auxPackets_;
    PulseStream monitor_;
    AndroidAudioEngine mic_;
    OpusEncoder* opus_ = nullptr;
    std::atomic<bool> audioMuted_{false};
    osmium::audio::AdaptiveAudioEncoding audioEncoding_{128};
    osmium::audio::PreviousOpusFrame audioPrevious_;
    std::array<float, kAudioSamples * 2> pcm_{};
    int audioUsed_ = 0;
    std::atomic<uint32_t> audioSequence_{0};
    std::atomic<bool> audioOnPrimary_{false};
    uint64_t audioCaptureUs_ = 0;
    bool audioStreamStart_ = true;
};

void Host::Run() {
    std::thread video;
    try {
        video = std::thread([this] { RunVideo(); });
    } catch (const std::system_error&) {
        stop_.store(true);
        status.store(-2);
        return;
    }
    if (shareAudio_) {
        int error = OPUS_OK;
        opus_ = opus_encoder_create(48000, 2, OPUS_APPLICATION_AUDIO, &error);
        const pa_sample_spec spec{PA_SAMPLE_FLOAT32NE, 48000, 2};
        if (opus_ && monitor_.Open(PulseStream::Direction::Monitor, spec,
            [this](void* pcm, uint32_t frames) { Audio(static_cast<float*>(pcm), frames); })) monitor_.Start();
    }
    auto lastRx = MobileTransport::NowMillis();
    std::vector<uint8_t> packet;
    while (!Stopping()) {
        if (!desktop_->Available()) { status.store(-2); break; }
        const auto untilMouseMove = std::chrono::ceil<std::chrono::milliseconds>(nextMouseMove_ - Clock::now());
        const int wait = pendingMouseMove_ ? std::clamp<int64_t>(untilMouseMove.count(), 0, 20) : 20;
        uint64_t wireSequence = 0;
        const int received = transport.ReceiveEncrypted(packet, wait, &wireSequence);
        const auto now = MobileTransport::NowMillis();
        if (received < 0) { status.store(-3); break; }
        if (received > 0) {
            lastRx = now;
            Process(packet, wireSequence);
        } else if (now - lastRx >= (OnRelay(transport) ? 35000 : 20000)) {
            status.store(-3);
            break;
        }
        if (Stopping()) break;
        if (pendingMouseMove_ && Clock::now() >= nextMouseMove_) ApplyMouseMove();
        if (auto* audio = audioTransport.load()) {
            for (int i = 0; i < 8 && audio->ReceiveEncrypted(packet, 0) == 1; ++i) ProcessAudio(*audio, packet);
        }
    }
    stop_.store(true);
    monitor_.Close();
    if (opus_) opus_encoder_destroy(opus_);
    mic_.StopAll();
    desktop_->ReleaseInput();
    video.join();
    if (status.load() >= 0) status.store(status.load() == 1 ? -1 : -2);
}

bool Host::RefreshDisplays(bool waitForFrame) {
    std::vector<DisplayInfo> current;
    {
        std::lock_guard desktopLock(desktopMutex_);
        if (!desktop_->Available()) return false;
        current = desktop_->Displays();
    }
    if (current.empty()) return false;
    std::lock_guard lock(videoSettingsMutex_);
    const auto& previous = displays_[displayIndex_];
    auto selected = std::find_if(current.cbegin(), current.cend(), [&](const auto& display) {
        return wayland_ ? display.node == previous.node : display.name == previous.name;
    });
    // Keep the last layout during PipeWire renegotiation. Capture retries are bounded by RunVideo.
    if (waitForFrame && selected != current.end() && selected->waitingForFrame) return true;
    if (selected == current.end() || !selected->Ready()) {
        selected = FirstReadyDisplay(current);
        if (selected == current.end())
            return std::any_of(current.begin(), current.end(), [](const auto& d) { return d.waitingForFrame; });
        forceKey_.store(true);
    }
    if (waitForFrame && desktopPairActive_.load() && current.size() == 2 &&
        (current[0].waitingForFrame || current[1].waitingForFrame)) return true;
    displayIndex_ = static_cast<int>(selected - current.begin());
    const auto& active = current[displayIndex_];
    if (active.name != previous.name || active.x != previous.x || active.y != previous.y ||
        active.width != previous.width || active.height != previous.height) forceKey_.store(true);
    displays_ = std::move(current);
    return true;
}

void Host::RunVideo() {
    struct FreePacket {
        void operator()(AVPacket* packet) const noexcept { av_packet_free(&packet); }
    };
    struct Delivery {
        std::unique_ptr<AVPacket, FreePacket> packet;
        uint64_t capturedAt;
        bool paired;
        int route;
        uint8_t codecId;
    };
    // A bounded queue decouples pacing/sending from capture and encoding.
    // Key frames are much larger than P frames; without the queue the main
    // loop blocks in Submit until the whole frame is paced out.
    video::VideoStage<Delivery> sender([this](Delivery& job) {
        SendFrame(*job.packet, job.capturedAt, job.paired, job.route, job.codecId);
    }, nullptr, 3);
    // Capture runs on its own thread so the X11/PipeWire readback overlaps with
    // colour conversion and encoding instead of adding to each frame's latency.
    struct CaptureState {
        std::mutex mutex;
        std::condition_variable cv;
        DisplayInfo display;
        std::vector<DisplayInfo> displays;
        std::optional<DisplayInfo> pair;
        bool withCursor = true;
        bool request = false;
        bool consumed = true;
        bool stop = false;
        uint64_t generation = 0;
        uint64_t seq = 0;
        uint64_t capturedAt = 0;
        DesktopFrame frame;
        DesktopFrame pairSource;
    } capture;
    std::thread captureThread([&]() {
        std::unique_lock lock(capture.mutex);
        for (;;) {
            capture.cv.wait(lock, [&] { return capture.stop || (capture.request && capture.consumed); });
            if (capture.stop) break;
            capture.consumed = false;
            const uint64_t generation = capture.generation;
            const auto display = capture.display;
            const auto displays = capture.displays;
            const auto pair = capture.pair;
            const bool withCursor = capture.withCursor;
            lock.unlock();
            DesktopFrame frame;
            DesktopFrame pairSource;
            const uint64_t capturedAt = MobileTransport::NowMicros();
            bool ok;
            {
                std::lock_guard desktopLock(desktopMutex_);
                ok = pair ? CaptureDesktopPair(*desktop_, displays, *pair, frame, pairSource)
                          : desktop_->Capture(display, withCursor, frame);
            }
            lock.lock();
            if (capture.generation == generation) {
                if (ok) {
                    capture.frame = std::move(frame);
                    capture.pairSource = std::move(pairSource);
                    capture.capturedAt = capturedAt;
                    ++capture.seq;
                } else {
                    capture.consumed = true;
                }
                capture.cv.notify_all();
            } else {
                capture.consumed = true;
                capture.cv.notify_all();
            }
            if (!ok) {
                lock.unlock();
                std::this_thread::sleep_for(std::chrono::milliseconds(2));
                lock.lock();
            }
        }
    });
    uint64_t lastCaptureSeq = 0;
    auto nextStatus = Clock::time_point{};
    auto nextFrame = Clock::now();
    int lastDisplay = -1;
    int lastRoute = -1;
    constexpr int maxCaptureFailures = 30;
    int captureFailures = 0;
    bool lastDesktopPair = false;
    DesktopFrame pixels;
    DesktopFrame pairSource;
    const bool timing = std::getenv("OSMIUM_HOST_TIMING") != nullptr;
    auto timingStart = Clock::now();
    int timingFrames = 0;
    proto::ClientVideoStatsPayload lastClientStats_{};
    double captureMs = 0;
    double convertMs = 0;
    double sendMs = 0;
    double submitMs = 0;
    double sleepMs = 0;
    double overheadMs = 0;
    double captureWaitMs = 0;
    double overheadRefreshMs = 0;
    double overheadStatusMs = 0;
    double overheadLockMs = 0;
    double overheadConfigMs = 0;
    int timingDrops = 0;
    // Colour conversion runs on a worker thread while this loop feeds the
    // encoder.  With two frame slots the conversion of frame N+1 overlaps the
    // encode of frame N; one converted frame is kept in reserve so a slow
    // conversion never serialises with x264.
    struct ConvertJob {
        DesktopFrame source;
        DisplayInfo display;
        uint64_t capturedAt = 0;
        bool paired = false;
        int route = 0;
        uint8_t codecId = 0;
        bool forceKey = false;
        int slot = 0;
    };
    struct ConvertResult {
        bool ok = false;
        double convertMs = 0;
        uint64_t capturedAt = 0;
        bool paired = false;
        int route = 0;
        uint8_t codecId = 0;
        bool forceKey = false;
        int slot = 0;
    };
    std::mutex conversionMutex;
    std::condition_variable conversionCv;
    std::deque<ConvertJob> conversionJobs;
    std::deque<ConvertResult> conversionResults;
    bool conversionBusy = false;
    bool conversionStop = false;
    std::thread convertThread([&]() {
        std::unique_lock lock(conversionMutex);
        for (;;) {
            conversionCv.wait(lock, [&] { return conversionStop || !conversionJobs.empty(); });
            if (conversionStop) break;
            auto job = std::move(conversionJobs.front());
            conversionJobs.pop_front();
            conversionBusy = true;
            lock.unlock();
            const auto start = Clock::now();
            ConvertResult result;
            result.ok = encoder_.Convert(job.source, job.display, job.slot);
            result.convertMs = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
            result.capturedAt = job.capturedAt;
            result.paired = job.paired;
            result.route = job.route;
            result.codecId = job.codecId;
            result.forceKey = job.forceKey;
            result.slot = job.slot;
            lock.lock();
            conversionBusy = false;
            conversionResults.push_back(result);
            conversionCv.notify_all();
        }
    });
    int pendingConversions = 0;
    int nextSlot = 0;
    const auto drainConversion = [&]() {
        std::unique_lock lock(conversionMutex);
        conversionCv.wait(lock, [&] { return !conversionBusy && conversionJobs.empty(); });
        conversionResults.clear();
        pendingConversions = 0;
    };
    while (!Stopping()) {
        const auto sleepStart = Clock::now();
        std::this_thread::sleep_until(nextFrame);
        const auto loopWake = Clock::now();
        if (Stopping()) break;
        const bool refresh = Clock::now() >= nextStatus;
        // On the final retry, use a ready screen instead of waiting on a stalled stream.
        if (refresh) {
            const auto start = Clock::now();
            if (!RefreshDisplays(captureFailures + 1 < maxCaptureFailures)) break;
            if (timing) overheadRefreshMs += std::chrono::duration<double, std::milli>(Clock::now() - start).count();
        }

        const int route = transport.GetRoute();
        const bool relay = route == static_cast<int>(TransportRoute::CloudRelay);
        int displayIndex;
        bool withCursor;
        VideoProfile requested;
        std::optional<DisplayInfo> pair;
        const auto settingsStart = Clock::now();
        {
            std::lock_guard lock(videoSettingsMutex_);
            displayIndex = displayIndex_;
            withCursor = withCursor_;
            if (desktopPairWanted_) {
                pair = DesktopPair(displays_);
                if (!pair) desktopPairWanted_ = false;
            }
            auto request = request_;
            if (pair) {
                request.desiredWidth = static_cast<uint16_t>(std::min(video::kMaxStreamWidth, request.desiredWidth * 2));
            }
            requested = ChooseProfile(pair ? *pair : displays_[displayIndex], limits_, request, relay);
        }
        if (timing) overheadLockMs += std::chrono::duration<double, std::milli>(Clock::now() - settingsStart).count();
        const bool paired = pair.has_value();
        const bool screenChanged = displayIndex != lastDisplay || paired != lastDesktopPair;
        const bool changed = screenChanged || route != lastRoute || requested != requestedProfile_;
        if (changed && timing) {
            std::fprintf(stderr,
                "[host] video change: %dx%d@%d bitrate=%d route=%d desired=%dx%d@%d/%d\n",
                requested.width, requested.height, requested.fps, requested.bitrate, route,
                request_.desiredWidth, request_.desiredHeight, request_.desiredFps,
                request_.desiredBitrateKbps);
        }
        if (changed) {
            const auto start = Clock::now();
            drainConversion();
            sender.Wait();
            ResetLossRecovery();
            if (timing) overheadConfigMs += std::chrono::duration<double, std::milli>(Clock::now() - start).count();
        }
        if (!ConfigureVideo(requested)) {
            if (!paired) break;
            std::lock_guard lock(videoSettingsMutex_);
            desktopPairWanted_ = false;
            desktopPairActive_.store(false);
            nextStatus = Clock::time_point{};
            continue;
        }
        desktopPairActive_.store(paired);
        if (changed) {
            effectiveBitrateKbps_.store(profile_.bitrate, std::memory_order_relaxed);
            congestionLevel_.store(0, std::memory_order_relaxed);
            feedbackSeqSeen_ = 0;
            feedbackLossPermille_ = 0;
            feedbackRttMs_ = 0;
            baselineRttMs_ = 0;
            bitrateProbe_.Reset(MobileTransport::NowMillis());
            lastFeedbackMs_ = 0;
            lastCongestionCutMs_ = 0;
            cleanSinceMs_ = 0;
            lastCongestionKbps_ = 0;
            lastCongestionAtMs_ = 0;
            lastProbeTrafficMs_ = 0;
            highRttSevereStreak_ = 0;
            highRttMildStreak_ = 0;
            currentLossPermille_ = 0;
            wanLossEpisodeKbps_ = 0;
            wanLossEpisodePermille_ = 0;
            wanPathLossPermille_ = 0;
            lastFrameIdAtFeedback_ = frameId_.load(std::memory_order_relaxed);
            videoTrafficBytes_.store(0, std::memory_order_relaxed);
        } else {
            UpdateAdaptiveBitrate(requestedProfile_.bitrate);
        }
        if (refresh || changed) {
            if (screenChanged) displayFirstFrameId_ = frameId_ + 1;
            const auto start = Clock::now();
            SendStatus(displayIndex, route, paired);
            if (timing) overheadStatusMs += std::chrono::duration<double, std::milli>(Clock::now() - start).count();
            nextStatus = Clock::now() + std::chrono::seconds(2);
            lastDisplay = displayIndex;
            lastRoute = route;
            lastDesktopPair = paired;
        }

        if (timing) {
            sleepMs += std::chrono::duration<double, std::milli>(loopWake - sleepStart).count();
            overheadMs += std::chrono::duration<double, std::milli>(Clock::now() - loopWake).count();
        }
        const auto interval = std::chrono::duration_cast<Clock::duration>(
            std::chrono::nanoseconds(1'000'000'000 / profile_.fps));
        if (changed || loopWake >= nextFrame + interval) {
            // Behind schedule (or reconfigured): skip the missed slots instead
            // of sleeping a whole extra interval after this frame's work.
            nextFrame = loopWake;
        } else {
            nextFrame += interval;
        }
        const auto& display = pair ? *pair : displays_[displayIndex];
        const bool keyFrame = forceKey_.exchange(false) || changed;
        {
            std::lock_guard lock(capture.mutex);
            if (changed) {
                ++capture.generation;
                // Discard any frame captured with the previous display/route settings.
                lastCaptureSeq = capture.seq;
                capture.consumed = true;
            }
            capture.display = display;
            capture.displays = displays_;
            capture.pair = pair;
            capture.withCursor = withCursor;
            capture.request = true;
        }
        capture.cv.notify_all();
        const auto captureStart = Clock::now();
        bool captured = false;
        uint64_t capturedAt = 0;
        {
            std::unique_lock lock(capture.mutex);
            capture.cv.wait_for(lock, std::chrono::milliseconds(200), [&] {
                return capture.seq > lastCaptureSeq || capture.stop;
            });
            if (capture.seq > lastCaptureSeq) {
                lastCaptureSeq = capture.seq;
                pixels = std::move(capture.frame);
                pairSource = std::move(capture.pairSource);
                capturedAt = capture.capturedAt;
                captured = true;
                capture.consumed = true;
                capture.cv.notify_all();
            }
        }
        const auto captureEnd = Clock::now();
        if (timing) captureWaitMs += std::chrono::duration<double, std::milli>(captureEnd - captureStart).count();

        if (captured) {
            ConvertJob job;
            job.source = std::move(pixels);
            job.display = display;
            job.capturedAt = capturedAt;
            job.paired = paired;
            job.route = route;
            job.codecId = encoder_.CodecId();
            job.forceKey = keyFrame;
            job.slot = nextSlot;
            nextSlot ^= 1;
            {
                std::lock_guard lock(conversionMutex);
                conversionJobs.push_back(std::move(job));
            }
            conversionCv.notify_all();
            ++pendingConversions;
        }
        ConvertResult result;
        bool haveResult = false;
        if (pendingConversions >= 2 || (!captured && pendingConversions >= 1)) {
            std::unique_lock lock(conversionMutex);
            conversionCv.wait(lock, [&] { return !conversionResults.empty() || conversionStop; });
            if (!conversionResults.empty()) {
                result = std::move(conversionResults.front());
                conversionResults.pop_front();
                haveResult = true;
            }
            --pendingConversions;
        }
        const auto encodeStart = Clock::now();
        const bool encodedOk = haveResult && result.ok && encoder_.SendConverted(result.slot, result.forceKey);
        const auto sendEnd = Clock::now();
        if (!captured || (haveResult && !encodedOk)) {
            if (timing) ++timingDrops;
            if (haveResult && result.forceKey) forceKey_.store(true);
            nextStatus = Clock::time_point{};
            if (++captureFailures >= maxCaptureFailures) {
                if (!paired) break;
                std::lock_guard lock(videoSettingsMutex_);
                desktopPairWanted_ = false;
                desktopPairActive_.store(false);
                captureFailures = 0;
            }
        }
        if (!encodedOk) continue;
        if (captured) captureFailures = 0;
        const auto codecId = result.codecId;
        while (const auto* output = encoder_.Receive()) {
            std::unique_ptr<AVPacket, FreePacket> packet(sender.Threaded() ? av_packet_clone(output) : nullptr);
            if (packet) {
                sender.Submit({std::move(packet), result.capturedAt, result.paired, result.route, codecId});
            } else {
                sender.Wait();
                SendFrame(*output, result.capturedAt, result.paired, result.route, codecId);
            }
        }
        if (timing) {
            const auto submitEnd = Clock::now();
            captureMs += std::chrono::duration<double, std::milli>(captureEnd - captureStart).count();
            convertMs += result.convertMs;
            sendMs += std::chrono::duration<double, std::milli>(sendEnd - encodeStart).count();
            submitMs += std::chrono::duration<double, std::milli>(submitEnd - sendEnd).count();
            ++timingFrames;
            if (submitEnd - timingStart >= std::chrono::seconds(2)) {
                const double elapsed = std::chrono::duration<double>(submitEnd - timingStart).count();
                const double frames = timingFrames > 0 ? timingFrames : 1;
                const double all = frames + timingDrops;
                const uint32_t sf = sendFrames_.exchange(0, std::memory_order_relaxed);
                const uint64_t sn = sendNs_.exchange(0, std::memory_order_relaxed);
                const double sendAvgMs = sf ? (sn / 1000000.0) / sf : 0.0;
                const double fecPct = static_cast<double>(fecPercent_.load(std::memory_order_relaxed));
                const uint32_t kf = keyFrameCount_.exchange(0, std::memory_order_relaxed);
                const uint32_t idrReq = idrRequestCount_.exchange(0, std::memory_order_relaxed);
                const uint32_t kfNack = keyNackCount_.exchange(0, std::memory_order_relaxed);
                std::fprintf(stderr,
                    "[host] video timing: fps=%.1f frames=%d drops=%d sleep=%.2fms overhead=%.2fms "
                    "refresh=%.2fms lock=%.2fms config=%.2fms status=%.2fms "
                    "captureWait=%.2fms capture=%.2fms convert=%.2fms encode=%.2fms submit=%.2fms "
                    "sendAvg=%.2fms fec=%.0f%% kf=%u idrReq=%u kfNack=%u "
                    "profile=%dx%d@%d desired=%dx%d@%d route=%d\n",
                    timingFrames / elapsed, timingFrames, timingDrops, sleepMs / all, overheadMs / all,
                    overheadRefreshMs / all, overheadLockMs / all, overheadConfigMs / all, overheadStatusMs / all,
                    captureWaitMs / all, captureMs / frames, convertMs / frames, sendMs / frames,
                    submitMs / frames, sendAvgMs, fecPct, kf, idrReq, kfNack,
                    profile_.width, profile_.height, profile_.fps,
                    request_.desiredWidth, request_.desiredHeight, request_.desiredFps, route);
                proto::ClientVideoStatsPayload clientStats{};
                const int published = clientVideoStatsPublished_.load(std::memory_order_acquire);
                const bool clientStatsSeen = published >= 0;
                if (clientStatsSeen) clientStats = clientVideoStatsSlots_[published];
                if (clientStatsSeen) {
                    const uint32_t dRx = clientStats.receivedFrames - lastClientStats_.receivedFrames;
                    const uint32_t dDec = clientStats.decodedFrames - lastClientStats_.decodedFrames;
                    const uint32_t dRend = clientStats.renderedFrames - lastClientStats_.renderedFrames;
                    const uint32_t dDrop = clientStats.droppedFrames - lastClientStats_.droppedFrames;
                    std::fprintf(stderr,
                        "[host] client osd: seq=%u fps=%.1f bitrateMbps=%.2f decMs=%.2f rttMs=%u "
                        "loss=%.2f%% rx=%u dRx=%u dec=%u dDec=%u rend=%u dRend=%u drop=%u dDrop=%u "
                        "stale=%u qdrop=%u gdrop=%u dfail=%u pktsRx=%llu pktsLost=%llu "
                        "route=%d localPort=%d res=%dx%d native=%dx%d display=%d "
                        "mouse=%d vmouse=%d hdr=%d yuv444=%d linkSilentMs=%d "
                        "codec=%.*s decoder=%.*s peer=%.*s local=%.*s\n",
                        clientStats.sequence, clientStats.fps, clientStats.bitrateMbps,
                        clientStats.decodeLatencyMs, clientStats.rttMs, clientStats.packetLossPercent,
                        clientStats.receivedFrames, dRx, clientStats.decodedFrames, dDec,
                        clientStats.renderedFrames, dRend, clientStats.droppedFrames, dDrop,
                        clientStats.stalePurgeDroppedFrames, clientStats.queueDroppedFrames,
                        clientStats.gateDroppedFrames, clientStats.decodeFailures,
                        static_cast<unsigned long long>(clientStats.receivedPackets),
                        static_cast<unsigned long long>(clientStats.lostPackets),
                        clientStats.transportRoute, clientStats.localPort,
                        clientStats.videoWidth, clientStats.videoHeight,
                        clientStats.nativeWidth, clientStats.nativeHeight,
                        clientStats.activeDisplayIndex, clientStats.mouseMode,
                        clientStats.virtualMouseEngaged, clientStats.enableHdr,
                        clientStats.enableYuv444, clientStats.linkSilentMs,
                        static_cast<int>(sizeof(clientStats.codecName)), clientStats.codecName,
                        static_cast<int>(sizeof(clientStats.decoderName)), clientStats.decoderName,
                        static_cast<int>(sizeof(clientStats.peerEndpoint)), clientStats.peerEndpoint,
                        static_cast<int>(sizeof(clientStats.localEndpoint)), clientStats.localEndpoint);
                    lastClientStats_ = clientStats;
                }
                timingStart = submitEnd;
                timingFrames = 0;
                captureMs = convertMs = sendMs = submitMs = 0;
                sleepMs = overheadMs = captureWaitMs = 0;
                overheadRefreshMs = overheadLockMs = overheadConfigMs = overheadStatusMs = 0;
                timingDrops = 0;
            }
        }
    }
    {
        std::lock_guard lock(conversionMutex);
        conversionStop = true;
    }
    conversionCv.notify_all();
    convertThread.join();
    {
        std::lock_guard lock(capture.mutex);
        capture.stop = true;
    }
    capture.cv.notify_all();
    captureThread.join();
    sender.Wait();
    if (!Stopping()) status.store(-2);
    stop_.store(true);
}

void Host::ResetLossRecovery() {
    videoFec_.Reset();
    {
        std::lock_guard<std::mutex> lock(wanPacerMutex_);
        wanPacer_.nextSendUs = 0;
    }
    std::lock_guard lock(keyNackMutex_);
    frameCache_.clear();
    pendingKeyNacks_.clear();
}

void Host::PaceWanPacket(size_t appPayloadBytes, uint64_t paceRateKbps, bool ipv6) {
    const uint64_t ipUdpBytes = ipv6 ? 48ULL : 28ULL;
    const uint64_t wireBytes = appPayloadBytes + sizeof(proto::EncryptedFrameHeader) + ipUdpBytes;
    // The sender thread and the receive thread (NACK retransmits) both pace
    // through this pacer. Reserve the send slot under the lock, but sleep
    // outside it so a waiting thread cannot stall the other one.
    uint64_t ready;
    const uint64_t nowUs = MobileTransport::NowMicros();
    {
        std::lock_guard<std::mutex> lock(wanPacerMutex_);
        ready = wanPacer_.ReadyAt(nowUs);
        wanPacer_.ScheduleNext(ready, wireBytes, paceRateKbps);
    }
    if (ready > nowUs)
        std::this_thread::sleep_for(std::chrono::microseconds(ready - nowUs));
}

// Client Ping telemetry (loss/RTT) drives the bitrate controller. The policy
// mirrors the Windows host: WAN P2P holds the bitrate on 2-10% loss, only
// cuts on >10% loss or sustained RTT growth, applies a cooldown between cuts,
// and uses VideoBitrateProbe for verified, rollback-safe recovery. Loss is
// taken from the client's downstream feedback only; the sparse client->host
// packet loss measured locally is too noisy and was causing oscillation.
void Host::UpdateAdaptiveBitrate(int baseBitrateKbps) {
    if (baseBitrateKbps <= 0) return;
    const uint64_t now = MobileTransport::NowMillis();
    const int route = transport.GetRoute();
    const bool relay = route == static_cast<int>(TransportRoute::CloudRelay);
    const bool lan = route == static_cast<int>(TransportRoute::LanIPv4);
    const bool wanP2p = !relay && !lan;
    const int floor = std::min(baseBitrateKbps, relay ? 500 :
        (lan ? std::clamp(baseBitrateKbps / 8, 2000, 6000) : video::kWanMinBitrateKbps));

    if (lastFeedbackMs_ && now - lastFeedbackMs_ >= 1300ULL) cleanSinceMs_ = 0;
    bitrateProbe_.CheckTimeout(now);

    const uint32_t seq = clientFeedbackSeq_.load(std::memory_order_acquire);
    if (seq == feedbackSeqSeen_) return;
    feedbackSeqSeen_ = seq;
    lastFeedbackMs_ = now;

    const uint32_t rttMs = clientFeedbackRttMs_.load(std::memory_order_relaxed);
    const uint32_t lossPermille = clientFeedbackLossPermille_.load(std::memory_order_relaxed);
    feedbackRttMs_ = rttMs;
    feedbackLossPermille_ = lossPermille;
    currentLossPermille_ = lossPermille;
    const uint32_t frameId = frameId_.load(std::memory_order_relaxed);
    const bool hadUpdates = frameId != lastFrameIdAtFeedback_;
    lastFrameIdAtFeedback_ = frameId;
    const uint64_t trafficBytes = videoTrafficBytes_.exchange(0, std::memory_order_relaxed);
    const uint64_t trafficElapsedMs = lastProbeTrafficMs_ ? (now - lastProbeTrafficMs_) : 0;
    const int offeredVideoKbps = (rttMs && trafficElapsedMs)
        ? static_cast<int>(trafficBytes * 8 / std::max<uint64_t>(1, trafficElapsedMs)) : 0;
    lastProbeTrafficMs_ = now;

    int current = effectiveBitrateKbps_.load(std::memory_order_relaxed);
    if (current <= 0) current = baseBitrateKbps;

    if (rttMs > 0) {
        if (baselineRttMs_ == 0 || rttMs < baselineRttMs_) baselineRttMs_ = rttMs;
        else if (lossPermille == 0 && rttMs < baselineRttMs_ + 20U)
            baselineRttMs_ = (baselineRttMs_ * 15U + rttMs) / 16U;
    }
    const bool severeRttSample =
        (rttMs >= 240U && baselineRttMs_ < 120U) ||
        (baselineRttMs_ > 0 && rttMs >= baselineRttMs_ + 180U);
    const bool mildRttSample = severeRttSample ||
        (rttMs >= 110U && baselineRttMs_ > 0 && rttMs >= baselineRttMs_ + 80U);
    const bool delayCanIndicateCongestion = lossPermille >= 20U || offeredVideoKbps >= current / 3;
    if (rttMs) {
        highRttSevereStreak_ = delayCanIndicateCongestion && severeRttSample ? highRttSevereStreak_ + 1 : 0;
        highRttMildStreak_ = delayCanIndicateCongestion && mildRttSample ? highRttMildStreak_ + 1 : 0;
    }

    // WAN P2P follows GCC: loss that stays high after the bitrate already
    // dropped 30% is path loss; subtract it before evaluating the bands.
    uint32_t wanLossPermille = lossPermille;
    if (wanP2p) {
        if (lossPermille > 100U) {
            if (wanLossEpisodeKbps_ == 0) {
                wanLossEpisodeKbps_ = static_cast<uint32_t>(current);
                wanLossEpisodePermille_ = lossPermille;
            } else if (!mildRttSample && current * 10 <= static_cast<int>(wanLossEpisodeKbps_) * 7 &&
                       lossPermille * 10U >= wanLossEpisodePermille_ * 7U) {
                wanPathLossPermille_ = std::max(wanPathLossPermille_,
                                                std::min(lossPermille, wanLossEpisodePermille_));
                wanLossEpisodeKbps_ = 0;
                std::fprintf(stderr,
                    "[host] adaptive: WAN loss did not respond to bitrate cuts; treating %.1f%% as path loss\n",
                    wanPathLossPermille_ / 10.0);
            }
        } else if (lossPermille < 20U) {
            wanLossEpisodeKbps_ = 0;
        }
        if (wanPathLossPermille_ > lossPermille)
            wanPathLossPermille_ -= std::min(wanPathLossPermille_ - lossPermille, 2U);
        wanLossPermille = lossPermille > wanPathLossPermille_ ? lossPermille - wanPathLossPermille_ : 0U;
    }

    const bool wanDelaySevere = highRttSevereStreak_ >= 3U;
    const bool wanDelayMild = highRttMildStreak_ >= 3U ||
                              (highRttMildStreak_ >= 2U && wanLossPermille >= 20U);
    const bool fecOn = !relay && (transport.GetPeerCaps() & proto::kPeerCapVideoFec) != 0;

    const bool severeCongestion = relay ? (lossPermille >= 25U || rttMs >= 750U)
        : wanP2p ? (wanDelaySevere || wanLossPermille > 100U)
        : (fecOn ? ((lossPermille >= 100U) ||
                    (lossPermille >= 30U && highRttMildStreak_ >= 2U) ||
                    (highRttSevereStreak_ >= 3U))
                 : ((lossPermille >= 25U) || (highRttSevereStreak_ >= 3U)));
    const bool mildCongestion = !severeCongestion &&
        (relay ? (lossPermille >= 6U)
         : wanP2p ? (wanDelayMild || wanLossPermille >= 20U)
         : (fecOn ? ((lossPermille >= 50U) ||
                     (lossPermille >= 15U && highRttMildStreak_ >= 1U) ||
                     (highRttMildStreak_ >= 3U))
                  : ((lossPermille >= 6U) || (highRttMildStreak_ >= 3U))));

    int next = current;
    int level = 0;
    if (severeCongestion) {
        const int rollback = bitrateProbe_.Interrupt(now, current);
        cleanSinceMs_ = 0;
        level = 2;
        // Remember the highest rate that triggered this congestion episode,
        // not the progressively cut values. Otherwise the soft ceiling ends up
        // pinned to the already-reduced rate and loses its meaning.
        if (lastCongestionKbps_ == 0 || current > lastCongestionKbps_) {
            lastCongestionKbps_ = current;
            lastCongestionAtMs_ = now;
        }
        const bool wanLossCut = wanP2p && !wanDelaySevere;
        const uint64_t severeCutGapMs = wanLossCut ? 1000ULL : 800ULL;
        if (lastCongestionCutMs_ == 0 || now - lastCongestionCutMs_ >= severeCutGapMs) {
            lastCongestionCutMs_ = now;
            const int32_t lossCutPermille = static_cast<int32_t>(wanLossPermille / 2U);
            const int cutKbps = relay ? std::max(floor, current * 65 / 100)
                : !wanP2p ? std::max(floor, current * 65 / 100)
                : (wanLossCut ? std::max(video::kWanMinBitrateKbps,
                                         current * (1000 - lossCutPermille) / 1000)
                              : video::DecreaseWanBitrateKbps(current, 70));
            const int candidate = std::min(rollback, cutKbps);
            if (candidate < current) {
                bitrateProbe_.Cut(now);
                next = candidate;
            }
        }
        if (rollback < next) next = rollback;
    } else if (mildCongestion) {
        const int rollback = bitrateProbe_.Interrupt(now, current);
        cleanSinceMs_ = 0;
        level = 1;
        if (lastCongestionKbps_ == 0 || current > lastCongestionKbps_) {
            lastCongestionKbps_ = current;
            lastCongestionAtMs_ = now;
        }
        // On WAN, 2-10% loss without queue growth only holds the bitrate.
        const bool mildCuts = relay ? true : wanDelayMild || (!wanP2p && lossPermille >= 20U);
        if (mildCuts && (lastCongestionCutMs_ == 0 || now - lastCongestionCutMs_ >= 1200ULL)) {
            lastCongestionCutMs_ = now;
            const int cutKbps = relay ? std::max(floor, current * 85 / 100)
                : wanP2p ? std::max(video::kWanMinBitrateKbps, current * 85 / 100)
                : std::max(floor, current * 82 / 100);
            const int candidate = std::min(rollback, cutKbps);
            if (candidate < current) {
                bitrateProbe_.Cut(now);
                next = candidate;
            }
        }
        if (rollback < next) next = rollback;
    } else {
        if (!rttMs || (wanP2p && wanLossPermille >= 20U)) cleanSinceMs_ = 0;
        else if (cleanSinceMs_ == 0) cleanSinceMs_ = now;
        if (cleanSinceMs_ && now - cleanSinceMs_ >= 500) level = 0;
        const uint32_t probeLoss = wanP2p ? wanLossPermille : lossPermille;
        const auto path = relay ? video::BitrateProbePath::Relay :
            (lan ? video::BitrateProbePath::Lan : video::BitrateProbePath::Wan);
        int probeCeiling = baseBitrateKbps;
        // After a congestion episode, do not probe straight back to the rate
        // that just failed. Hold just below it for a while; the path has to
        // stay clean before we are allowed to push higher. This applies at
        // 60fps too: on a lossy WAN the probe/cut oscillation itself causes
        // client decode stalls and queue drops.
        // Keep the cap while the path still reports loss: a fixed window
        // expires between severe episodes and lets the probe jump back into
        // the same lossy rate, restarting the cut/probe oscillation.
        const bool lossStillPresent = lossPermille >= 50U;
        if (wanP2p && lastCongestionKbps_ > 0 &&
            (now - lastCongestionAtMs_ < 120000ULL || lossStillPresent)) {
            probeCeiling = (std::min)(probeCeiling, lastCongestionKbps_ * 85 / 100);
        }
        next = bitrateProbe_.Observe(now, rttMs, probeLoss, offeredVideoKbps,
            current, current, probeCeiling, false, false, path,
            request_.desiredFps > 60 && hadUpdates);
    }

    if (next != current) {
        effectiveBitrateKbps_.store(next, std::memory_order_relaxed);
        profile_.bitrate = next;
        encoder_.UpdateBitrate(next);
        std::fprintf(stderr,
            "[host] adaptive bitrate: %d -> %d (%s) loss=%.1f%% pathLoss=%.1f%% rtt=%ums base=%ums cong=%d route=%d\n",
            current, next, severeCongestion ? "severe" : (mildCongestion ? "mild" : "probe"),
            lossPermille / 10.0, wanPathLossPermille_ / 10.0, rttMs, baselineRttMs_, level, route);
    }
    congestionLevel_.store(level, std::memory_order_relaxed);
}

// Re-send chunks of recently sent frames that the client reported missing
// (VideoKeyChunkNack) instead of forcing a new IDR for every lost fragment.
void Host::ServeKeyNacks(int route) {
    if (route == static_cast<int>(TransportRoute::CloudRelay)) {
        std::lock_guard lock(keyNackMutex_);
        pendingKeyNacks_.clear();
        return;
    }
    std::deque<PendingKeyNackRequest> nacks;
    std::vector<CachedKeyFrame> frames;
    {
        std::lock_guard lock(keyNackMutex_);
        if (pendingKeyNacks_.empty() || frameCache_.empty()) {
            pendingKeyNacks_.clear();
            return;
        }
        nacks.swap(pendingKeyNacks_);
        // Only copy the few frames actually requested, and share their payload
        // via shared_ptr instead of deep-copying the entire frame cache.
        frames.reserve((std::min)(nacks.size(), size_t{8}));
        for (const auto& req : nacks) {
            auto it = std::find_if(frameCache_.begin(), frameCache_.end(),
                [&](const CachedKeyFrame& f) { return f.frameId == req.frameId; });
            if (it != frameCache_.end() && it->data && !it->data->empty())
                frames.push_back(*it);
        }
    }
    const bool lan = route == static_cast<int>(TransportRoute::LanIPv4);
    const bool ipv6 = route == static_cast<int>(TransportRoute::PublicIPv6);
    const int cong = congestionLevel_.load(std::memory_order_relaxed);
    const uint32_t maxPerPass = lan ? 64U : (cong >= 2 ? 20U : 32U);
    const uint64_t bitrate = effectiveBitrateKbps_.load(std::memory_order_relaxed);
    const uint64_t rateKbps = std::max<uint64_t>(video::WanPacingRateKbps(bitrate, cong), bitrate);
    const bool pace = !lan;
    std::vector<uint8_t> seen;
    std::vector<std::pair<uint32_t, uint32_t>> retxByFrame;
    uint32_t retx = 0;
    for (const auto& req : nacks) {
        auto it = std::find_if(frames.begin(), frames.end(),
            [&](const CachedKeyFrame& f) { return f.frameId == req.frameId; });
        if (it == frames.end() || it->totalChunks == 0) continue;
        const CachedKeyFrame& frame = *it;
        seen.assign(frame.totalChunks, 0);
        uint32_t frameRetx = 0;
        for (uint16_t ci : req.chunkIndices) {
            if (retx >= maxPerPass) break;
            if (frame.totalRetransmittedChunks + frameRetx >= 256U) break;
            if (ci >= frame.totalChunks || seen[ci]) continue;
            seen[ci] = 1;
            const size_t offset = static_cast<size_t>(ci) * frame.maxChunkPayload;
            if (offset >= frame.data->size()) continue;
            const size_t len = std::min(frame.maxChunkPayload, frame.data->size() - offset);
            auto& packet = videoPacket_;
            packet.resize(sizeof(proto::VideoChunkHeader) + len);
            auto* hdr = reinterpret_cast<proto::VideoChunkHeader*>(packet.data());
            std::memset(hdr, 0, sizeof(*hdr));
            hdr->frameId = frame.frameId;
            hdr->chunkIndex = ci;
            hdr->totalChunks = frame.totalChunks;
            hdr->codecId = frame.codecId;
            hdr->isKeyFrame = frame.isKeyFrame ? 1 : 0;
            hdr->width = frame.width;
            hdr->height = frame.height;
            hdr->colorFlags = frame.colorFlags;
            hdr->captureTimeUs = frame.captureTimeUs;
            std::memcpy(packet.data() + sizeof(*hdr), frame.data->data() + offset, len);
            if (pace) PaceWanPacket(sizeof(proto::VideoChunkHeader) + len, rateKbps, ipv6);
            if (!transport.SendEncrypted(Type::VideoChunk, packet.data(), sizeof(*hdr) + len)) break;
            ++retx;
            ++frameRetx;
        }
        if (frameRetx > 0) retxByFrame.emplace_back(frame.frameId, frameRetx);
        if (retx >= maxPerPass) break;
    }
    if (!retxByFrame.empty()) {
        std::lock_guard lock(keyNackMutex_);
        for (const auto& [frameId, n] : retxByFrame) {
            for (auto& f : frameCache_) {
                if (f.frameId == frameId) {
                    f.totalRetransmittedChunks += n;
                    break;
                }
            }
        }
    }
}

void Host::SendFrame(const AVPacket& source, uint64_t capturedAt, bool desktopPair, int route, uint8_t codecId) {
    struct SendTimer {
        Host* host;
        std::chrono::steady_clock::time_point start;
        ~SendTimer() {
            host->sendNs_.fetch_add(static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::steady_clock::now() - start).count()), std::memory_order_relaxed);
            host->sendFrames_.fetch_add(1, std::memory_order_relaxed);
        }
    } sendTimer{this, std::chrono::steady_clock::now()};
    if (source.size <= 0 || source.size > 4 * 1024 * 1024) return;
    if (transport.GetRoute() != route) { forceKey_.store(true); return; }
    ServeKeyNacks(route);
    const bool relay = route == static_cast<int>(TransportRoute::CloudRelay);
    const bool lan = route == static_cast<int>(TransportRoute::LanIPv4);
    const bool ipv6 = route == static_cast<int>(TransportRoute::PublicIPv6);
    size_t chunk = relay ? proto::kMaxRelayVideoChunkPayload :
        (lan ? proto::kMaxLanVideoChunkPayload : proto::kMaxWanVideoChunkPayload);
    if (!relay && limits_.mtu) {
        constexpr size_t overhead = sizeof(proto::EncryptedFrameHeader) + sizeof(proto::VideoChunkHeader) + 48;
        chunk = std::min(chunk, std::clamp<size_t>(std::max(0, limits_.mtu), 1000, 1280) - overhead);
    }
    const size_t count = (source.size + chunk - 1) / chunk;
    if (count > (relay ? 96 : 8192)) { forceKey_.store(true); return; }
    const int cong = congestionLevel_.load(std::memory_order_relaxed);
    const uint32_t lossPermille = clientFeedbackLossPermille_.load(std::memory_order_relaxed);
    const bool keyFrame = (source.flags & AV_PKT_FLAG_KEY) != 0;
    if (keyFrame) keyFrameCount_.fetch_add(1, std::memory_order_relaxed);
    const bool clientSupportsFec = (transport.GetPeerCaps() & proto::kPeerCapVideoFec) != 0;
    const bool useFec = !relay && clientSupportsFec;
    if (useFec) {
        const auto protection = videoFec_.Select(MobileTransport::NowMillis(), lan, lossPermille, keyFrame,
                                                 cong, count);
        fecPlan_.Build(source.data, static_cast<size_t>(source.size), count, protection);
    } else {
        fecPlan_.Clear();
    }
    const size_t parityTotal = fecPlan_.parityTotal;
    fecPercent_.store(count ? static_cast<uint32_t>(parityTotal * 100 / count) : 0,
                      std::memory_order_relaxed);
    const size_t maxChunkPayload = parityTotal ? fecPlan_.shardBytes : chunk;
    const uint32_t frameId = ++frameId_;
    auto& packet = videoPacket_;
    packet.resize(sizeof(proto::VideoChunkHeader) + maxChunkPayload);
    auto* header = reinterpret_cast<proto::VideoChunkHeader*>(packet.data());
    std::memset(header, 0, sizeof(*header));
    header->frameId = frameId;
    header->totalChunks = static_cast<uint16_t>(count);
    header->width = profile_.width;
    header->height = profile_.height;
    header->codecId = codecId;
    if (desktopPair) header->colorFlags = proto::kVideoFlagDesktopPair;
    header->isKeyFrame = keyFrame ? 1 : 0;
    header->captureTimeUs = capturedAt;
    if (!relay) {
        std::lock_guard lock(keyNackMutex_);
        CachedKeyFrame cached;
        cached.frameId = frameId;
        cached.isKeyFrame = keyFrame;
        cached.codecId = codecId;
        cached.width = profile_.width;
        cached.height = profile_.height;
        cached.colorFlags = header->colorFlags;
        cached.captureTimeUs = capturedAt;
        cached.sentMs = MobileTransport::NowMillis();
        cached.maxChunkPayload = maxChunkPayload;
        cached.totalChunks = static_cast<uint16_t>(count);
        cached.totalRetransmittedChunks = 0;
        // Whole-frame resend can be requested even for a tiny single-chunk
        // frame, so cache payload for every frame.
        cached.data = std::make_shared<const std::vector<uint8_t>>(source.data, source.data + source.size);
        frameCache_.push_back(std::move(cached));
        const uint64_t cacheNowMs = MobileTransport::NowMillis();
        size_t cachedBytes = 0;
        for (const auto& entry : frameCache_) cachedBytes += entry.data->size();
        constexpr size_t kMaxCachedBytes = 48ULL * 1024 * 1024;
        while (!frameCache_.empty() &&
               (frameCache_.size() > 1024 || cachedBytes > kMaxCachedBytes ||
                (cacheNowMs > frameCache_.front().sentMs &&
                 cacheNowMs - frameCache_.front().sentMs > 6500))) {
            cachedBytes -= frameCache_.front().data->size();
            frameCache_.pop_front();
        }
    }
    const int bitrateKbps = effectiveBitrateKbps_.load(std::memory_order_relaxed);
    const video::InitialLanFramePacer startup(lan, frameId, keyFrame, source.size, count);
    const bool paceWan = !lan && (!relay || (count > 1 && bitrateKbps >= 3000));
    uint64_t wanRateKbps = relay ? std::max<uint64_t>(6000, static_cast<uint64_t>(bitrateKbps) * 2)
                                 : video::WanPacingRateKbps(bitrateKbps, cong);
    if (!lan) {
        // Pace at the rate the wire actually needs. The raw video bitrate
        // excludes FEC parity and per-packet headers, so pacing at 1x bitrate
        // made the sender slower than the encoder whenever FEC was active and
        // filled the queue, which stalled the capture/encode loop.
        const size_t overhead = sizeof(proto::EncryptedFrameHeader) + (ipv6 ? 48 : 28);
        const size_t wireBytes = static_cast<size_t>(source.size) +
            parityTotal * fecPlan_.shardBytes +
            count * (sizeof(proto::VideoChunkHeader) + overhead) +
            parityTotal * (sizeof(proto::VideoFecHeader) + overhead);
        const uint64_t wireRateKbps = static_cast<uint64_t>(bitrateKbps) * wireBytes * 105 /
            (100 * std::max<size_t>(1, static_cast<size_t>(source.size)));
        wanRateKbps = std::max(wanRateKbps, wireRateKbps);
    }
    if (!lan && keyFrame) {
        // Key frames are several times larger than P frames. Allow them a
        // short burst rate so the capture/encode loop is not stalled behind
        // the WAN pacer for the full key frame duration.
        wanRateKbps = std::max<uint64_t>(wanRateKbps, static_cast<uint64_t>(bitrateKbps) * 4);
    }
    // Send FEC parity interleaved with its data block instead of appending all
    // parity after all data. A burst loss then hits a data shard and its
    // parity at different times, so the parity still arrives while the client
    // is repairing that block. This matters most for large key frames on a
    // lossy path, where the old data-then-parity layout let one burst wipe out
    // a whole block together with its recovery shards.
    size_t parityBase = 0;
    size_t blockIdx = 0;
    auto sendParityBlock = [&](const video::VideoFecPlan::Block& blk, size_t base) {
        for (uint8_t j = 0; j < blk.parityCount && base + j < parityTotal; ++j) {
            if (Stopping()) return;
            if (transport.GetRoute() != route) { forceKey_.store(true); return; }
            const size_t shardBytes = fecPlan_.shardBytes;
            if (paceWan) PaceWanPacket(sizeof(proto::VideoFecHeader) + shardBytes, wanRateKbps, ipv6);
            auto& fecPacket = fecPacket_;
            fecPacket.resize(sizeof(proto::VideoFecHeader) + shardBytes);
            auto* fh = reinterpret_cast<proto::VideoFecHeader*>(fecPacket.data());
            std::memset(fh, 0, sizeof(*fh));
            fh->frameId = frameId;
            fh->totalChunks = static_cast<uint16_t>(count);
            fh->blockStart = blk.start;
            fh->blockDataCount = blk.dataCount;
            fh->blockParityCount = blk.parityCount;
            fh->parityIndex = j;
            fh->codecId = codecId;
            fh->isKeyFrame = keyFrame ? 1 : 0;
            fh->colorFlags = header->colorFlags;
            fh->width = profile_.width;
            fh->height = profile_.height;
            fh->shardBytes = static_cast<uint16_t>(shardBytes);
            fh->frameBytes = static_cast<uint32_t>(source.size);
            fh->captureTimeUs = capturedAt;
            std::memcpy(fecPacket.data() + sizeof(*fh), fecPlan_.parity.data() + (base + j) * shardBytes, shardBytes);
            transport.SendEncrypted(Type::VideoFecChunk, fecPacket.data(), sizeof(*fh) + shardBytes);
        }
    };
    for (size_t i = 0; i < count; ++i) {
        startup.Wait(i);
        if (Stopping()) return;
        if (transport.GetRoute() != route) { forceKey_.store(true); return; }
        header->chunkIndex = static_cast<uint16_t>(i);
        const size_t offset = i * maxChunkPayload;
        const auto bytes = std::min(maxChunkPayload, static_cast<size_t>(source.size) - offset);
        if (paceWan) PaceWanPacket(sizeof(proto::VideoChunkHeader) + bytes, wanRateKbps, ipv6);
        std::memcpy(packet.data() + sizeof(*header), source.data + offset, bytes);
        if (!transport.SendEncrypted(Type::VideoChunk, packet.data(), sizeof(*header) + bytes)) {
            if (header->isKeyFrame) forceKey_.store(true);
            return;
        }
        // After the last data shard of a block, send that block's parity now.
        while (blockIdx < fecPlan_.blocks.size()) {
            const auto& blk = fecPlan_.blocks[blockIdx];
            const size_t lastData = static_cast<size_t>(blk.start) + blk.dataCount - 1;
            if (lastData != i) break;
            sendParityBlock(blk, parityBase);
            parityBase += blk.parityCount;
            ++blockIdx;
        }
    }
    // Flush any remaining parity (e.g. if a block's last data shard was beyond
    // the sent range) to keep the byte accounting exact.
    for (; blockIdx < fecPlan_.blocks.size(); ++blockIdx) {
        sendParityBlock(fecPlan_.blocks[blockIdx], parityBase);
        parityBase += fecPlan_.blocks[blockIdx].parityCount;
    }
    videoTrafficBytes_.fetch_add(static_cast<uint64_t>(source.size) +
        static_cast<uint64_t>(parityTotal) * fecPlan_.shardBytes, std::memory_order_relaxed);
    int32_t starting = 0;
    status.compare_exchange_strong(starting, 1);
}

void Host::SendStatus(int displayIndex, int route, bool desktopPair) {
    const auto& screen = displays_[displayIndex];
    std::ostringstream json;
    json << std::boolalpha << R"({"platform":"linux","inputAllowed":)" << !viewOnly
         << R"(,"displayFirstFrameId":)" << displayFirstFrameId_
         << R"(,"activeDisplayIndex":)" << displayIndex << R"(,"nativeWidth":)" << screen.width
         << R"(,"nativeHeight":)" << screen.height << R"(,"streamWidth":)" << profile_.width
         << R"(,"streamHeight":)" << profile_.height << R"(,"fps":)" << profile_.fps
         << R"(,"transportRoute":)" << route << R"(,"bitrateKbps":)" << profile_.bitrate
         << R"(,"micPlayback":)" << !viewOnly;
    const bool pairAvailable = DesktopPair(displays_).has_value();
    {
        std::lock_guard lock(videoSettingsMutex_);
        json << R"(,"desktopPair":{"available":)" << pairAvailable << R"(,"active":)" << desktopPair
             << R"(,"requestId":)" << desktopPairRequest_ << '}';
    }
    json << R"(,"displays":[)";
    int left = 0;
    bool first = true;
    for (size_t i = 0; i < displays_.size(); ++i) {
        const auto& display = displays_[i];
        if (!display.Ready()) continue;
        if (!first) json << ',';
        first = false;
        json << R"({"index":)" << i << R"(,"width":)" << display.width << R"(,"height":)"
             << display.height << R"(,"refreshRate":60,"isPrimary":)" << display.primary;
        if (pairAvailable) json << R"(,"left":)" << left << R"(,"top":0)";
        json << '}';
        if (pairAvailable) left += display.width;
    }
    json << "]}";
    const auto text = json.str();
    std::vector<uint8_t> packet(sizeof(proto::AppPacketHeader) + text.size());
    std::memcpy(packet.data() + sizeof(proto::AppPacketHeader), text.data(), text.size());
    transport.SendEncrypted(Type::HostStatusJson, packet.data(), packet.size());
}

template<typename T>
const T* Packet(const std::vector<uint8_t>& packet) {
    return packet.size() == sizeof(T) ? reinterpret_cast<const T*>(packet.data()) : nullptr;
}

void Host::Process(const std::vector<uint8_t>& packet, uint64_t wireSequence) {
    if (packet.size() < sizeof(proto::AppPacketHeader)) return;
    const auto type = static_cast<Type>(packet[0]);
    const auto position = videoControls_.Observe(*reinterpret_cast<const proto::AppPacketHeader*>(packet.data()));
    switch (type) {
    case Type::AuthRequest:
        if (const auto* retry = Packet<proto::AuthRequestPayload>(packet);
            retry && mbedtls_ct_memcmp(retry->authTag, request_.authTag, sizeof(request_.authTag)) == 0)
            ReplyAuth(transport, 0, "Authenticated");
        return;
    case Type::Disconnect:
        if (const auto* header = Packet<proto::AppPacketHeader>(packet);
            header && header->flags == osmium::recovery::interruptedFlag) status.store(-3);
        stop_.store(true);
        return;
    case Type::Ping:
        if (const auto* ping = Packet<proto::PingPongPayload>(packet)) {
            auto pong = *ping;
            if ((pong.hdr.flags & proto::kPingFlagHasTelemetry) != 0) {
                const uint32_t rttMs = pong.hdr.reserved;
                const uint32_t lossPermille =
                    ((pong.hdr.flags >> 1) & proto::kPingMaxLossSteps) * proto::kPingLossStepPermille;
                if (rttMs > 0) transport.RecordRttMs(rttMs);
                const bool lan = transport.GetRoute() == static_cast<int>(TransportRoute::LanIPv4);
                videoFec_.Observe(MobileTransport::NowMillis(), lan, rttMs, lossPermille);
                clientFeedbackRttMs_.store(rttMs, std::memory_order_relaxed);
                clientFeedbackLossPermille_.store(lossPermille, std::memory_order_relaxed);
                clientFeedbackSeq_.fetch_add(1, std::memory_order_release);
            }
            pong.hdr.flags = osmium::recovery::progressFlag;
            pong.hdr.reserved = osmium::recovery::Progress(frameId_.load(), audioSequence_.load());
            pong.hostTimeUs = MobileTransport::NowMicros();
            transport.SendEncrypted(Type::Pong, &pong, sizeof(pong));
        }
        return;
    case Type::ControlSwitchDisplay:
        if (const auto* change = Packet<proto::ControlSwitchDisplayPayload>(packet);
            change && change->displayIndex >= 0 && videoControls_.AcceptDisplay(position)) {
            {
                std::lock_guard lock(videoSettingsMutex_);
                if (change->displayIndex == displayIndex_ ||
                    static_cast<size_t>(change->displayIndex) >= displays_.size() ||
                    !displays_[change->displayIndex].Ready()) return;
                displayIndex_ = change->displayIndex;
            }
            pendingMouseMove_.reset();
            desktop_->ReleaseInput();
            forceKey_.store(true);
        }
        return;
    case Type::ControlDesktopPair:
        if (const auto* change = Packet<proto::ControlDesktopPairPayload>(packet);
            change && change->requestId != 0 && change->enabled <= 1) {
            std::lock_guard lock(videoSettingsMutex_);
            if (static_cast<int32_t>(change->requestId - desktopPairRequest_) > 0) {
                desktopPairRequest_ = change->requestId;
                desktopPairWanted_ = change->enabled != 0 && DesktopPair(displays_).has_value();
                pendingMouseMove_.reset();
                forceKey_.store(true);
            }
        }
        return;
    case Type::ControlVideoParams:
        if (const auto* change = Packet<proto::ControlVideoParamsPayload>(packet)) {
            std::lock_guard lock(videoSettingsMutex_);
            videoControls_.Apply(position, *change, request_);
        }
        return;
    case Type::VideoIdrRequest:
        if (const auto now = MobileTransport::NowMillis(); now - lastKeyRequest_ >= 250) {
            lastKeyRequest_ = now;
            idrRequestCount_.fetch_add(1, std::memory_order_relaxed);
            forceKey_.store(true);
        }
        return;
    case Type::VideoKeyChunkNack: {
        bool queued = false;
        bool hasFrameId = false;
        uint32_t rejectedFrameId = 0;
        if (packet.size() >= proto::kVideoKeyChunkNackHeaderSize) {
            const auto* nack = reinterpret_cast<const proto::VideoKeyChunkNackPayload*>(packet.data());
            hasFrameId = true;
            rejectedFrameId = nack->frameId;
            const uint16_t count = std::min<uint16_t>(nack->missingCount, proto::kMaxNackChunksPerPacket);
            const size_t expected =
                proto::kVideoKeyChunkNackHeaderSize + static_cast<size_t>(count) * sizeof(uint16_t);
            if (count > 0 && packet.size() >= expected) {
                PendingKeyNackRequest req;
                req.frameId = nack->frameId;
                req.chunkIndices.assign(nack->missingIndices, nack->missingIndices + count);
                std::lock_guard lock(keyNackMutex_);
                const bool cached = std::any_of(frameCache_.begin(), frameCache_.end(),
                    [&](const CachedKeyFrame& f) {
                        return f.frameId == req.frameId && f.totalChunks == nack->totalChunks &&
                               f.data && !f.data->empty();
                    });
                if (cached) {
                    if (pendingKeyNacks_.size() >= 8) pendingKeyNacks_.pop_front();
                    pendingKeyNacks_.push_back(std::move(req));
                    queued = true;
                }
            }
        }
        if (!queued) {
            if (hasFrameId) {
                proto::VideoFrameResendPayload reject{};
                reject.hdr.type = static_cast<uint8_t>(Type::VideoFrameResendReject);
                reject.frameId = rejectedFrameId;
                transport.SendEncrypted(Type::VideoFrameResendReject, &reject, sizeof(reject));
            }
            if (const auto now = MobileTransport::NowMillis(); now - lastKeyRequest_ >= 250) {
                lastKeyRequest_ = now;
                keyNackCount_.fetch_add(1, std::memory_order_relaxed);
                forceKey_.store(true);
            }
        }
        return;
    }
    case Type::VideoFrameResend: {
        bool queued = false;
        bool hasFrameId = false;
        uint32_t rejectedFrameId = 0;
        if (packet.size() >= sizeof(proto::VideoFrameResendPayload)) {
            const auto* resend = reinterpret_cast<const proto::VideoFrameResendPayload*>(packet.data());
            hasFrameId = true;
            rejectedFrameId = resend->frameId;
            PendingKeyNackRequest req;
            req.frameId = resend->frameId;
            std::lock_guard lock(keyNackMutex_);
            const auto it = std::find_if(frameCache_.begin(), frameCache_.end(),
                [&](const CachedKeyFrame& f) {
                    return f.frameId == req.frameId && f.totalChunks > 0 && f.data && !f.data->empty();
                });
            if (it != frameCache_.end()) {
                const uint16_t count =
                    std::min<uint16_t>(it->totalChunks, proto::kMaxNackChunksPerPacket);
                req.chunkIndices.reserve(count);
                for (uint16_t ci = 0; ci < count; ++ci) req.chunkIndices.push_back(ci);
                if (pendingKeyNacks_.size() >= 8) pendingKeyNacks_.pop_front();
                pendingKeyNacks_.push_back(std::move(req));
                queued = true;
            }
        }
        if (!queued) {
            if (hasFrameId) {
                proto::VideoFrameResendPayload reject{};
                reject.hdr.type = static_cast<uint8_t>(Type::VideoFrameResendReject);
                reject.frameId = rejectedFrameId;
                transport.SendEncrypted(Type::VideoFrameResendReject, &reject, sizeof(reject));
            }
            if (const auto now = MobileTransport::NowMillis(); now - lastKeyRequest_ >= 250) {
                lastKeyRequest_ = now;
                keyNackCount_.fetch_add(1, std::memory_order_relaxed);
                forceKey_.store(true);
            }
        }
        return;
    }
    case Type::ClientVideoStats:
        if (const auto* report = Packet<proto::ClientVideoStatsPayload>(packet)) {
            const uint32_t previous = clientVideoStatsSeq_.load(std::memory_order_relaxed);
            if (clientVideoStatsPublished_.load(std::memory_order_acquire) < 0 ||
                static_cast<int32_t>(report->sequence - previous) > 0) {
                const int next = clientVideoStatsPublished_.load(std::memory_order_relaxed) == 0 ? 1 : 0;
                clientVideoStatsSlots_[next] = *report;
                clientVideoStatsSeq_.store(report->sequence, std::memory_order_relaxed);
                clientVideoStatsPublished_.store(next, std::memory_order_release);
            }
        }
        return;
    case Type::AudioPing:
    case Type::AudioControl:
    case Type::ClientMicAudioFrame:
        ProcessAudio(transport, packet);
        return;
    default: break;
    }
    if (viewOnly) return;
    if (type == Type::AuxData) {
        constexpr auto header = sizeof(proto::AppPacketHeader);
        if (packet.size() > header && packet.size() <= header + kAuxLimit) {
            std::lock_guard lock(auxMutex_);
            if (auxPackets_.size() < kMaxQueuedAuxPackets) auxPackets_.emplace_back(packet.begin() + header, packet.end());
        }
        return;
    }
    if (type == Type::ControlMouseMode) {
        if (const auto* mode = Packet<proto::ControlMouseModePayload>(packet)) {
            std::lock_guard lock(videoSettingsMutex_);
            withCursor_ = allowCursor_ && !mode->hideHostCursor;
        }
        return;
    }
    if (type == Type::InputMouseMove) {
        if (const auto* move = Packet<proto::InputMouseMovePayload>(packet)) QueueMouseMove(*move, wireSequence);
        return;
    }
    Input(type, packet);
}

void Host::QueueMouseMove(const proto::InputMouseMovePayload& move, uint64_t wireSequence) {
    if (!std::isfinite(move.xOrDeltaX) || !std::isfinite(move.yOrDeltaY)) return;
    if (move.isAbsolute) {
        if (wireSequence && wireSequence <= newestMouseSequence_) return;
        pendingMouseMove_ = MouseMove{true, move.xOrDeltaX, move.yOrDeltaY};
        newestAbsoluteMouseSequence_ = wireSequence;
    } else {
        // Relative deltas can still be used out of order if they follow the last absolute position.
        if (wireSequence && wireSequence <= newestAbsoluteMouseSequence_) return;
        if (pendingMouseMove_ && pendingMouseMove_->absolute) ApplyMouseMove();
        if (!pendingMouseMove_) pendingMouseMove_ = MouseMove{false, 0, 0};
        pendingMouseMove_->x += move.xOrDeltaX;
        pendingMouseMove_->y += move.yOrDeltaY;
    }
    newestMouseSequence_ = std::max(newestMouseSequence_, wireSequence);
}

void Host::ApplyMouseMove() {
    if (!pendingMouseMove_) return;
    auto move = *pendingMouseMove_;
    pendingMouseMove_.reset();
    DisplayInfo display;
    {
        std::lock_guard lock(videoSettingsMutex_);
        display = displays_[displayIndex_];
        if (move.absolute && desktopPairActive_.load()) {
            if (const auto bounds = DesktopPair(displays_)) {
                const double x = std::clamp(move.x, 0.0, 1.0) * bounds->width;
                const bool second = x >= displays_[0].width;
                display = displays_[second ? 1 : 0];
                move.x = std::clamp((x - (second ? displays_[0].width : 0)) / display.width, 0.0, 1.0);
                move.y = std::clamp(move.y * bounds->height / display.height, 0.0, 1.0);
            }
        }
    }
    desktop_->Move(display, move.absolute, move.x, move.y);
    nextMouseMove_ = Clock::now() + kMouseMoveInterval;
}

void Host::Input(Type type, const std::vector<uint8_t>& packet) {
    const auto& header = *reinterpret_cast<const proto::AppPacketHeader*>(packet.data());
    if (type == Type::InputStateSync) {
        if (const auto* sync = Packet<proto::InputStateSyncPayload>(packet);
            sync && (!hasAction_ || static_cast<int16_t>(sync->lastActionSeq - lastAction_) >= 0)) {
            ApplyMouseMove();
            desktop_->SyncInput(sync->heldKeys, sync->mouseButtons);
        }
        return;
    }
    if ((type == Type::InputKey || type == Type::InputMouseButton || type == Type::InputMouseWheel ||
         type == Type::InputUnicodeText) &&
        (header.flags & proto::kAppFlagHasActionSeq)) {
        if (hasAction_ && static_cast<int16_t>(header.reserved - lastAction_) <= 0) return;
        hasAction_ = true;
        lastAction_ = header.reserved;
    }
    if (const auto* key = type == Type::InputKey ? Packet<proto::InputKeyPayload>(packet) : nullptr) {
        ApplyMouseMove();
        desktop_->Key(key->vkCode, key->scanCode, key->isDown != 0, key->isExtended != 0);
    }
    if (const auto* button = type == Type::InputMouseButton ? Packet<proto::InputMouseButtonPayload>(packet) : nullptr) {
        ApplyMouseMove();
        desktop_->Button(static_cast<unsigned>(button->button) - 1, button->isDown != 0);
    }
    if (const auto* wheel = type == Type::InputMouseWheel ? Packet<proto::InputMouseWheelPayload>(packet) : nullptr) {
        ApplyMouseMove();
        desktop_->Scroll(wheel->deltaX, wheel->deltaY);
    }
    if (type == Type::InputUnicodeText) {
        // The payload is a header followed by raw UTF-8. The whole block is
        // handed over at once: characters without a keycode (CJK) are pasted
        // through the clipboard, so they must not be split.
        const auto* payload = packet.data() + sizeof(proto::AppPacketHeader);
        const size_t remaining = packet.size() - sizeof(proto::AppPacketHeader);
        ApplyMouseMove();
        desktop_->Text(std::string(reinterpret_cast<const char*>(payload), remaining));
    }
}

void Host::ProcessAudio(MobileTransport& channel, const std::vector<uint8_t>& packet) {
    if (packet.size() < sizeof(proto::AppPacketHeader)) return;
    switch (static_cast<Type>(packet[0])) {
    case Type::AudioPing:
        if (const auto* ping = Packet<proto::AudioPingPongPayload>(packet)) {
            auto pong = *ping;
            pong.hostTimeUs = MobileTransport::NowMicros();
            audioEncoding_.Observe(pong, pong.hostTimeUs);
            channel.SendEncrypted(Type::AudioPong, &pong, sizeof(pong));
        }
        break;
    case Type::AudioControl:
        if (const auto* control = Packet<proto::AudioControlPayload>(packet)) {
            if (control->hdr.flags == osmium::recovery::audioOnPrimary) audioOnPrimary_.store(true);
            audioMuted_.store(control->muted != 0);
            audioEncoding_.SetRequestedQuality(control->targetBitrateKbps, control->qualityPreset);
        }
        break;
    case Type::ClientMicAudioFrame:
        if (!viewOnly && packet.size() >= sizeof(proto::AudioFrameHeader)) {
            const auto* audio = reinterpret_cast<const proto::AudioFrameHeader*>(packet.data());
            if (audio->sampleRate == 48000 && audio->channels >= 1 && audio->channels <= 2 &&
                audio->payloadBytes > 0 && audio->payloadBytes <= packet.size() - sizeof(*audio) &&
                audio->sampleCount > 0 && audio->sampleCount <= 5760)
                mic_.PushOpusFrame(packet.data() + sizeof(*audio), audio->payloadBytes, audio->sampleRate,
                    audio->channels, audio->sampleCount, audio->sequence, 0, audio->hdr.flags);
        }
        break;
    default: break;
    }
}

void Host::Audio(const float* samples, uint32_t frames) {
    if (Stopping() || audioMuted_.load()) {
        audioUsed_ = 0;
        audioStreamStart_ = true;
        return;
    }
    auto* channel = audioTransport.load();
    if (audioOnPrimary_.load() || !channel || !channel->IsConnected()) channel = &transport;
    const auto captureEndUs = MobileTransport::NowMicros();
    while (frames > 0) {
        if (!audioUsed_) {
            const auto remainingUs = frames * 1'000'000ULL / 48'000;
            audioCaptureUs_ = captureEndUs > remainingUs ? captureEndUs - remainingUs : captureEndUs;
        }
        const auto copy = std::min<uint32_t>(frames, kAudioSamples - audioUsed_);
        std::copy_n(samples, copy * 2, pcm_.data() + audioUsed_ * 2);
        audioUsed_ += copy;
        samples += copy * 2;
        frames -= copy;
        if (audioUsed_ < kAudioSamples) continue;
        audioUsed_ = 0;
        std::array<uint8_t, sizeof(proto::AudioFrameHeader) + proto::kMaxAudioOpusBytes> packet{};
        auto* audio = reinterpret_cast<proto::AudioFrameHeader*>(packet.data());
        const auto tuning = audioEncoding_.Desired();
        osmium::audio::ConfigureOpusEncoder(opus_, tuning);
        const int bytes = opus_encode_float(opus_, pcm_.data(), kAudioSamples,
                                             packet.data() + sizeof(*audio), packet.size() - sizeof(*audio));
        if (bytes <= 0) continue;
        if (audioStreamStart_) audioPrevious_.Reset();
        audio->hdr.flags = audioStreamStart_ ? proto::kAudioFlagStreamStart : 0;
        audioStreamStart_ = false;
        audio->sequence = ++audioSequence_;
        audio->captureTimeUs = audioCaptureUs_;
        audio->sampleRate = 48000;
        audio->channels = 2;
        audio->codecFlags = proto::kAudioCodecFlagOpusAudioMode;
        audio->sampleCount = kAudioSamples;
        audio->payloadBytes = bytes;
        const auto [previous, previousBytes] = audioPrevious_.Data(tuning.redundancy, bytes, proto::kMaxAudioOpusBytes);
        auto* payload = packet.data() + sizeof(*audio);
        if (previousBytes > 0)
        {
            audio->hdr.flags |= proto::kAudioFlagHasPrevRedundant;
            audio->redundantBytes = static_cast<uint16_t>(previousBytes);
            std::copy_n(previous, previousBytes, payload + bytes);
        }
        audioPrevious_.Store(payload, bytes);
        channel->SendEncrypted(Type::AudioFrame, packet.data(), sizeof(*audio) + bytes + previousBytes);
    }
}

int Host::SendAux(const uint8_t* data, size_t bytes) {
    if (viewOnly || Stopping() || !data || !bytes || bytes > kAuxLimit) return 0;
    std::array<uint8_t, sizeof(proto::AppPacketHeader) + kAuxLimit> packet{};
    std::memcpy(packet.data() + sizeof(proto::AppPacketHeader), data, bytes);
    return transport.SendEncrypted(Type::AuxData, packet.data(), sizeof(proto::AppPacketHeader) + bytes);
}

int Host::PollAux(uint8_t* data, size_t capacity) {
    std::lock_guard lock(auxMutex_);
    if (!data || auxPackets_.empty() || auxPackets_.front().size() > capacity) return 0;
    const auto& packet = auxPackets_.front();
    const auto bytes = packet.size();
    std::memcpy(data, packet.data(), bytes);
    auxPackets_.pop_front();
    return bytes;
}
} // namespace

#define EXPORT extern "C" __attribute__((visibility("default")))

EXPORT int32_t OsmiumLinux_DeriveHostMaterial(void* key, const uint8_t* peer, int32_t peerLen,
    const uint8_t* token, const uint8_t* nonce, int32_t nonceLen, const char* code,
    uint8_t* aes, uint8_t* tag) {
    return key && peerLen > 0 && nonceLen == 16 && DeriveSessionMaterial(
        *static_cast<EcdhKeyPair*>(key), peer, peerLen, token, nonce, nonceLen, code, aes, tag, true);
}

EXPORT void OsmiumLinux_SetHostRole(void* transport) { static_cast<MobileTransport*>(transport)->SetHostRole(); }

EXPORT int32_t OsmiumLinux_StartHostConfigured(void* handle, const uint8_t* tag, int32_t flags,
    int32_t timeout, void** out, const int32_t* settings, const char* x11Monitor) {
    if (!handle || !tag || !settings || !out) return -2;
    *out = nullptr;
    auto& transport = *static_cast<MobileTransport*>(handle);
    const auto deadline = MobileTransport::NowMillis() + std::clamp(timeout, 500, 12000);
    std::vector<uint8_t> packet;
    while (!transport.IsHostCancelled() && MobileTransport::NowMillis() < deadline) {
        const int received = transport.ReceiveEncrypted(packet, 25);
        if (received < 0) return 0;
        if (received == 0 || packet.size() != sizeof(proto::AuthRequestPayload) ||
            packet[0] != static_cast<uint8_t>(Type::AuthRequest)) continue;
        auto* request = reinterpret_cast<proto::AuthRequestPayload*>(packet.data());
        if (mbedtls_ct_memcmp(tag, request->authTag, sizeof(request->authTag)) != 0) {
            mbedtls_platform_zeroize(request->authTag, sizeof(request->authTag));
            ReplyAuth(transport, 403, "Invalid remote access code");
            return -1;
        }
        try {
            const CaptureLimits limits{settings[0], settings[1], settings[2], settings[3],
                settings[4], settings[5], settings[6], settings[7]};
            auto host = std::make_unique<Host>(transport, flags, *request, limits);
            mbedtls_platform_zeroize(request->authTag, sizeof(request->authTag));
            if (!host->Prepare(x11Monitor)) {
                ReplyAuth(transport, 503, "Linux screen capture is unavailable");
                return -2;
            }
            if (transport.IsHostCancelled()) return 0;
            transport.SetPeerCaps(request->hdr.flags);
            ReplyAuth(transport, 0, "Authenticated");
            host->worker = std::thread([ptr = host.get()] { ptr->Run(); });
            *out = host.release();
            return 1;
        } catch (...) {
            mbedtls_platform_zeroize(request->authTag, sizeof(request->authTag));
            return -2;
        }
    }
    return 0;
}

EXPORT int32_t OsmiumLinux_HostStatus(void* host) { return static_cast<Host*>(host)->status.load(); }

EXPORT int32_t OsmiumLinux_SendHostAux(void* host, const uint8_t* data, int32_t bytes) {
    return host && bytes > 0 ? static_cast<Host*>(host)->SendAux(data, bytes) : 0;
}

EXPORT int32_t OsmiumLinux_PollHostAux(void* host, uint8_t* data, int32_t capacity) {
    return host && capacity > 0 ? static_cast<Host*>(host)->PollAux(data, capacity) : 0;
}

EXPORT void OsmiumLinux_AttachHostAudio(void* host, void* audio) {
    static_cast<Host*>(host)->audioTransport.store(static_cast<MobileTransport*>(audio));
}

EXPORT void OsmiumLinux_CancelHostTransport(void* transport) { static_cast<MobileTransport*>(transport)->CancelHost(); }
EXPORT void OsmiumLinux_StopHost(void* host) { delete static_cast<Host*>(host); }
