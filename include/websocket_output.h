#pragma once
#include <array>
#include <cstdint>
#include <cstring>
#include <memory>
#include <new>

// Owned by one httpd session. Only a command reply or pong may queue behind
// a partial frame. Config and telemetry are generated from the latest snapshot.
class WebSocketOutput {
public:
    bool empty() const { return count_ == 0; }
    const uint8_t* data() const { return frames_[head_].bytes.get() + offset_; }
    size_t remaining() const { return frames_[head_].length - offset_; }
    bool stalled(uint64_t now) const { return !empty() && now - progressUs_ >= 3000000; }

    bool push(uint8_t opcode, const char* data, size_t size, uint64_t now) {
        if (count_ == frames_.size() || size > 16384 || (!empty() && size > 512)) return false;
        const size_t header = size < 126 ? 2 : 4;
        auto& frame = frames_[(head_ + count_) % frames_.size()];
        frame.bytes.reset(new (std::nothrow) uint8_t[header + size]);
        if (!frame.bytes) return false;
        frame.bytes[0] = 0x80 | opcode;
        frame.bytes[1] = header == 2 ? static_cast<uint8_t>(size) : 126;
        if (header == 4) {
            frame.bytes[2] = static_cast<uint8_t>(size >> 8);
            frame.bytes[3] = static_cast<uint8_t>(size);
        }
        if (size) std::memcpy(frame.bytes.get() + header, data, size);
        frame.length = header + size;
        if (empty()) progressUs_ = now;
        ++count_;
        return true;
    }

    // Only the front frame can be telemetry. Report completion so the
    // acknowledgement deadline starts after the final byte was accepted.
    bool advance(size_t sent, uint64_t now) {
        progressUs_ = now;
        offset_ += sent;
        if (offset_ != frames_[head_].length) return false;
        frames_[head_].bytes.reset();
        offset_ = 0;
        head_ = (head_ + 1) % frames_.size();
        --count_;
        return true;
    }

private:
    struct Frame {
        std::unique_ptr<uint8_t[]> bytes;
        size_t length = 0;
    };
    std::array<Frame, 4> frames_{};
    size_t head_ = 0, count_ = 0, offset_ = 0;
    uint64_t progressUs_ = 0;
};
