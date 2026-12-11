#pragma once

// Hologram frames as lossless JPEG XL: what tdm_acquisition writes as iNNN.jxl, and the reader its tests use.
// This file is byte-identical with the qwlsi-gui repository's include/frame_jxl.h: change both together and run
// qwlsi-gui's tools/check_frame_timing_sync.sh. C++11, libjxl and the standard library only.
//
// Layout, the same as the qwlsi-gui app's frame archives (writeJxl in its src/frame_files.cpp): a JPEG XL container
// holding one grey 8- or 16-bit frame, with an uncompressed `pgmh` box (4-byte big-endian length = 8 + header size,
// the type, the header bytes) before the first codestream box (jxlc or jxlp). The box holds the exact header
// cv::imencode(".pgm") writes for that frame, so the app's --restore-frames gives back byte for byte the PGM the
// acquisition program wrote before it had this format. It comes before the codestream so that a reader has the
// header after the first few bytes of the file, without walking the compressed data.
// Pixels are host-order values on both sides: 16-bit frames are uint16 in the machine's byte order.

#include <jxl/decode.h>
#include <jxl/encode.h>

#include <algorithm>
#include <cstddef>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

namespace frame_jxl {

// The default effort of the acquisition's frames (FRAME_JXL_EFFORT absent); 1 is the other one allowed. Measured for
// qwlsi-gui B408, one thread: effort 1 0.081 s a frame, files 1.43x smaller than PGM; effort 2 0.078 s, 1.57x.
// 8 threads: 91 frames/s at effort 1, 71 at effort 2.
const int acquisition_effort = 2;

// The efforts the acquisition accepts (FRAME_JXL_EFFORT).
inline bool acquisition_effort_allowed(int effort) { return effort == 1 || effort == 2; }

// Use half the hardware threads for frame writers (16 on 32, 12 on 24), clamped to [2, 64]. Use 8 if unknown (0).
// On manipsuperpc at effort 2, 10 writers encoded 80-90 fps in memory against an 81 fps camera. With 16 writers
// throughput reached about 134 fps, leaving half the threads for acquisition and the GUI.
inline std::size_t acquisition_workers(unsigned hardware_threads)
{
    if (hardware_threads == 0) return 8;
    return std::min<std::size_t>(std::max<std::size_t>(hardware_threads / 2, 2), 64);
}

// The header cv::imencode(".pgm") writes; depth is 8 or 16.
inline std::string pgm_header(unsigned width, unsigned height, unsigned depth)
{
    return "P5\n" + std::to_string(width) + " " + std::to_string(height) + "\n" + (depth == 8 ? "255" : "65535") + "\n";
}

// Lossless, one codec thread. pixels: width x height samples of depth / 8 bytes each, rows top to bottom.
// False with a short error on any libjxl failure (out is then empty).
inline bool encode(const void* pixels, unsigned width, unsigned height, unsigned depth, int effort,
                   std::vector<unsigned char>& out, std::string& error)
{
    struct Fail {
        std::vector<unsigned char>& out;
        std::string& error;
        bool operator()(const char* step) const
        {
            out.clear();
            error = std::string("JPEG XL encoding failed: ") + step;
            return false;
        }
    } fail = {out, error};
    error.clear();
    if (!pixels || !width || !height || (depth != 8 && depth != 16)) return fail("bad frame geometry or depth");
    const std::size_t bytes = std::size_t(width) * height * (depth / 8);
    std::unique_ptr<JxlEncoder, void (*)(JxlEncoder*)> encoder(JxlEncoderCreate(NULL), JxlEncoderDestroy);
    if (!encoder) return fail("no encoder");
    if (JxlEncoderUseContainer(encoder.get(), JXL_TRUE) != JXL_ENC_SUCCESS) return fail("container");
    JxlBasicInfo info;
    JxlEncoderInitBasicInfo(&info);
    info.xsize = width;
    info.ysize = height;
    info.bits_per_sample = depth;
    info.num_color_channels = 1;
    info.num_extra_channels = 0;
    info.uses_original_profile = JXL_TRUE;
    if (JxlEncoderSetBasicInfo(encoder.get(), &info) != JXL_ENC_SUCCESS) return fail("basic info");
    JxlColorEncoding color;
    JxlColorEncodingSetToSRGB(&color, JXL_TRUE);
    if (JxlEncoderSetColorEncoding(encoder.get(), &color) != JXL_ENC_SUCCESS) return fail("colour encoding");
    JxlEncoderFrameSettings* settings = JxlEncoderFrameSettingsCreate(encoder.get(), NULL);
    if (!settings || JxlEncoderSetFrameLossless(settings, JXL_TRUE) != JXL_ENC_SUCCESS) return fail("lossless mode");
    if (JxlEncoderFrameSettingsSetOption(settings, JXL_ENC_FRAME_SETTING_EFFORT, effort) != JXL_ENC_SUCCESS)
        return fail("effort");
    const JxlPixelFormat format = {1, depth == 8 ? JXL_TYPE_UINT8 : JXL_TYPE_UINT16, JXL_NATIVE_ENDIAN, 0};
    if (JxlEncoderAddImageFrame(settings, &format, pixels, bytes) != JXL_ENC_SUCCESS) return fail("frame");
    JxlEncoderCloseInput(encoder.get());

    // libjxl writes after a gap the size of the pgmh box; the few container boxes it emits before the codestream
    // (signature, ftyp, level) then move to the front and the box takes their place. libjxl 0.7 emits a first
    // codestream box before any box given to JxlEncoderAddBox, hence the insertion here.
    const std::string header = pgm_header(width, height, depth);
    const std::size_t gap = 8 + header.size();
    out.resize(gap + std::max<std::size_t>(bytes / 2, 64 * 1024));
    std::size_t used = gap;
    for (;;) {
        unsigned char* next = out.data() + used;
        std::size_t available = out.size() - used;
        const JxlEncoderStatus status = JxlEncoderProcessOutput(encoder.get(), &next, &available);
        used = out.size() - available;
        if (status == JXL_ENC_SUCCESS) break;
        if (status != JXL_ENC_NEED_MORE_OUTPUT) return fail("output");
        out.resize(out.size() + out.size() / 2);
    }
    out.resize(used);
    const unsigned char* stream = out.data() + gap;
    const std::size_t produced = used - gap;
    std::size_t offset = 0;
    while (offset + 8 <= produced) {
        const unsigned char* box = stream + offset;
        if (!std::memcmp(box + 4, "jxlc", 4) || !std::memcmp(box + 4, "jxlp", 4)) break;
        const std::size_t length = (std::size_t(box[0]) << 24) | (std::size_t(box[1]) << 16) |
                                   (std::size_t(box[2]) << 8) | std::size_t(box[3]);
        if (length < 8 || length > produced - offset) return fail("unexpected container box");
        offset += length;
    }
    if (offset + 8 > produced) return fail("no codestream box");
    std::memmove(out.data(), out.data() + gap, offset);
    unsigned char* box = out.data() + offset;
    box[0] = static_cast<unsigned char>(gap >> 24);
    box[1] = static_cast<unsigned char>(gap >> 16);
    box[2] = static_cast<unsigned char>(gap >> 8);
    box[3] = static_cast<unsigned char>(gap);
    std::memcpy(box + 4, "pgmh", 4);
    std::memcpy(box + 8, header.data(), header.size());
    return true;
}

// The inverse: one grey 8- or 16-bit frame, pixels in host order, pgm_header the pgmh box's bytes (empty: no box).
// Refuses a file with more than one frame.
inline bool decode(const unsigned char* data, std::size_t size, unsigned& width, unsigned& height, unsigned& depth,
                   std::string& pgm_header, std::vector<unsigned char>& pixels, std::string& error)
{
    struct Fail {
        std::string& error;
        bool operator()(const char* reason) const
        {
            error = std::string("JPEG XL decoding failed: ") + reason;
            return false;
        }
    } fail = {error};
    error.clear();
    pgm_header.clear();
    pixels.clear();
    width = height = depth = 0;
    static const unsigned char container[12] = {0, 0, 0, 12, 'J', 'X', 'L', ' ', 13, 10, 0x87, 10};
    if (data && size >= 12 && !std::memcmp(data, container, 12)) {
        std::size_t offset = 0;
        while (offset + 8 <= size) {
            const unsigned char* box = data + offset;
            unsigned long long length = 0;
            for (int i = 0; i < 4; ++i) length = (length << 8) | box[i];
            std::size_t prefix = 8;
            if (length == 1) { // A 64-bit length follows the type.
                if (size - offset < 16) return fail("malformed container");
                length = 0;
                for (int i = 8; i < 16; ++i) length = (length << 8) | box[i];
                prefix = 16;
            } else if (length == 0) length = size - offset; // The last box, to the end of the file.
            if (length < prefix || length > size - offset) return fail("malformed container");
            if (!std::memcmp(box + 4, "pgmh", 4)) {
                pgm_header.assign(reinterpret_cast<const char*>(box) + prefix, std::size_t(length) - prefix);
                break;
            }
            offset += std::size_t(length);
        }
    }
    std::unique_ptr<JxlDecoder, void (*)(JxlDecoder*)> decoder(JxlDecoderCreate(NULL), JxlDecoderDestroy);
    if (!decoder || !data) return fail("no decoder or no data");
    if (JxlDecoderSetKeepOrientation(decoder.get(), JXL_TRUE) != JXL_DEC_SUCCESS ||
        JxlDecoderSubscribeEvents(decoder.get(), JXL_DEC_BASIC_INFO | JXL_DEC_FRAME | JXL_DEC_FULL_IMAGE) != JXL_DEC_SUCCESS ||
        JxlDecoderSetInput(decoder.get(), data, size) != JXL_DEC_SUCCESS)
        return fail("setup");
    JxlDecoderCloseInput(decoder.get());
    unsigned frames = 0, decoded = 0;
    for (;;) {
        const JxlDecoderStatus status = JxlDecoderProcessInput(decoder.get());
        if (status == JXL_DEC_BASIC_INFO) {
            JxlBasicInfo info;
            if (JxlDecoderGetBasicInfo(decoder.get(), &info) != JXL_DEC_SUCCESS) return fail("basic info");
            if (info.num_color_channels != 1 || info.num_extra_channels || info.alpha_bits ||
                info.exponent_bits_per_sample || (info.bits_per_sample != 8 && info.bits_per_sample != 16) ||
                info.have_animation)
                return fail("not one grey 8- or 16-bit frame");
            width = info.xsize;
            height = info.ysize;
            depth = info.bits_per_sample;
        } else if (status == JXL_DEC_FRAME) {
            JxlFrameHeader frame;
            if (JxlDecoderGetFrameHeader(decoder.get(), &frame) != JXL_DEC_SUCCESS) return fail("frame header");
            if (++frames != 1 || !frame.is_last) return fail("more than one frame");
        } else if (status == JXL_DEC_NEED_IMAGE_OUT_BUFFER) {
            const JxlPixelFormat format = {1, depth == 8 ? JXL_TYPE_UINT8 : JXL_TYPE_UINT16, JXL_NATIVE_ENDIAN, 0};
            std::size_t bytes = 0;
            if (JxlDecoderImageOutBufferSize(decoder.get(), &format, &bytes) != JXL_DEC_SUCCESS ||
                bytes != std::size_t(width) * height * (depth / 8))
                return fail("frame size");
            pixels.resize(bytes);
            if (JxlDecoderSetImageOutBuffer(decoder.get(), &format, pixels.data(), bytes) != JXL_DEC_SUCCESS)
                return fail("output buffer");
        } else if (status == JXL_DEC_FULL_IMAGE) {
            ++decoded;
        } else if (status == JXL_DEC_SUCCESS) {
            if (frames != 1 || decoded != 1) return fail("no complete frame");
            return true;
        } else {
            return fail("truncated or invalid data"); // JXL_DEC_ERROR, or more input wanted after the end.
        }
    }
}

} // namespace frame_jxl
