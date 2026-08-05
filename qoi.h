#ifndef QOI_FORMAT_CODEC_QOI_H_
#define QOI_FORMAT_CODEC_QOI_H_

#include "utils.h"

constexpr uint8_t QOI_OP_INDEX_TAG = 0x00;
constexpr uint8_t QOI_OP_DIFF_TAG  = 0x40;
constexpr uint8_t QOI_OP_LUMA_TAG  = 0x80;
constexpr uint8_t QOI_OP_RUN_TAG   = 0xc0; 
constexpr uint8_t QOI_OP_RGB_TAG   = 0xfe;
constexpr uint8_t QOI_OP_RGBA_TAG  = 0xff;
constexpr uint8_t QOI_PADDING[8] = {0u, 0u, 0u, 0u, 0u, 0u, 0u, 1u};
constexpr uint8_t QOI_MASK_2 = 0xc0;

/**
 * @brief encode the raw pixel data of an image to qoi format.
 *
 * @param[in] width image width in pixels
 * @param[in] height image height in pixels
 * @param[in] channels number of color channels, 3 = RGB, 4 = RGBA
 * @param[in] colorspace image color space, 0 = sRGB with linear alpha, 1 = all channels linear
 *
 * @return bool true if it is a valid qoi format image, false otherwise
 */
bool QoiEncode(uint32_t width, uint32_t height, uint8_t channels, uint8_t colorspace = 0);

/**
 * @brief decode the qoi format of an image to raw pixel data
 *
 * @param[out] width image width in pixels
 * @param[out] height image height in pixels
 * @param[out] channels number of color channels, 3 = RGB, 4 = RGBA
 * @param[out] colorspace image color space, 0 = sRGB with linear alpha, 1 = all channels linear
 *
 * @return bool true if it is a valid qoi format image, false otherwise
 */
bool QoiDecode(uint32_t &width, uint32_t &height, uint8_t &channels, uint8_t &colorspace);

// ---------------------------------------------------------------------------
// Fast buffered I/O for the bulk pixel / qoi data streams.
//
// The provided helpers in utils.h operate byte-by-byte through std::cin /
// std::cout which, while convenient, become a bottleneck for large images.
// The helpers are still used for the (small) qoi header; the bulk data is
// moved through the buffer objects below which read/write in large chunks
// but only ever consume exactly the bytes that are needed.
// ---------------------------------------------------------------------------

namespace qoi_detail {

// Buffered input. Reads from std::cin in large chunks (going through cin's
// current streambuf, so conv's rdbuf redirection keeps working) but serves
// bytes one at a time to the codec. Only ever consumes exactly the bytes
// the codec asks for, so it never blocks waiting for EOF past the padding.
class InputBuffer {
public:
    InputBuffer() = default;

    // fetch exactly one byte; returns false if the stream is exhausted
    inline bool readU8(uint8_t &out) {
        if (pos_ >= size_) {
            if (!refill()) return false;
        }
        out = static_cast<uint8_t>(buf_[pos_++]);
        return true;
    }

    // fetch exactly n bytes into dst; returns false if the stream ends early
    bool readBlock(char *dst, std::size_t n) {
        std::size_t got = 0;
        while (got < n) {
            if (pos_ >= size_) {
                if (!refill()) return false;
            }
            std::size_t take = std::min(size_ - pos_, n - got);
            std::memcpy(dst + got, buf_ + pos_, take);
            pos_ += take;
            got += take;
        }
        return true;
    }

private:
    bool refill() {
        if (eof_) return false;
        std::cin.read(buf_, kBufSize);
        size_ = static_cast<std::size_t>(std::cin.gcount());
        pos_ = 0;
        if (size_ == 0) {
            eof_ = true;
            return false;
        }
        return true;
    }

    static constexpr std::size_t kBufSize = 1u << 20; // 1 MiB
    char buf_[kBufSize];
    std::size_t pos_ = 0;
    std::size_t size_ = 0;
    bool eof_ = false;
};

// Buffered output. Accumulates bytes in a 1 MiB buffer and flushes them to
// std::cout (through cout's current streambuf, respecting redirection) in
// large chunks.
class OutputBuffer {
public:
    OutputBuffer() = default;

    inline void writeU8(uint8_t v) {
        if (pos_ >= kBufSize) flush();
        buf_[pos_++] = static_cast<char>(v);
    }

    void writeBlock(const char *src, std::size_t n) {
        while (n > 0) {
            if (pos_ >= kBufSize) flush();
            std::size_t take = std::min(kBufSize - pos_, n);
            std::memcpy(buf_ + pos_, src, take);
            pos_ += take;
            src += take;
            n -= take;
        }
    }

    void flush() {
        if (pos_ > 0) {
            std::cout.write(buf_, pos_);
            pos_ = 0;
        }
    }

    ~OutputBuffer() {
        flush();
    }

private:
    static constexpr std::size_t kBufSize = 1u << 20; // 1 MiB
    char buf_[kBufSize];
    std::size_t pos_ = 0;
};

} // namespace qoi_detail

// ---------------------------------------------------------------------------
// QoiEncode
// ---------------------------------------------------------------------------

bool QoiEncode(uint32_t width, uint32_t height, uint8_t channels, uint8_t colorspace) {
    // Validate parameters.
    if (channels != 3 && channels != 4) return false;
    if (colorspace != 0 && colorspace != 1) return false;
    if (width == 0 || height == 0) return false;
    // Guard against overflow / unreasonable sizes.
    if (static_cast<uint64_t>(width) * height > 1000000000ull) return false;

    qoi_detail::OutputBuffer out;

    // qoi-header part
    out.writeBlock("qoif", 4);
    // write image width / height (big-endian)
    {
        uint8_t wbuf[4] = {
            static_cast<uint8_t>((width >> 24) & 0xff),
            static_cast<uint8_t>((width >> 16) & 0xff),
            static_cast<uint8_t>((width >> 8) & 0xff),
            static_cast<uint8_t>(width & 0xff)};
        out.writeBlock(reinterpret_cast<const char *>(wbuf), 4);
        uint8_t hbuf[4] = {
            static_cast<uint8_t>((height >> 24) & 0xff),
            static_cast<uint8_t>((height >> 16) & 0xff),
            static_cast<uint8_t>((height >> 8) & 0xff),
            static_cast<uint8_t>(height & 0xff)};
        out.writeBlock(reinterpret_cast<const char *>(hbuf), 4);
    }
    out.writeU8(channels);
    out.writeU8(colorspace);

    // qoi-data part
    qoi_detail::InputBuffer in;

    uint64_t px_num = static_cast<uint64_t>(width) * height;

    uint8_t history[64][4];
    std::memset(history, 0, sizeof(history));

    uint8_t prev_r = 0, prev_g = 0, prev_b = 0, prev_a = 255;

    int run = 0;
    uint8_t r = 0, g = 0, b = 0, a = 255;

    for (uint64_t i = 0; i < px_num; ++i) {
        if (!in.readU8(r)) return false;
        if (!in.readU8(g)) return false;
        if (!in.readU8(b)) return false;
        if (channels == 4) {
            if (!in.readU8(a)) return false;
        } else {
            a = 255u;
        }

        if (r == prev_r && g == prev_g && b == prev_b && a == prev_a) {
            ++run;
            if (run == 62 || i == px_num - 1) {
                out.writeU8(QOI_OP_RUN_TAG | static_cast<uint8_t>(run - 1));
                run = 0;
            }
        } else {
            if (run > 0) {
                out.writeU8(QOI_OP_RUN_TAG | static_cast<uint8_t>(run - 1));
                run = 0;
            }
            int idx = QoiColorHash(r, g, b, a);
            if (history[idx][0] == r && history[idx][1] == g &&
                history[idx][2] == b && history[idx][3] == a) {
                out.writeU8(QOI_OP_INDEX_TAG | static_cast<uint8_t>(idx));
            } else {
                history[idx][0] = r;
                history[idx][1] = g;
                history[idx][2] = b;
                history[idx][3] = a;
                if (a == prev_a) {
                    // Differences are computed modulo 256 and interpreted
                    // as signed 8-bit values, exactly as the decoder applies
                    // them. This lets pixels that "wrap around" the byte
                    // boundary still use the compact DIFF / LUMA ops.
                    int dr = static_cast<int>(static_cast<int8_t>(r - prev_r));
                    int dg = static_cast<int>(static_cast<int8_t>(g - prev_g));
                    int db = static_cast<int>(static_cast<int8_t>(b - prev_b));
                    if (dr > -3 && dr < 2 && dg > -3 && dg < 2 &&
                        db > -3 && db < 2) {
                        out.writeU8(QOI_OP_DIFF_TAG |
                                    static_cast<uint8_t>(((dr + 2) << 4) |
                                                         ((dg + 2) << 2) |
                                                         (db + 2)));
                    } else {
                        int vg_r = dr - dg;
                        int vg_b = db - dg;
                        if (dg > -33 && dg < 32 && vg_r > -9 && vg_r < 8 &&
                            vg_b > -9 && vg_b < 8) {
                            out.writeU8(QOI_OP_LUMA_TAG |
                                        static_cast<uint8_t>(dg + 32));
                            out.writeU8(static_cast<uint8_t>(((vg_r + 8) << 4) |
                                                             (vg_b + 8)));
                        } else {
                            out.writeU8(QOI_OP_RGB_TAG);
                            out.writeU8(r);
                            out.writeU8(g);
                            out.writeU8(b);
                        }
                    }
                } else {
                    out.writeU8(QOI_OP_RGBA_TAG);
                    out.writeU8(r);
                    out.writeU8(g);
                    out.writeU8(b);
                    out.writeU8(a);
                }
            }
        }

        prev_r = r;
        prev_g = g;
        prev_b = b;
        prev_a = a;
    }

    // qoi-padding part
    out.writeBlock(reinterpret_cast<const char *>(QOI_PADDING), sizeof(QOI_PADDING));

    return true;
}

// ---------------------------------------------------------------------------
// QoiDecode
// ---------------------------------------------------------------------------

bool QoiDecode(uint32_t &width, uint32_t &height, uint8_t &channels, uint8_t &colorspace) {
    qoi_detail::InputBuffer in;
    qoi_detail::OutputBuffer out;

    // qoi-header part: magic "qoif"
    uint8_t m0, m1, m2, m3;
    if (!in.readU8(m0) || !in.readU8(m1) || !in.readU8(m2) || !in.readU8(m3)) {
        return false;
    }
    if (m0 != 'q' || m1 != 'o' || m2 != 'i' || m3 != 'f') return false;

    // read image width (big-endian)
    uint8_t b0, b1, b2, b3;
    if (!in.readU8(b0) || !in.readU8(b1) || !in.readU8(b2) || !in.readU8(b3)) return false;
    width = (static_cast<uint32_t>(b0) << 24) | (static_cast<uint32_t>(b1) << 16) |
            (static_cast<uint32_t>(b2) << 8) | static_cast<uint32_t>(b3);
    if (!in.readU8(b0) || !in.readU8(b1) || !in.readU8(b2) || !in.readU8(b3)) return false;
    height = (static_cast<uint32_t>(b0) << 24) | (static_cast<uint32_t>(b1) << 16) |
             (static_cast<uint32_t>(b2) << 8) | static_cast<uint32_t>(b3);

    if (!in.readU8(channels)) return false;
    if (!in.readU8(colorspace)) return false;

    // Validate header fields.
    if (channels != 3 && channels != 4) return false;
    if (colorspace != 0 && colorspace != 1) return false;
    if (width == 0 || height == 0) return false;
    if (static_cast<uint64_t>(width) * height > 1000000000ull) return false;

    uint64_t px_num = static_cast<uint64_t>(width) * height;

    uint8_t history[64][4];
    std::memset(history, 0, sizeof(history));

    uint8_t prev_r = 0, prev_g = 0, prev_b = 0, prev_a = 255;
    uint8_t r = 0, g = 0, b = 0, a = 255;
    int run = 0;

    for (uint64_t i = 0; i < px_num; ++i) {
        // default to previous pixel (used for runs)
        r = prev_r;
        g = prev_g;
        b = prev_b;
        a = prev_a;

        if (run > 0) {
            --run;
        } else {
            uint8_t tag;
            if (!in.readU8(tag)) return false;

            if (tag == QOI_OP_RGB_TAG) {
                if (!in.readU8(r) || !in.readU8(g) || !in.readU8(b)) return false;
                // a unchanged (= prev_a)
            } else if (tag == QOI_OP_RGBA_TAG) {
                if (!in.readU8(r) || !in.readU8(g) || !in.readU8(b) || !in.readU8(a)) return false;
            } else if ((tag & QOI_MASK_2) == QOI_OP_INDEX_TAG) {
                int idx = tag & 0x3f;
                r = history[idx][0];
                g = history[idx][1];
                b = history[idx][2];
                a = history[idx][3];
            } else if ((tag & QOI_MASK_2) == QOI_OP_DIFF_TAG) {
                r = static_cast<uint8_t>(static_cast<int>(prev_r) + ((tag >> 4) & 0x3) - 2);
                g = static_cast<uint8_t>(static_cast<int>(prev_g) + ((tag >> 2) & 0x3) - 2);
                b = static_cast<uint8_t>(static_cast<int>(prev_b) + (tag & 0x3) - 2);
                // a unchanged
            } else if ((tag & QOI_MASK_2) == QOI_OP_LUMA_TAG) {
                uint8_t b2;
                if (!in.readU8(b2)) return false;
                int vg = (tag & 0x3f) - 32;
                r = static_cast<uint8_t>(static_cast<int>(prev_r) + vg + ((b2 >> 4) & 0xf) - 8);
                g = static_cast<uint8_t>(static_cast<int>(prev_g) + vg);
                b = static_cast<uint8_t>(static_cast<int>(prev_b) + vg + (b2 & 0xf) - 8);
                // a unchanged
            } else { // QOI_OP_RUN
                run = (tag & 0x3f);
                // r,g,b,a already equal prev
            }

            int idx = QoiColorHash(r, g, b, a);
            history[idx][0] = r;
            history[idx][1] = g;
            history[idx][2] = b;
            history[idx][3] = a;
        }

        out.writeU8(r);
        out.writeU8(g);
        out.writeU8(b);
        if (channels == 4) out.writeU8(a);

        prev_r = r;
        prev_g = g;
        prev_b = b;
        prev_a = a;
    }

    // qoi-padding part: validate the 8-byte end marker
    bool valid = true;
    for (std::size_t i = 0; i < sizeof(QOI_PADDING) / sizeof(QOI_PADDING[0]); ++i) {
        uint8_t p;
        if (!in.readU8(p) || p != QOI_PADDING[i]) valid = false;
    }

    return valid;
}

#endif // QOI_FORMAT_CODEC_QOI_H_
