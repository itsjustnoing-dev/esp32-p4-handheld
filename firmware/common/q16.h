// Q16: a small lossless picture packer for 16-bit screens (an idea taken from QOI, "the Quite OK Image format",
// made for RGB565). The P4 packs the parts of the screen that changed, the S3 unpacks them. Typical screens get
// 3 to 10 times smaller; text stays sharp (nothing is thrown away).
//
// Pixels go row by row. Each one is coded against the pixel before it:
//   00iiiiii                     the same as color number i in a list of 64 recent colors
//   01nnnnnn                     the same as the pixel before, n+1 times (1..64)
//   10rrggbb                     a small step: red, green, blue each -2..+1
//   110ggggg rrrrbbbb            a medium step: green -16..15, red and blue -8..7 relative to green / 2
//   1110nnnn nnnnnnnn            the same as the pixel before, n+65 times (65..4160)
//   11110000 hi lo               a new color, as is
// Colors are in the framebuffer's order (high byte first); the steps are worked out on the real color values.
#pragma once
#include <stdint.h>
#include <stddef.h>

#define Q16_SWAP(p) ((uint16_t)(((p) >> 8) | ((p) << 8)))
#define Q16_HASH(c) ((((c) >> 11) * 3 + (((c) >> 5) & 63) * 5 + ((c) & 31) * 7) & 63)

// worst case: 3 bytes per pixel
static inline size_t q16_bound(int npix) { return (size_t)npix * 3 + 16; }

// packs w x h pixels from a picture with a row length of stride pixels. Returns the bytes written.
static inline size_t q16_encode(const uint16_t *src, int stride, int w, int h, uint8_t *out)
{
    uint16_t index[64] = {0};
    uint8_t *o = out;
    uint16_t prev = 0;     // native order
    int run = 0;
    for (int y = 0; y < h; y++)
    {
        const uint16_t *row = src + (size_t)y * stride;
        for (int x = 0; x < w; x++)
        {
            uint16_t c = Q16_SWAP(row[x]);
            if (c == prev)
            {
                run++;
                if (run == 4160) { *o++ = 0xE0 | ((run - 65) >> 8); *o++ = (run - 65) & 0xFF; run = 0; }
                continue;
            }
            if (run)
            {
                if (run <= 64) *o++ = 0x40 | (run - 1);
                else { *o++ = 0xE0 | ((run - 65) >> 8); *o++ = (run - 65) & 0xFF; }
                run = 0;
            }
            int h6 = Q16_HASH(c);
            if (index[h6] == c) { *o++ = h6; prev = c; continue; }
            index[h6] = c;
            int dr = (int)(c >> 11) - (int)(prev >> 11);
            int dg = (int)((c >> 5) & 63) - (int)((prev >> 5) & 63);
            int db = (int)(c & 31) - (int)(prev & 31);
            if (dr >= -2 && dr <= 1 && dg >= -2 && dg <= 1 && db >= -2 && db <= 1)
                *o++ = 0x80 | ((dr + 2) << 4) | ((dg + 2) << 2) | (db + 2);
            else
            {
                int hg = dg >> 1, rr = dr - hg, bb = db - hg;   // (>> on a negative number rounds down: same on both sides)
                if (dg >= -16 && dg <= 15 && rr >= -8 && rr <= 7 && bb >= -8 && bb <= 7)
                {
                    *o++ = 0xC0 | (dg + 16);
                    *o++ = ((rr + 8) << 4) | (bb + 8);
                }
                else { *o++ = 0xF0; *o++ = c >> 8; *o++ = c & 0xFF; }
            }
            prev = c;
        }
    }
    if (run)
    {
        if (run <= 64) *o++ = 0x40 | (run - 1);
        else { *o++ = 0xE0 | ((run - 65) >> 8); *o++ = (run - 65) & 0xFF; }
    }
    return o - out;
}

// unpacks into dst (row length stride pixels). Returns the number of pixels made (w*h when the data was right).
static inline int q16_decode(const uint8_t *in, size_t len, uint16_t *dst, int stride, int w, int h)
{
    uint16_t index[64] = {0};
    const uint8_t *p = in, *end = in + len;
    uint16_t prev = 0, out = 0;    // prev native, out = framebuffer order
    int total = w * h, n = 0, x = 0;
    uint16_t *row = dst;
    while (n < total && p < end)
    {
        uint8_t b = *p++;
        int count = 1;
        if (b < 0x40) prev = index[b];
        else if (b < 0x80) count = (b & 63) + 1;
        else if (b < 0xC0)
        {
            int r = (prev >> 11) + ((b >> 4) & 3) - 2, g = ((prev >> 5) & 63) + ((b >> 2) & 3) - 2, bl = (prev & 31) + (b & 3) - 2;
            prev = (uint16_t)(((r & 31) << 11) | ((g & 63) << 5) | (bl & 31));
            index[Q16_HASH(prev)] = prev;
        }
        else if (b < 0xE0)
        {
            if (p >= end) break;
            int dg = (b & 31) - 16, hg = dg >> 1, rb = *p++;
            int r = (prev >> 11) + hg + (rb >> 4) - 8, g = ((prev >> 5) & 63) + dg, bl = (prev & 31) + hg + (rb & 15) - 8;
            prev = (uint16_t)(((r & 31) << 11) | ((g & 63) << 5) | (bl & 31));
            index[Q16_HASH(prev)] = prev;
        }
        else if (b < 0xF0)
        {
            if (p >= end) break;
            count = (((b & 15) << 8) | *p++) + 65;
        }
        else if (b == 0xF0)
        {
            if (p + 2 > end) break;
            prev = (uint16_t)((p[0] << 8) | p[1]);
            p += 2;
            index[Q16_HASH(prev)] = prev;
        }
        else break;   // not a code: broken data
        out = Q16_SWAP(prev);
        if (count > total - n) count = total - n;
        n += count;
        while (count--)
        {
            row[x++] = out;
            if (x == w) { x = 0; row += stride; }
        }
    }
    return n;
}
