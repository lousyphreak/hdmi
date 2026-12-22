// Switches the hdmi module between video modes at runtime and compares every TMDS character with a
// model of the signal, then decodes and checks every packet.
#include "Vruntime_tb.h"
#include "verilated.h"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>

struct Mode {
    const char *name;
    double pixel_mhz;
    int ha, hf, hs, ht, va, vf, vs, vt;
    bool hpos, vpos;
    int vic, range;
    bool dvi;
};

// CTA-861 and VESA DMT/CVT timings as an EDID would list them.
static const Mode modes[] = {
    {"640x480@60 (VIC 1)", 25.2, 640, 16, 96, 800, 480, 10, 2, 525, 0, 0, 1, 0, 0},
    {"1280x720@60 (VIC 4)", 74.25, 1280, 110, 40, 1650, 720, 5, 5, 750, 1, 1, 4, 2, 0},
    {"720x400@70", 28.322, 720, 18, 108, 900, 400, 12, 2, 449, 0, 1, 0, 0, 0},
    {"720x480@60 (VIC 3)", 27.0, 720, 16, 62, 858, 480, 9, 6, 525, 0, 0, 3, 0, 0},
    {"720x576@50 (VIC 17)", 27.0, 720, 12, 64, 864, 576, 5, 5, 625, 0, 0, 17, 0, 0},
    {"800x600@60", 40.0, 800, 40, 128, 1056, 600, 1, 4, 628, 1, 1, 0, 0, 0},
    {"800x600@60 DVI", 40.0, 800, 40, 128, 1056, 600, 1, 4, 628, 1, 1, 0, 0, 1},
    {"1024x768@60", 65.0, 1024, 24, 136, 1344, 768, 3, 6, 806, 0, 0, 0, 0, 0},
    {"1280x720@50 (VIC 19)", 74.25, 1280, 440, 40, 1980, 720, 5, 5, 750, 1, 1, 19, 1, 0},
    {"1366x768@60", 85.5, 1366, 70, 143, 1792, 768, 3, 3, 798, 1, 1, 0, 0, 0},
    {"1366x768@60 RB", 72.0, 1366, 14, 56, 1500, 768, 1, 3, 800, 1, 1, 0, 0, 0},
    {"1280x1024@60", 108.0, 1280, 48, 112, 1688, 1024, 1, 3, 1066, 1, 1, 0, 0, 0},
    {"1400x1050@60", 121.75, 1400, 88, 144, 1864, 1050, 3, 4, 1089, 0, 1, 0, 0, 0},
    {"1440x900@60", 106.5, 1440, 80, 152, 1904, 900, 3, 6, 934, 0, 1, 0, 0, 0},
    {"1680x1050@60", 146.25, 1680, 104, 176, 2240, 1050, 3, 6, 1089, 0, 1, 0, 0, 0},
    {"1600x1200@60", 162.0, 1600, 64, 192, 2160, 1200, 1, 3, 1250, 1, 1, 0, 0, 0},
    {"1920x1080@60 (VIC 16)", 148.5, 1920, 88, 44, 2200, 1080, 4, 5, 1125, 1, 1, 16, 2, 0},
    {"1920x1080@60 DVI", 148.5, 1920, 88, 44, 2200, 1080, 4, 5, 1125, 1, 1, 0, 0, 1},
    {"1920x1080@30 (VIC 34)", 74.25, 1920, 88, 44, 2200, 1080, 4, 5, 1125, 1, 1, 34, 0, 0},
    {"1920x1080@60 RBv2", 133.32, 1920, 8, 32, 2000, 1080, 17, 8, 1111, 1, 0, 0, 0, 0},
    {"1920x1200@60 RB", 154.0, 1920, 48, 32, 2080, 1200, 3, 6, 1235, 1, 0, 0, 0, 0},
    // Too little blanking for a packet: video must still be correct.
    {"640x480, 60 blank", 25.2, 640, 8, 32, 700, 480, 10, 2, 525, 0, 0, 0, 0, 0},
    {"640x480@60 again", 25.2, 640, 16, 96, 800, 480, 10, 2, 525, 0, 0, 1, 0, 0},
};

static const int CTL[4] = {0x354, 0x0AB, 0x154, 0x2AB};
static const int TERC4[16] = {0x29C, 0x263, 0x2E4, 0x2E2, 0x171, 0x11E, 0x18E, 0x13C,
                              0x2CC, 0x139, 0x19C, 0x2C6, 0x28E, 0x271, 0x163, 0x2C3};

static int terc4_decode(int symbol)
{
    for (int i = 0; i < 16; i++)
        if (TERC4[i] == symbol)
            return i;
    return -1;
}

static int video_decode(int symbol)
{
    int d = symbol & 0x200 ? ~symbol & 0xFF : symbol & 0xFF;
    int out = d & 1;
    for (int i = 1; i < 8; i++)
        out |= ((((d >> i) ^ (d >> (i - 1))) & 1) ^ (symbol & 0x100 ? 0 : 1)) << i;
    return out;
}

static uint8_t ecc(const uint8_t *bytes, int count)
{
    uint8_t e = 0;
    for (int i = 0; i < count * 8; i++)
        e = (e >> 1) ^ (((e ^ (bytes[i / 8] >> (i % 8))) & 1) ? 0x83 : 0);
    return e;
}

static Vruntime_tb *top;
static double now_ps, next_pixel_ps, next_audio_ps;
static const double AUDIO_HALF_PS = 1e12 / 48000 / 2;
static int errors;

#define CHECK(condition, ...)                                      \
    do {                                                           \
        if (!(condition) && errors++ < 20) {                       \
            printf("  ERROR: " __VA_ARGS__);                       \
            printf("\n");                                          \
        }                                                          \
    } while (0)

static void audio_until(double time)
{
    while (next_audio_ps <= time) {
        now_ps = next_audio_ps;
        top->clk_audio = !top->clk_audio;
        top->eval();
        if (!top->clk_audio) // Change the sample away from the active edge
            top->audio_sample++;
        next_audio_ps += AUDIO_HALF_PS;
    }
    now_ps = time;
}

static void pixel_clock(double period_ps)
{
    audio_until(next_pixel_ps);
    top->clk_pixel = 1;
    top->eval();
    audio_until(next_pixel_ps + period_ps / 2);
    top->clk_pixel = 0;
    top->eval();
    next_pixel_ps += period_ps;
}

static void set_mode(const Mode &m)
{
    top->h_active = m.ha, top->h_front = m.hf, top->h_sync = m.hs, top->h_total = m.ht;
    top->v_active = m.va, top->v_front = m.vf, top->v_sync = m.vs, top->v_total = m.vt;
    top->hsync_positive = m.hpos, top->vsync_positive = m.vpos;
    top->video_id_code = m.vic, top->rgb_quantization_range = m.range, top->dvi = m.dvi;
}

struct Packets {
    long total, cts, samples, avi, spd, audio_info;
    int cts_min, cts_max;
    bool have_sample;
    uint16_t last_sample;
    int frame;
};

static void check_packet(const Mode &m, const uint8_t *hb, const uint8_t sb[4][8], Packets &p)
{
    p.total++;
    CHECK(ecc(hb, 3) == hb[3], "header ECC");
    for (int i = 0; i < 4; i++)
        CHECK(ecc(sb[i], 7) == sb[i][7], "subpacket %d ECC", i);
    if (hb[0] >= 0x80) {
        uint8_t sum = hb[0] + hb[1] + hb[2];
        for (int i = 0; i < 28; i++)
            sum += sb[i / 7][i % 7];
        CHECK(sum == 0, "InfoFrame %02x checksum", hb[0]);
    }
    switch (hb[0]) {
    case 0x00:
        break;
    case 0x01: {
        int cts = (sb[0][1] & 15) << 16 | sb[0][2] << 8 | sb[0][3];
        int n = (sb[0][4] & 15) << 16 | sb[0][5] << 8 | sb[0][6];
        CHECK(n == 6144, "N = %d", n);
        CHECK(fabs(cts - m.pixel_mhz * 1000) <= 1.0, "CTS = %d", cts);
        if (!p.cts++)
            p.cts_min = p.cts_max = cts;
        p.cts_min = cts < p.cts_min ? cts : p.cts_min;
        p.cts_max = cts > p.cts_max ? cts : p.cts_max;
        break;
    }
    case 0x02:
        CHECK((hb[1] & 15) == 15, "samples present = %x", hb[1]);
        for (int i = 0; i < 4; i++) {
            uint16_t left = sb[i][1] | sb[i][2] << 8, right = sb[i][4] | sb[i][5] << 8;
            CHECK(right == (uint16_t)~left, "left %04x and right %04x are from different samples", left, right);
            CHECK(!p.have_sample || left == (uint16_t)(p.last_sample + 1), "sample %04x follows %04x", left, p.last_sample);
            CHECK(((hb[2] >> (4 + i)) & 1) == (p.frame == 0), "B bit in IEC 60958 frame %d", p.frame);
            p.have_sample = true, p.last_sample = left, p.frame = (p.frame + 1) % 192, p.samples++;
        }
        break;
    case 0x82:
        CHECK(sb[0][4] == m.vic, "AVI VIC = %d", sb[0][4]);
        CHECK(((sb[0][3] >> 2) & 3) == m.range, "AVI quantization range = %d", (sb[0][3] >> 2) & 3);
        p.avi++;
        break;
    case 0x83:
        p.spd++;
        break;
    case 0x84:
        p.audio_info++;
        break;
    default:
        CHECK(false, "packet type %02x", hb[0]);
    }
}

static void run_mode(const Mode &m, const Mode &decoy, int frames)
{
    const double period = 1e6 / m.pixel_mhz;
    const int errors_before = errors;

    // The pixel clock stops while it is being reconfigured, the audio clock does not.
    top->reset = 1;
    for (int i = 0; i < 3; i++)
        pixel_clock(period * 1.7);
    set_mode(m);
    next_pixel_ps += 123.4567e6;
    for (int i = 0; i < 4; i++) // The documented minimum
        pixel_clock(period);
    top->reset = 0;
    CHECK(top->frame_width == m.ht && top->frame_height == m.vt && top->screen_width == m.ha && top->screen_height == m.va, "size outputs");

    const int blank = m.ht - m.ha;
    const int packets_per_line = m.dvi || blank < 62 ? 0 : (blank - 30) / 32 > 18 ? 18 : (blank - 30) / 32;
    const int island = m.ha + 14, island_end = island + 32 * packets_per_line;
    const long frame = (long)m.ht * m.vt;
    const long vsync_start = (long)(m.va + m.vf - 1) * m.ht + m.ha + m.hf, vsync_end = vsync_start + (long)m.vs * m.ht;
    uint8_t hb[4] = {}, sb[4][8] = {};
    Packets p = {};

    pixel_clock(period), pixel_clock(period); // Pipeline delay
    for (long n = 0; n < frame * frames; n++) {
        if (n == frame / 3)
            set_mode(decoy); // Must be ignored without a reset
        pixel_clock(period);
        const long pos = n % frame;
        const int x = pos % m.ht, y = pos / m.ht;
        const int sync = (x >= m.ha + m.hf && x < m.ha + m.hf + m.hs) == m.hpos | ((pos >= vsync_start && pos < vsync_end) == m.vpos) << 1;
        const bool video_follows = y == m.vt - 1 || y < m.va - 1;
        const int s0 = top->tmds[0], s1 = top->tmds[1], s2 = top->tmds[2];

        if (x < m.ha && y < m.va) {
            const int b = ((x & 255) + (x >> 8)) & 255, g = y & 255, r = (x ^ y) & 255;
            CHECK(video_decode(s0) == b && video_decode(s1) == g && video_decode(s2) == r, "pixel at %d,%d", x, y);
        } else if (!m.dvi && video_follows && x >= m.ht - 2) {
            CHECK(s0 == 0x2CC && s1 == 0x133 && s2 == 0x2CC, "video guard band at %d,%d", x, y);
        } else if (packets_per_line && ((x >= island - 2 && x < island) || (x >= island_end && x < island_end + 2))) {
            CHECK(s0 == TERC4[12 | sync] && s1 == 0x133 && s2 == 0x133, "data island guard band at %d,%d", x, y);
        } else if (packets_per_line && x >= island && x < island_end) {
            const int i = (x - island) % 32;
            const int d0 = terc4_decode(s0), d1 = terc4_decode(s1), d2 = terc4_decode(s2);
            CHECK(d0 >= 0 && d1 >= 0 && d2 >= 0, "not TERC4 at %d,%d", x, y);
            CHECK((d0 & 3) == sync, "sync in data island at %d,%d", x, y);
            CHECK((d0 >> 3) == (x != island), "channel 0 D3 at %d,%d", x, y);
            if (i % 8 == 0)
                hb[i / 8] = 0;
            hb[i / 8] |= ((d0 >> 2) & 1) << (i % 8);
            for (int j = 0; j < 4; j++) {
                if (i % 4 == 0)
                    sb[j][i / 4] = 0;
                sb[j][i / 4] |= (((d1 >> j) & 1) | ((d2 >> j) & 1) << 1) << (i % 4 * 2);
            }
            if (i == 31)
                check_packet(m, hb, sb, p);
        } else {
            const bool video_preamble = !m.dvi && video_follows && x >= m.ht - 10;
            const bool data_preamble = packets_per_line && x >= island - 10 && x < island - 2;
            CHECK(s0 == CTL[sync], "sync at %d,%d: %03x, expected %03x", x, y, s0, CTL[sync]);
            CHECK(s1 == CTL[video_preamble || data_preamble] && s2 == CTL[data_preamble], "preamble at %d,%d", x, y);
        }
    }

    if (packets_per_line) {
        const double ms = frame * frames * period / 1e9;
        // Once after the reset and once after the active area of each frame
        CHECK(p.avi == frames + 1 && p.spd == frames + 1 && p.audio_info == frames + 1, "InfoFrames: %ld AVI, %ld SPD, %ld audio in %d frames", p.avi, p.spd, p.audio_info, frames);
        CHECK(fabs(p.cts - ms) < 3, "%ld CTS packets in %.1f ms", p.cts, ms);
        CHECK(fabs(p.samples - ms * 48) < 12, "%ld audio samples in %.1f ms", p.samples, ms);
    }
    printf("%-4s %-24s %2d packets/line, CTS %d-%d, %ld samples\n", errors == errors_before ? "ok" : "FAIL", m.name, packets_per_line, p.cts_min, p.cts_max, p.samples);
}

int main(int argc, char **argv)
{
    Verilated::commandArgs(argc, argv);
    top = new Vruntime_tb;
    next_audio_ps = 1234.5;
    const int count = sizeof(modes) / sizeof(*modes);
    for (int i = 0; i < count; i++)
        run_mode(modes[i], modes[(i + 5) % count], 2);
    printf("%d errors\n", errors);
    return errors != 0;
}
