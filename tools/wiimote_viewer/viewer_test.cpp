#define main viewer_application_main
#include "viewer.cpp"
#undef main
#include <cassert>
#include "gyro_analysis_test.h"

static void check_framebuffer(unsigned w, unsigned h, unsigned bits, bool swap)
{
    Framebuffer fb;
    fb.v.xres = w; fb.v.yres = h; fb.v.xoffset = 3; fb.v.yoffset = 2;
    fb.v.bits_per_pixel = bits;
    fb.v.red = {swap ? 0u : (bits == 32 ? 16u : 11u), bits == 32 ? 8u : 5u, 0};
    fb.v.green = {bits == 32 ? 8u : 5u, bits == 32 ? 8u : 6u, 0};
    fb.v.blue = {swap ? (bits == 32 ? 16u : 11u) : 0u, bits == 32 ? 8u : 5u, 0};
    fb.v.transp = bits == 32 ? fb_bitfield{24, 8, 0} : fb_bitfield{0, 0, 0};
    unsigned bytes = bits / 8;
    fb.f.line_length = (w + 7) * bytes + 16;
    fb.f.smem_len = (h + 5) * fb.f.line_length;
    void *p = mmap(nullptr, fb.f.smem_len, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
    assert(p != MAP_FAILED);
    fb.memory = static_cast<unsigned char *>(p);
    fb.original.assign(fb.f.smem_len, 0xa5);
    memcpy(fb.memory, fb.original.data(), fb.original.size());
    fb.prepare();
    Canvas canvas;
    std::vector<unsigned char> expected = fb.original;
    auto verify = [&](const Canvas &image) {
        unsigned width = std::min(w, h * W / H), height = width * H / W;
        unsigned left = (w - width) / 2, top = (h - height) / 2;
        // Independent, full-frame reference using the original forward map.
        for (unsigned y = 0; y < h; ++y) for (unsigned x = 0; x < w; ++x) {
            uint32_t colour = bg;
            if (x >= left && x < left + width && y >= top && y < top + height)
                colour = image.pixels[((y - top) * H / height) * W + (x - left) * W / width];
            uint32_t packed = fb.pack(colour);
            memcpy(expected.data() + (y + fb.v.yoffset) * fb.f.line_length + (x + fb.v.xoffset) * bytes, &packed, bytes);
        }
        assert(!memcmp(fb.memory, expected.data(), expected.size()));
    };
    for (unsigned frame = 0; frame < 5; ++frame) {
        // Exercise erasure, both edges, unsampled pixels and distant spans.
        if (frame == 1) {
            canvas.rect(0, 0, 33, 17, colours[0]);
            canvas.rect(750, 580, 50, 20, colours[1]);
            canvas.line(23, 70, 590, 333, white);
        }
        if (frame == 2) canvas = Canvas();
        if (frame == 3) { canvas.pixel(799, 599, colours[2]); canvas.pixel(1, 1, white); }
        fb.show(canvas);
        verify(canvas);
    }
    // An unchanged frame must make no framebuffer writes at all.
    assert(!mprotect(fb.memory, fb.f.smem_len, PROT_READ));
    fb.show(canvas);
    assert(!mprotect(fb.memory, fb.f.smem_len, PROT_READ | PROT_WRITE));

    Renderer renderer;
    Tracking tracking;
    input_event button = {};
    button.type = EV_KEY; button.value = 1;
    for (unsigned code : {BTN_A, BTN_B, BTN_1, BTN_2, KEY_ENTER, KEY_ESC}) {
        button.code = code; tracking.handle_button(button); assert(!stopping);
    }
    button.code = BTN_MODE; button.value = 0;
    tracking.handle_button(button); assert(!stopping);
    button.value = 2; tracking.handle_button(button); assert(!stopping);
    button.value = 1; tracking.handle_button(button); assert(stopping); stopping = 0;
    button.code = KEY_HOME; tracking.handle_button(button); assert(stopping); stopping = 0;
    std::vector<uint32_t> last_details;
    for (unsigned frame = 0; frame < 8; ++frame) {
        uint64_t now = frame * 16;
        // Move markers to camera edges, lose tracking, then mirror/reacquire.
        tracking.ir.point[0][0] = frame * 146; tracking.ir.point[0][1] = frame * 100;
        tracking.ir.point[1][0] = 1023 - frame * 146; tracking.ir.point[1][1] = 767 - frame * 100;
        if (frame == 2) tracking.ir.point[1][1] = 1023;
        tracking.ir.changed = true; tracking.resolve();
        tracking.gyro_view = frame >= 3 && frame < 7;
        tracking.gyro.fresh = tracking.gyro.have_pair = tracking.gyro.calibration.ready = true;
        tracking.gyro.overlay_valid = true;
        for (int a = 0; a < 3; ++a) tracking.gyro.rate[a] = (frame % 2 ? -1 : 1) * (a + 1) * 10;
        for (int i = 0; i < 2; ++i) for (int a = 0; a < 2; ++a) tracking.gyro.latest_pair[i][a] = tracking.ir.previous[i][a];
        tracking.gyro.overlay_pair = tracking.gyro.latest_pair;
        tracking.gyro.overlay_pair[0][0] += 12;
        bool mirror = frame >= 4;
        renderer.show(fb, tracking, mirror, 1, now);
        Canvas reference = render(tracking, mirror, 1, now);
        for (unsigned y = plot_top; y < plot_bottom; ++y)
            assert(!memcmp(&renderer.canvas.pixels[y * W + plot_left], &reference.pixels[y * W + plot_left],
                (plot_right - plot_left) * sizeof(uint32_t)));
        if (!frame) last_details.assign(renderer.canvas.pixels.begin() + plot_bottom * W, renderer.canvas.pixels.end());
        if (frame == 1) assert(std::equal(last_details.begin(), last_details.end(), renderer.canvas.pixels.begin() + plot_bottom * W));
        if (!frame || frame == 4) assert(renderer.canvas.pixels == reference.pixels);
        verify(renderer.canvas); // Partial transfers must match a full redraw.
    }
}

int main()
{
    check_gyro_analysis();
    FrameClock clock;
    for (int i = 0; i < 600; ++i) clock.advance(clock.next);
    assert(clock.next == 10000000 && clock.fraction == 0);
    clock.advance(10300000);
    assert(clock.next > 10300000 && clock.next <= 10316667);
    Keyboard keyboard;
    assert(keyboard.feed('m', 0) == Keyboard::MIRROR);
    assert(keyboard.feed('M', 1) == Keyboard::MIRROR);
    assert(keyboard.feed(27, 10) == Keyboard::NONE);
    assert(keyboard.expire(60) == Keyboard::NONE);
    assert(keyboard.feed('m', 70) == Keyboard::MIRROR); // Alt+M, split reads.
    assert(keyboard.expire(200) == Keyboard::NONE);
    for (const std::string sequence : {"\033[A", "\033OP", "\033[[A", "\033[1;5M", "\033[15~"}) {
        uint64_t now = 300;
        for (unsigned char ch : sequence) assert(keyboard.feed(ch, now++) == Keyboard::NONE);
        assert(keyboard.expire(500) == Keyboard::NONE);
        assert(keyboard.feed('m', 501) == Keyboard::MIRROR);
    }
    assert(keyboard.feed(27, 600) == Keyboard::NONE);
    assert(keyboard.feed('[', 601) == Keyboard::NONE);
    assert(keyboard.expire(702) == Keyboard::NONE); // Incomplete sequence.
    assert(keyboard.feed('m', 703) == Keyboard::MIRROR);
    assert(keyboard.feed(27, 800) == Keyboard::NONE);
    assert(keyboard.expire(899) == Keyboard::NONE);
    assert(keyboard.expire(900) == Keyboard::QUIT); // Actual Escape still exits.
    assert(keyboard.feed('q', 901) == Keyboard::QUIT);
    assert(keyboard.feed(3, 902) == Keyboard::QUIT); // Ctrl+C in raw mode.
    assert(keyboard.feed('n', 903) == Keyboard::NEXT);
    assert(keyboard.feed('r', 904) == Keyboard::RESET);
    assert(keyboard.feed('g', 905) == Keyboard::GYRO);
    assert(keyboard.feed('c', 906) == Keyboard::CALIBRATE);
    assert(keyboard.feed('s', 907) == Keyboard::SAVE);
    for (auto size : {std::pair<unsigned, unsigned>{1920, 1080}, {640, 240}, {803, 607}, {320, 240}})
        for (unsigned bits : {16, 32}) for (bool swap : {false, true})
            check_framebuffer(size.first, size.second, bits, swap);
    // A nonblocking pipe exercises the actual evdev event consumer without
    // requiring Bluetooth hardware or creating system input devices.
    int channel[2];
    assert(!pipe2(channel, O_NONBLOCK | O_CLOEXEC));
    Tracking tracking;
    tracking.fd = channel[0];
    auto event = [&](unsigned type, unsigned code, int value) {
        input_event e = {};
        e.type = type; e.code = code; e.value = value;
        assert(write(channel[1], &e, sizeof(e)) == sizeof(e));
    };
    event(EV_ABS, ABS_HAT0X, 300); event(EV_ABS, ABS_HAT0Y, 330);
    event(EV_ABS, ABS_HAT1X, 700); event(EV_ABS, ABS_HAT1Y, 400);
    tracking.read_events();
    assert(!tracking.ir.have_pair); // Wait for the complete input report.
    event(EV_SYN, SYN_REPORT, 0); tracking.read_events();
    assert(tracking.ir.have_pair && tracking.reports == 1);
    assert(tracking.ir.previous[0][0] == 300 && tracking.ir.previous[1][0] == 700);

    // An extra source is displayed, while continuity keeps the original pair.
    event(EV_ABS, ABS_HAT2X, 900); event(EV_ABS, ABS_HAT2Y, 100);
    event(EV_SYN, SYN_REPORT, 0); tracking.read_events();
    assert(tracking.ir.previous[0][0] == 300 && tracking.ir.previous[1][0] == 700);
    assert(wiimote_ir_state::visible(tracking.ir.point[2]));
    Canvas frame = render(tracking, false, 1, milliseconds());
    assert(frame.pixels[144 * W + 566] == colours[2]);

    // Tracking must stop with only one point and recover with a fresh pair.
    event(EV_ABS, ABS_HAT1X, 1023); event(EV_ABS, ABS_HAT1Y, 1023);
    event(EV_ABS, ABS_HAT2X, 1023); event(EV_ABS, ABS_HAT2Y, 1023);
    event(EV_SYN, SYN_REPORT, 0); tracking.read_events();
    assert(!tracking.ir.have_pair);
    event(EV_ABS, ABS_HAT1X, 700); event(EV_ABS, ABS_HAT1Y, 400);
    event(EV_SYN, SYN_REPORT, 0); tracking.read_events();
    assert(tracking.ir.have_pair);

    // A dropped event stream requires a kernel snapshot. A failed snapshot
    // disconnects cleanly instead of rendering a partly updated/stale pair.
    event(EV_SYN, SYN_DROPPED, 0);
    event(EV_ABS, ABS_HAT0X, 900);
    event(EV_SYN, SYN_REPORT, 0); tracking.read_events();
    assert(tracking.fd == -1 && !tracking.ir.have_pair);
    assert(fcntl(channel[0], F_GETFD) == -1 && errno == EBADF);
    close(channel[1]);
    puts("Viewer keyboard, input and framebuffer tests passed.");
}
