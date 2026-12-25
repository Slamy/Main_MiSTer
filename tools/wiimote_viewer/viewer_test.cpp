#define main viewer_application_main
#include "viewer.cpp"
#undef main
#include <cassert>

int main()
{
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
    puts("Viewer event, pair selection, tracking loss, rendering and cleanup tests passed.");
}
