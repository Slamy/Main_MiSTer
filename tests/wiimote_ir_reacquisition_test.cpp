// Native regression test; compile with function/data sections and --gc-sections.
#include "../wiimote_input.cpp"
#include <assert.h>
#include <stdarg.h>
#include <errno.h>
#include <initializer_list>

cfg_t cfg = {};
devInput input[NUMDEV] = {};
struct pollfd pool[NUMDEV + 3] = {};
static uint64_t test_time = 1000000;
static int acceleration[3] = {0, 0, 100};
static int calibration_samples = 0, aim_y = 0;

extern "C" int clock_gettime(clockid_t, struct timespec *t) noexcept
{
    t->tv_sec = test_time / 1000000; t->tv_nsec = (test_time % 1000000) * 1000;
    return 0;
}
extern "C" int ioctl(int, unsigned long request, ...) noexcept
{
    for (unsigned a = 0; a < 3; ++a) if (request == EVIOCGABS(ABS_RX + a)) {
        va_list args; va_start(args, request);
        auto *info = va_arg(args, struct input_absinfo *); va_end(args);
        *info = {}; info->value = acceleration[a]; return 0;
    }
    errno = ENOTTY; return -1;
}
char user_io_osd_is_visible() { return 0; }
int menu_lightgun_cb(int, uint16_t, uint16_t, int) { ++calibration_samples; return 0; }
void wiimote_gyro_reset() {}
void wiimote_gyro_anchor(int, const int [2][2]) {}
void wiimote_gyro_lost(int) {}
void wiimote_gyro_poll(bool) {}
bool wiimote_gyro_predict(int, int [2][2]) { return false; }
static void aim(struct input_event *event, struct input_absinfo *, int, bool)
{ if (event->code == 1) aim_y = event->value; }
static void event(unsigned type, unsigned code, int value)
{
    struct input_event e = {}; e.type = type; e.code = code; e.value = value;
    wiimote_input_process(0, 0, e, aim);
}
static void frame(int y)
{
    event(EV_ABS, ABS_HAT0X, 400); event(EV_ABS, ABS_HAT0Y, y);
    event(EV_ABS, ABS_HAT1X, 624); event(EV_ABS, ABS_HAT1Y, y);
    event(EV_SYN, SYN_REPORT, 0);
}
static void poll_frames(int count)
{ for (int i = 0; i < count; ++i) { test_time += 10000; wiimote_input_poll(aim); } }

int main()
{
    wiimote_input_reset();
    snprintf(input[0].mac, sizeof(input[0].mac), "00:11:22:33:44:55");
    input[0].bind = 0;
    assert(wiimote_input_add_accelerometer(13, input[0].mac));
    auto &ir = wiimote_ir[0]; ir.active = true;
    frame(700); poll_frames(11);
    assert(ir.orientation_resolved && ir.previous[0][0] == 400);

    // Lose the emitters at the bottom, return during a short opposite-gravity
    // impulse, then settle. The previous code locked the aim upside down here.
    frame(1023); test_time += 10000; acceleration[2] = -100;
    frame(400); poll_frames(3);
    assert(!ir.orientation_resolved && ir.previous[0][0] == 400 && aim_y > 384);
    acceleration[2] = 100; poll_frames(11);
    assert(ir.orientation_resolved && ir.previous[0][0] == 400 && aim_y > 384);

    // Real upside-down reacquisition must still work, even if a steady IR pair
    // produces no more events. Polling corrects aim without fabricating F10 data.
    frame(1023); test_time += 10000; acceleration[2] = -100;
    frame(400);
    int samples = calibration_samples;
    poll_frames(11);
    assert(ir.orientation_resolved && ir.previous[0][0] == 624 && aim_y < 384);
    assert(calibration_samples == samples);

    // Never consume incomplete IR reports while confirming gravity.
    ir.orientation_resolved = false; ir.clear_gravity();
    event(EV_ABS, ABS_HAT0Y, 500);
    poll_frames(12);
    assert(ir.changed && !ir.orientation_resolved && !ir.gravity_samples);

    // Both side orientations still resolve from steady native acceleration.
    for (int sign : {-1, 1}) {
        wiimote_ir_state side; side.reset(); int x,y;
        for (int n = 0; n < 12; ++n) {
            side.set_gravity(sign * 100, 0, 0, 1000000 + n * 10000);
            side.update(ABS_HAT0X, 512); side.update(ABS_HAT0Y, 300);
            side.update(ABS_HAT1X, 512); side.update(ABS_HAT1Y, 500);
            assert(side.report(x,y));
        }
        assert(side.orientation_resolved && sign * (side.previous[1][1] - side.previous[0][1]) > 0);
    }
    wiimote_ir_state gravity; gravity.reset();
    for (int n = 0; n < 100; ++n) gravity.set_gravity(0,0,-100,1000000);
    assert(!gravity.gravity_valid); // Queued samples at one time are not stability.
    gravity.set_gravity(0,0,-100,1200000);
    assert(!gravity.gravity_valid); // A long gap restarts confirmation.
    gravity.set_gravity(0,0,200,1210000);
    assert(!gravity.gravity_samples); // Reject strong acceleration.
    puts("IR reacquisition tests passed: fast return, transient gravity, upside down, both sides, steady IR polling and F10 isolation.");
}
