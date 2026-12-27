// Native test of sensor registration and the optional 0330 build experiment.
// Compile with -ffunction-sections -fdata-sections -Wl,--gc-sections, once with
// -DWIIMOTE_GYRO_TEST_0330 and once without it.
#include "../wiimote_gyro.cpp"
#include <assert.h>
#include <stdarg.h>
#include <errno.h>

cfg_t cfg = {};
static unsigned vendor = 0x057e, product = 0x0306;
static bool identity_available = true;

extern "C" int ioctl(int, unsigned long request, ...) noexcept
{
    if (request != EVIOCGID || !identity_available) { errno = ENOTTY; return -1; }
    va_list args; va_start(args, request);
    auto *id = va_arg(args, struct input_id *);
    va_end(args);
    *id = {};
    id->vendor = vendor; id->product = product;
    return 0;
}

static int registered_direction(unsigned vid, unsigned pid, bool available = true)
{
    vendor = vid; product = pid; identity_available = available;
    wiimote_gyro_reset();
    assert(wiimote_gyro_add(100, "00:11:22:33:44:55"));
    return sensors[0].state.axis_direction;
}

int main()
{
    cfg.wiimote_gyro = 1;
    assert(registered_direction(0x057e, 0x0306) == 1);
#ifdef WIIMOTE_GYRO_TEST_0330
    assert(registered_direction(0x057e, 0x0330) == -1);
#else
    assert(registered_direction(0x057e, 0x0330) == 1);
#endif
    assert(registered_direction(0x1234, 0x0330) == 1);
    assert(registered_direction(0x057e, 0x0330, false) == 1);

    const int rest[3] = {100, 350, 640}, acceleration[3] = {0, 0, 100};
    const int points[2][2] = {{400, 384}, {624, 384}};
    for (int axis = 0; axis < 3; ++axis) {
        wiimote_gyro_state normal, reversed;
        normal.reset(); reversed.reset(); reversed.axis_direction = -1;
        for (int i = 0; i < 80; ++i) {
            uint64_t now = 1000000 + i * 8000;
            normal.sample(rest, now, acceleration);
            reversed.sample(rest, now, acceleration);
        }
        assert(normal.ready && reversed.ready);
        for (int a = 0; a < 3; ++a) assert(normal.bias[a] == reversed.bias[a] && normal.bias[a] == rest[a]);
        normal.anchor(points, 1632000); reversed.anchor(points, 1632000);
        int motion[3] = {rest[0], rest[1], rest[2]}; motion[axis] += 5000;
        normal.sample(motion, 1656000); reversed.sample(motion, 1656000);
        assert(fabs(normal.q[0] - reversed.q[0]) < 1e-12);
        for (int a = 1; a < 4; ++a) assert(fabs(normal.q[a] + reversed.q[a]) < 1e-12);
        int a[2][2], b[2][2];
        assert(normal.predict(1656000, 5000, a) && reversed.predict(1656000, 5000, b));
        if (axis == 0) assert(a[0][0] > points[0][0] && b[0][0] < points[0][0]);
        if (axis == 1) assert(a[0][1] > points[0][1] && b[0][1] < points[0][1]);
        if (axis == 2) assert(a[0][1] > points[0][1] && b[0][1] < points[0][1]);
    }
    puts("Gyro direction tests passed: PID selection, fallback, bias, all axes and unchanged rotation magnitude.");
}
