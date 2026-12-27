// Standalone diagnostic: reuse MiSTer's pair selection without its input stack.
#include "../../wiimote_ir.h"
#include "gyro_analysis.h"
#include "font.h"
#include <linux/fb.h>
#include <linux/kd.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <fcntl.h>
#include <unistd.h>
#include <poll.h>
#include <termios.h>
#include <dirent.h>
#include <signal.h>
#include <chrono>
#include <algorithm>
#include <array>
#include <cstdio>
#include <cstring>
#include <cstdlib>
#include <cerrno>
#include <string>
#include <vector>
#include <stdexcept>

static volatile sig_atomic_t stopping = 0;
static void stop(int) { stopping = 1; }
static uint64_t milliseconds()
{
    return std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
static uint64_t microseconds()
{
    return std::chrono::duration_cast<std::chrono::microseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
struct FrameClock {
    uint64_t next = 0;
    unsigned fraction = 0;
    void advance(uint64_t now) {
        // Exactly 60 deadlines per second, without drifting to 62.5 Hz (16 ms)
        // or adding rendering time to the next interval. Skip missed frames.
        do {
            next += 16666;
            fraction += 40;
            if (fraction >= 60) { ++next; fraction -= 60; }
        } while (next <= now);
    }
};
static void fail(const char *what) { throw std::runtime_error(std::string(what) + ": " + strerror(errno)); }
static constexpr int W = 800, H = 600;
static constexpr uint32_t bg = 0x101827, white = 0xe9f0ff, grey = 0x8494ad;
static constexpr uint32_t colours[] = {0xff6d80, 0x64e4ae, 0x68baff, 0xffd166};

struct Canvas {
    std::vector<uint32_t> pixels = std::vector<uint32_t>(W * H, bg);
    void pixel(int x, int y, uint32_t c) { if (x >= 0 && x < W && y >= 0 && y < H) pixels[y * W + x] = c; }
    void rect(int x, int y, int w, int h, uint32_t c)
    { for (int j = std::max(y, 0); j < std::min(y + h, H); ++j)
        for (int i = std::max(x, 0); i < std::min(x + w, W); ++i) pixel(i, j, c); }
    void line(int x, int y, int xx, int yy, uint32_t c)
    {
        int dx = abs(xx - x), sx = x < xx ? 1 : -1;
        int dy = -abs(yy - y), sy = y < yy ? 1 : -1, err = dx + dy;
        for (;;) {
            pixel(x, y, c);
            if (x == xx && y == yy) break;
            int e = 2 * err;
            if (e >= dy) { err += dy; x += sx; }
            if (e <= dx) { err += dx; y += sy; }
        }
    }
    void text(int x, int y, const std::string &s, uint32_t c = white, int scale = 1)
    {
        for (unsigned char ch : s) {
            for (int col = 0; col < 8; ++col)
                for (int row = 0; row < 8; ++row)
                    if (charfont[ch][col] & (1 << row)) rect(x + col * scale, y + row * scale, scale, scale, c);
            x += 8 * scale;
        }
    }
    void save(const char *path)
    {
        FILE *f = fopen(path, "wb");
        if (!f) fail("snapshot");
        fprintf(f, "P6\n%d %d\n255\n", W, H);
        for (uint32_t p : pixels) {
            unsigned char rgb[] = {static_cast<unsigned char>(p >> 16), static_cast<unsigned char>(p >> 8), static_cast<unsigned char>(p)};
            if (fwrite(rgb, 1, 3, f) != 3) { fclose(f); throw std::runtime_error("snapshot write failed"); }
        }
        if (fclose(f)) fail("snapshot close");
    }
};

struct Framebuffer {
    int fd = -1;
    fb_var_screeninfo v = {};
    fb_fix_screeninfo f = {};
    unsigned char *memory = nullptr;
    std::vector<unsigned char> original;
    std::array<uint32_t, 256> red = {}, green = {}, blue = {};
    uint32_t alpha = 0;
    unsigned width = 0, height = 0, left = 0, top = 0, bytes = 0;
    std::vector<unsigned> source_x;
    std::array<unsigned, W + 1> x_edge = {};
    std::array<unsigned, H + 1> y_edge = {};
    std::vector<unsigned char> row_buffer;
    std::vector<uint32_t> previous;
    ~Framebuffer() {
        if (memory) { memcpy(memory, original.data(), original.size()); munmap(memory, f.smem_len); }
        if (fd >= 0) close(fd);
    }
    void open_display(bool probe = false) {
        fd = open("/dev/fb0", (probe ? O_RDONLY : O_RDWR) | O_CLOEXEC);
        if (fd < 0) fail("open /dev/fb0");
        if (ioctl(fd, FBIOGET_VSCREENINFO, &v) || ioctl(fd, FBIOGET_FSCREENINFO, &f)) fail("framebuffer information");
        if (probe) {
            printf("Framebuffer: %ux%u, %u bpp, stride %u, offset %u,%u\n", v.xres, v.yres, v.bits_per_pixel, f.line_length, v.xoffset, v.yoffset);
            return;
        }
        if (!v.xres || !v.yres || v.xres > 8192 || v.yres > 8192 ||
            (v.bits_per_pixel != 32 && v.bits_per_pixel != 16) || f.visual != FB_VISUAL_TRUECOLOR ||
            v.red.length > 8 || v.green.length > 8 || v.blue.length > 8 || v.transp.length > 8 ||
            v.red.offset + v.red.length > v.bits_per_pixel || v.green.offset + v.green.length > v.bits_per_pixel ||
            v.blue.offset + v.blue.length > v.bits_per_pixel || v.transp.offset + v.transp.length > v.bits_per_pixel ||
            v.red.msb_right || v.green.msb_right || v.blue.msb_right ||
            uint64_t(v.xoffset + v.xres) * (v.bits_per_pixel / 8) > f.line_length ||
            uint64_t(v.yoffset + v.yres) * f.line_length > f.smem_len)
            throw std::runtime_error("Unsupported framebuffer layout");
        original.resize(f.smem_len);
        void *p = mmap(nullptr, f.smem_len, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
        if (p == MAP_FAILED) fail("mmap framebuffer");
        memory = static_cast<unsigned char *>(p);
        memcpy(original.data(), memory, original.size());
        prepare();
    }
    uint32_t component(uint32_t value, const fb_bitfield &field)
    { return ((value * ((1u << field.length) - 1) + 127) / 255) << field.offset; }
    uint32_t pack(uint32_t p) const
    { return red[(p >> 16) & 255] | green[(p >> 8) & 255] | blue[p & 255] | alpha; }
    void prepare() {
        // All scaling and format setup is constant for the display session.
        width = std::min(v.xres, v.yres * W / H); height = width * H / W;
        left = (v.xres - width) / 2; top = (v.yres - height) / 2;
        bytes = v.bits_per_pixel / 8;
        if (!width || !height) throw std::runtime_error("Framebuffer is too small");
        source_x.resize(width);
        for (unsigned x = 0; x < width; ++x) source_x[x] = x * W / width;
        // Inverse nearest-neighbour mapping: every destination pixel sampling
        // source column/row i lies in [edge[i], edge[i + 1]). This also handles
        // downscaling, where some source pixels have no destination pixels.
        for (unsigned x = 0; x <= W; ++x) x_edge[x] = (x * width + W - 1) / W;
        for (unsigned y = 0; y <= H; ++y) y_edge[y] = (y * height + H - 1) / H;
        row_buffer.resize(v.xres * bytes);
        previous.clear();
        for (unsigned i = 0; i < 256; ++i) {
            red[i] = component(i, v.red); green[i] = component(i, v.green); blue[i] = component(i, v.blue);
        }
        alpha = component(255, v.transp);
    }
    void show(const Canvas &c, unsigned begin_x = 0, unsigned begin_y = 0,
              unsigned end_x = W, unsigned end_y = H) {
        const bool first_frame = previous.empty();
        if (first_frame) {
            begin_x = begin_y = 0; end_x = W; end_y = H;
            previous.resize(W * H);
            uint32_t background = pack(bg);
            for (unsigned x = 0; x < v.xres; ++x) memcpy(row_buffer.data() + x * bytes, &background, bytes);
            // Letterbox bars are static. Write them only once.
            for (unsigned y = 0; y < v.yres; ++y)
                memcpy(memory + (y + v.yoffset) * f.line_length + v.xoffset * bytes, row_buffer.data(), v.xres * bytes);
        }
        for (unsigned sy = begin_y; sy < end_y; ++sy) {
            const uint32_t *source = &c.pixels[sy * W];
            uint32_t *last = &previous[sy * W];
            if (!first_frame && !memcmp(source + begin_x, last + begin_x, (end_x - begin_x) * sizeof(uint32_t))) continue;
            unsigned first = begin_x, end = end_x;
            if (!first_frame) {
                while (first < end_x && source[first] == last[first]) ++first;
                while (end > first && source[end - 1] == last[end - 1]) --end;
            }
            unsigned x0 = x_edge[first], x1 = x_edge[end];
            // Convert each changed span once in cached RAM, then use bulk
            // writes to the framebuffer. Reuse it for repeated scaled rows.
            if (bytes == 4) {
                for (unsigned x = x0; x < x1; ++x) {
                    uint32_t out = pack(source[source_x[x]]);
                    memcpy(row_buffer.data() + x * 4, &out, 4);
                }
            } else {
                for (unsigned x = x0; x < x1; ++x) {
                    uint16_t out = pack(source[source_x[x]]);
                    memcpy(row_buffer.data() + x * 2, &out, 2);
                }
            }
            if (x1 > x0) for (unsigned y = y_edge[sy]; y < y_edge[sy + 1]; ++y)
                memcpy(memory + (y + top + v.yoffset) * f.line_length + (x0 + left + v.xoffset) * bytes,
                    row_buffer.data() + x0 * bytes, (x1 - x0) * bytes);
            memcpy(last + begin_x, source + begin_x, (end_x - begin_x) * sizeof(uint32_t));
        }
    }
};

struct Keyboard {
    enum Command { NONE = 0, QUIT = 1, NEXT = 2, MIRROR = 4, RESET = 8, GYRO = 16, CALIBRATE = 32, SAVE = 64 };
    enum State { TEXT, ESCAPE, CSI, SS3, LINUX_FUNCTION } state = TEXT;
    uint64_t deadline = 0;
    unsigned sequence_length = 0;
    Command feed(unsigned char key, uint64_t now) {
        // The console encodes Alt+letter as ESC,letter. Function/cursor keys
        // also begin with ESC. Never treat a sequence prefix as an exit key.
        if (state == ESCAPE) {
            if (key == '[' || key == 'O') {
                state = key == '[' ? CSI : SS3;
                sequence_length = 0; deadline = now + 100;
                return NONE;
            }
            state = TEXT; // Alt+letter uses the same command as the letter.
        } else if (state == CSI || state == SS3 || state == LINUX_FUNCTION) {
            if (state == CSI && !sequence_length && key == '[') state = LINUX_FUNCTION;
            else if ((key >= 0x40 && key <= 0x7e) || key < 0x20) state = TEXT;
            ++sequence_length;
            deadline = now + 100;
            return NONE;
        }
        if (key == 27) { state = ESCAPE; deadline = now + 100; return NONE; }
        if (key == 'q' || key == 'Q' || key == 3) return QUIT;
        if (key == 'n' || key == 'N' || key == '\t') return NEXT;
        if (key == 'm' || key == 'M') return MIRROR;
        if (key == 'r' || key == 'R') return RESET;
        if (key == 'g' || key == 'G') return GYRO;
        if (key == 'c' || key == 'C') return CALIBRATE;
        if (key == 's' || key == 'S') return SAVE;
        return NONE;
    }
    Command expire(uint64_t now) {
        if (state == TEXT || now < deadline) return NONE;
        bool escape = state == ESCAPE;
        state = TEXT;
        return escape ? QUIT : NONE;
    }
};

struct Terminal {
    termios saved = {};
    int old_flags = -1, old_kd = -1;
    bool active = false;
    void setup() {
        if (!isatty(STDIN_FILENO)) throw std::runtime_error("Launch from MiSTer's Scripts menu, or use --headless");
        if (tcgetattr(0, &saved)) fail("terminal settings");
        old_flags = fcntl(0, F_GETFL);
        if (old_flags < 0) fail("terminal flags");
        active = true;
        termios raw = saved;
        cfmakeraw(&raw); // Also disable software flow control and byte translation.
        raw.c_cc[VMIN] = 0; raw.c_cc[VTIME] = 0;
        if (tcsetattr(0, TCSAFLUSH, &raw) || fcntl(0, F_SETFL, old_flags | O_NONBLOCK)) fail("terminal setup");
        printf("\033[?25l"); fflush(stdout);
        if (!ioctl(0, KDGETMODE, &old_kd)) ioctl(0, KDSETMODE, KD_GRAPHICS);
    }
    ~Terminal() {
        if (active) {
            if (old_kd >= 0) ioctl(0, KDSETMODE, old_kd);
            tcsetattr(0, TCSANOW, &saved);
            fcntl(0, F_SETFL, old_flags);
            printf("\033[?25h\033[2J\033[H"); fflush(stdout);
        }
    }
};

struct Node { std::string path, name, uniq; unsigned product = 0; };
static std::vector<Node> scan()
{
    std::vector<Node> nodes;
    DIR *dir = opendir("/dev/input");
    if (!dir) return nodes;
    while (dirent *entry = readdir(dir)) {
        if (strncmp(entry->d_name, "event", 5)) continue;
        // Inspect sysfs first: opening every evdev node can activate unrelated
        // motion sensors, then block on their teardown during each rescan.
        std::string name_path = std::string("/sys/class/input/") + entry->d_name + "/device/name";
        FILE *name_file = fopen(name_path.c_str(), "r");
        char candidate[256] = {};
        if (!name_file) continue;
        bool remote = fgets(candidate, sizeof(candidate), name_file) && strstr(candidate, "Nintendo Wii Remote");
        fclose(name_file);
        if (!remote) continue;
        std::string path = std::string("/dev/input/") + entry->d_name;
        int fd = open(path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) continue;
        char name[256] = {}, uniq[128] = {};
        input_id id = {};
        ioctl(fd, EVIOCGNAME(sizeof(name)), name);
        ioctl(fd, EVIOCGUNIQ(sizeof(uniq)), uniq);
        ioctl(fd, EVIOCGID, &id);
        if (id.vendor == 0x057e && (id.product == 0x0306 || id.product == 0x0330))
            nodes.push_back({path, name, uniq, id.product});
        close(fd);
    }
    closedir(dir);
    std::sort(nodes.begin(), nodes.end(), [](const Node &a, const Node &b) { return a.path < b.path; });
    return nodes;
}
static bool is_ir(const Node &n) { return n.name.find(" IR") != std::string::npos; }

struct Tracking {
    wiimote_ir_state ir;
    Node selected;
    int fd = -1, accel = -1, buttons = -1, gyro_fd = -1;
    bool capture_buttons = false;
    GyroAnalysis gyro;
    uint64_t next_gyro = 0;
    uint64_t gravity_poll_time = 0;
    std::string gyro_name, report_message;
    bool gyro_view = false;
    bool dropping = false;
    uint64_t reports = 0, last_report = 0;
    Tracking() { ir.reset(); }
    ~Tracking() { disconnect(); }
    void disconnect() {
        for (int *p : {&fd, &accel, &buttons, &gyro_fd}) { if (*p >= 0) close(*p); *p = -1; }
        ir.reset(); dropping = false; reports = last_report = 0;
        gyro.reset(); next_gyro = 0; gyro_name.clear(); report_message.clear();
        gravity_poll_time = 0;
    }
    void gravity() {
        if (accel < 0 || ir.orientation_resolved) return;
        gravity_poll_time = microseconds();
        ir.gravity_valid = false;
        input_absinfo a[3] = {};
        for (int i = 0; i < 3; ++i) if (ioctl(accel, EVIOCGABS(ABS_RX + i), &a[i])) { ir.clear_gravity(); return; }
        ir.set_gravity(a[0].value, a[1].value, a[2].value, gravity_poll_time);
    }
    void resolve() {
        gravity();
        int x, y;
        ir.report(x, y);
    }
    bool snapshot() {
        for (int i = 0; i < 8; ++i) {
            input_absinfo a = {};
            if (ioctl(fd, EVIOCGABS(ABS_HAT0X + i), &a)) return false;
            ir.update(ABS_HAT0X + i, a.value);
        }
        resolve();
        return true;
    }
    bool alive() {
        struct stat opened = {}, current = {};
        return fd >= 0 && !fstat(fd, &opened) && !stat(selected.path.c_str(), &current) &&
            opened.st_ino == current.st_ino && opened.st_rdev == current.st_rdev;
    }
    void connect(const Node &n, const std::vector<Node> &nodes) {
        disconnect(); selected = n;
        fd = open(n.path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
        if (fd < 0) return;
        input_absinfo x = {}, y = {};
        if (ioctl(fd, EVIOCGABS(ABS_HAT0X), &x) || x.maximum != 1023 ||
            ioctl(fd, EVIOCGABS(ABS_HAT0Y), &y) || y.maximum != 767) { disconnect(); return; }
        attach_sensors(nodes);
        if (!snapshot()) disconnect();
    }
    void attach_sensors(const std::vector<Node> &nodes) {
        for (const auto &other : nodes) {
            // Never combine sensors belonging to different remotes.
            if (selected.uniq.empty() || other.uniq != selected.uniq) continue;
            if (other.name.find("Accelerometer") != std::string::npos && accel < 0)
                accel = open(other.path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
            if (other.name == "Nintendo Wii Remote" && buttons < 0) {
                buttons = open(other.path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
                if (buttons >= 0 && capture_buttons) {
                    // Main maps controller Back to a virtual keyboard Escape
                    // on the Linux console. Consume this remote's buttons here
                    // so A/B cannot accidentally reach the terminal as "quit".
                    // Closing this fd restores normal routing automatically.
                    if (ioctl(buttons, EVIOCGRAB, 1)) fail("capture Wiimote buttons (launch from Scripts)");
                }
            }
            if (other.name.find("Motion Plus") != std::string::npos && gyro_fd < 0) {
                gyro_fd = open(other.path.c_str(), O_RDONLY | O_NONBLOCK | O_CLOEXEC);
                if (gyro_fd >= 0) { gyro_name = other.name; gyro.reset(); next_gyro = 0; }
            }
        }
    }
    void poll_gyro(uint64_t now) {
        if (gyro_fd < 0 || now < next_gyro) return;
        next_gyro = now + 8000;
        int raw[3], acceleration[3];
        bool have_acceleration = accel >= 0;
        for (int a = 0; a < 3; ++a) {
            input_absinfo info = {};
            if (ioctl(gyro_fd, EVIOCGABS(ABS_RX + a), &info)) {
                close(gyro_fd); gyro_fd = -1; gyro.fresh = false; gyro.break_window(); return;
            }
            raw[a] = info.value;
            if (have_acceleration) {
                if (ioctl(accel, EVIOCGABS(ABS_RX + a), &info)) have_acceleration = false;
                else acceleration[a] = info.value;
            }
        }
        gyro.sample(raw, have_acceleration ? acceleration : nullptr, ir.have_pair ? ir.previous : nullptr, now);
    }
    void poll_gravity(uint64_t now) {
        if (accel < 0 || !ir.have_pair || ir.orientation_resolved || ir.changed ||
            now < gravity_poll_time || now - gravity_poll_time < 8000) return;
        gravity();
        if (ir.gravity_valid) { int x,y; ir.changed = true; ir.report(x,y); }
    }
    void save_report(const char *directory = "/media/fat/Scripts") {
        if (selected.uniq.empty()) { report_message = "No remote selected; nothing saved"; return; }
        std::string id = selected.uniq;
        for (char &ch : id) if (!((ch >= '0' && ch <= '9') || (ch >= 'a' && ch <= 'f') || (ch >= 'A' && ch <= 'F'))) ch = '-';
        std::string path = std::string(directory) + "/wiimote_gyro_" + id + ".txt";
        FILE *out = fopen(path.c_str(), "w");
        if (!out) { report_message = std::string("Save failed: ") + strerror(errno); return; }
        fprintf(out, "Wiimote gyro analysis (diagnostic only; no Main settings changed)\nRemote: %s\nProduct: 057e:%04x\nSensor: %s\nZero ready: %s\n",
            selected.uniq.c_str(), selected.product, gyro_name.c_str(), gyro.calibration.ready ? "yes" : "no");
        fprintf(out, "Nominal evdev units/(deg/s): %.9f\nMain camera focal length: 1280 pixels\n", GyroAnalysis::units);
        for (int a = 0; a < 3; ++a) {
            const auto &fit = gyro.fit[a];
            fprintf(out, "%s: raw=%d zero=%.3f nominal_deg_s=%.3f gain=%+.6f correlation=%+.6f positive=%u negative=%u status=%s\n",
                a == 0 ? "RX/yaw" : a == 1 ? "RY/roll" : "RZ/pitch", gyro.raw[a], gyro.calibration.bias[a], gyro.rate[a],
                fit.gain(), fit.correlation(), fit.positive, fit.negative, fit.consistent() ? "consistent estimate" : "insufficient/inconsistent evidence");
        }
        fprintf(out, "Accepted windows: %u\nRejected windows: %u\nMultiply Main's current gyro axis contribution by signed gain. Negative means reverse relative to Main.\n",
            gyro.accepted, gyro.rejected);
        fprintf(out, "These are IR-derived relative estimates, not factory sensitivities. Camera optics, timing and translation can bias them. Repeat rotations in both directions while keeping the wrist in place.\n");
        bool failed = ferror(out); if (fclose(out)) failed = true;
        report_message = failed ? "Report write failed" : "Saved: " + path;
    }
    void read_events() {
        input_event e;
        while (fd >= 0) {
            ssize_t count = read(fd, &e, sizeof(e));
            if (count < 0 && errno == EINTR) continue;
            if (count < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) break;
            if (count != sizeof(e)) { disconnect(); break; }
            if (e.type == EV_SYN && e.code == SYN_DROPPED) { dropping = true; ir.tracking_lost(); }
            else if (e.type == EV_SYN && e.code == SYN_REPORT) {
                if (dropping) { dropping = false; if (!snapshot()) { disconnect(); break; } }
                else resolve();
                ++reports; last_report = milliseconds();
            } else if (!dropping && e.type == EV_ABS) ir.update(e.code, e.value);
        }
        while (buttons >= 0 && read(buttons, &e, sizeof(e)) == sizeof(e))
            handle_button(e);
    }
    void handle_button(const input_event &event) {
        if (event.type == EV_KEY && event.value == 1 && (event.code == BTN_MODE || event.code == KEY_HOME)) stopping = 1;
    }
};

static constexpr int px = 180, py = 102, pw = 440, ph = 330;
// Include marker/cross overhangs while leaving the axis labels outside.
static constexpr unsigned plot_left = px - 8, plot_top = py - 8;
static constexpr unsigned plot_right = px + pw + 8, plot_bottom = py + ph + 8;
static constexpr uint32_t gyro_colour = 0xffd166, ir_colour = 0x68baff;

static void draw_arrow(Canvas &c, int x, int y, int xx, int yy, uint32_t colour) {
    c.line(x, y, xx, yy, colour);
    double length = hypot(xx - x, yy - y);
    if (length < 3) return;
    double dx = (xx - x) / length, dy = (yy - y) / length;
    c.line(xx, yy, int(xx - 7*dx + 4*dy), int(yy - 7*dy - 4*dx), colour);
    c.line(xx, yy, int(xx - 7*dx - 4*dy), int(yy - 7*dy + 4*dx), colour);
}

static void draw_gyro(Canvas &c, const Tracking &t, bool mirror) {
    if (!t.gyro_view) return;
    c.text(24, 140, "GYRO deg/s", gyro_colour);
    if (!t.gyro.fresh) { c.text(24, 160, "NOT AVAILABLE", grey); return; }
    for (int a = 0; a < 3; ++a) {
        int y = 172 + a * 48;
        char text[32];
        snprintf(text, sizeof(text), "%s %+6.1f", a == 0 ? "RX" : a == 1 ? "RY" : "RZ", t.gyro.rate[a]);
        c.text(24, y, text, colours[a]);
        c.line(24, y + 22, 152, y + 22, grey);
        c.line(88, y + 17, 88, y + 27, grey);
        int dx = int(std::max(-60.0, std::min(60.0, t.gyro.rate[a])));
        if (dx) draw_arrow(c, 88, y + 22, 88 + dx, y + 22, colours[a]);
    }
    c.text(24, 328, "YELLOW: gyro", gyro_colour);
    c.text(24, 344, "1s IR anchor", gyro_colour);
    c.text(24, 368, "BLUE: IR move", ir_colour);
    if (!t.gyro.calibration.ready || !t.gyro.overlay_valid) return;
    const auto &predicted = t.gyro.overlay_pair;
    auto sx = [=](double x) { return px + int((mirror ? 1023 - std::max(0.0, std::min(1023.0, x)) :
        std::max(0.0, std::min(1023.0, x))) * (pw - 1) / 1023); };
    auto sy = [=](double y) { return py + int(std::max(0.0, std::min(767.0, y)) * (ph - 1) / 767); };
    c.line(sx(predicted[0][0]), sy(predicted[0][1]), sx(predicted[1][0]), sy(predicted[1][1]), gyro_colour);
    for (const auto &p : predicted) {
        int x = sx(p[0]), y = sy(p[1]);
        c.line(x-4, y-4, x+4, y+4, gyro_colour); c.line(x-4, y+4, x+4, y-4, gyro_colour);
    }
    double mx = (t.gyro.latest_pair[0][0] + t.gyro.latest_pair[1][0]) * 0.5;
    double my = (t.gyro.latest_pair[0][1] + t.gyro.latest_pair[1][1]) * 0.5;
    draw_arrow(c, sx(mx), sy(my), sx((predicted[0][0]+predicted[1][0])*0.5),
        sy((predicted[0][1]+predicted[1][1])*0.5), gyro_colour);
    if (t.gyro.have_ir_delta)
        draw_arrow(c, sx(mx), sy(my), sx(mx+t.gyro.ir_delta[0]), sy(my+t.gyro.ir_delta[1]), ir_colour);
}

static void draw_grid(Canvas &c)
{
    c.rect(px - 1, py - 1, pw + 2, ph + 2, grey);
    c.rect(px, py, pw, ph, 0x080e19);
    for (int i = 1; i < 4; ++i) {
        c.line(px + pw * i / 4, py, px + pw * i / 4, py + ph - 1, 0x253147);
        c.line(px, py + ph * i / 4, px + pw - 1, py + ph * i / 4, 0x253147);
    }
}

static void draw_points(Canvas &c, const Tracking &t, bool mirror)
{
    auto sx = [=](int x) { return px + (mirror ? 1023 - x : x) * (pw - 1) / 1023; };
    auto sy = [=](int y) { return py + y * (ph - 1) / 767; };
    if (t.ir.have_pair) {
        const auto &p = t.ir.previous;
        c.line(sx(p[0][0]), sy(p[0][1]), sx(p[1][0]), sy(p[1][1]), white);
        int x = sx((p[0][0] + p[1][0]) / 2), y = sy((p[0][1] + p[1][1]) / 2);
        c.line(x - 6, y, x + 6, y, white); c.line(x, y - 6, x, y + 6, white);
    }
    for (int i = 0; i < 4; ++i) {
        const auto &p = t.ir.point[i];
        if (wiimote_ir_state::visible(p)) {
            int x = sx(p[0]), y = sy(p[1]);
            c.rect(x - 4, y - 4, 9, 9, colours[i]);
            // Keep the slot label inside the plot even at the camera edges.
            c.text(std::min(x + 7, px + pw - 9), std::max(y - 12, py), std::to_string(i + 1), colours[i]);
        }
    }
}

static void draw_details(Canvas &c, const Tracking &t, bool mirror, int devices, uint64_t now)
{
    c.rect(0, 0, W, plot_top, bg);
    c.rect(0, plot_bottom, W, H - plot_bottom, bg);
    c.text(24, 18, "WIIMOTE IR TRACKING", white, 2);
    c.text(24, 48, !t.selected.path.empty() && (t.fd >= 0 || t.selected.uniq == "DEMO") ?
        t.selected.uniq + "  " + t.selected.path : "Waiting for a Wiimote IR device...", grey);
    char msg[160];
    int visible = 0;
    for (const auto &point : t.ir.point) visible += wiimote_ir_state::visible(point);
    snprintf(msg, sizeof(msg), "%d/4 points   %d remote(s)   %s   %s", visible, devices,
        t.ir.have_pair ? "PAIR TRACKED" : "NO USABLE PAIR", mirror ? "MIRRORED" : "RAW VIEW");
    c.text(24, 70, msg, t.ir.have_pair ? colours[1] : colours[3]);
    c.text(px, py - 16, mirror ? "X: 1023" : "X: 0", grey);
    c.text(px + pw - 64, py - 16, mirror ? "X: 0" : "X: 1023", grey);
    c.text(24, py, "Y: 0", grey); c.text(24, py + ph - 8, "Y: 767", grey);
    if (t.gyro_view) {
        for (int a = 0; a < 3; ++a) {
            const auto &fit = t.gyro.fit[a];
            snprintf(msg, sizeof(msg), "%s gain=%+6.2f corr=%+5.2f n=%3u/%3u %s",
                a == 0 ? "RX yaw  " : a == 1 ? "RY roll " : "RZ pitch", fit.gain(), fit.correlation(),
                fit.positive, fit.negative, fit.consistent() ? "CONSISTENT" : "LEARNING");
            c.text(24, 450 + a * 18, msg, colours[a]);
        }
        c.text(24, 510, t.gyro.fresh ? t.gyro.status : "No MotionPlus sensor detected / sample read failed", gyro_colour);
        c.text(24, 528, "Then rotate yaw, pitch, roll separately BOTH ways; do not slide.", grey);
        c.text(24, 548, "G: IR view  C: zero+reset  S: save report  M: mirror  Q/Esc: exit");
        c.text(24, 570, t.report_message.empty() ? "Gain multiplies Main; negative = reverse. Approximate, not factory data." : t.report_message, grey);
        return;
    }
    for (int i = 0; i < 4; ++i) {
        const auto &p = t.ir.point[i];
        if (wiimote_ir_state::visible(p))
            snprintf(msg, sizeof(msg), "%d: X=%4d Y=%3d", i + 1, p[0], p[1]);
        else snprintf(msg, sizeof(msg), "%d: NOT VISIBLE", i + 1);
        c.text(24 + (i % 2) * 380, 450 + (i / 2) * 18, msg, colours[i]);
    }
    if (t.ir.have_pair) {
        const auto &p = t.ir.previous;
        double dx = p[1][0] - p[0][0], dy = p[1][1] - p[0][1];
        snprintf(msg, sizeof(msg), "Midpoint %.1f,%.1f  Separation %.1f px  Roll %.1f deg",
            (p[0][0] + p[1][0]) / 2.0, (p[0][1] + p[1][1]) / 2.0, hypot(dx, dy), atan2(dy, dx) * 180 / 3.141592653589793);
    } else snprintf(msg, sizeof(msg), "Need two points at least 8 camera pixels apart.");
    c.text(24, 496, msg);
    snprintf(msg, sizeof(msg), "Reports: %llu  Gravity: %s  %s", static_cast<unsigned long long>(t.reports),
        t.accel >= 0 ? "available" : "unavailable", t.last_report && now - t.last_report < 2000 ? "Coordinates updating" : "No recent coordinate changes");
    c.text(24, 518, msg, grey);
    c.text(24, 546, "Q/Esc/Home: exit  N/Tab: next  R: reset  M: mirror  G: gyro");
    c.text(24, 570, t.report_message.empty() ? "Raw camera points | No aim filter | Sensitivity unchanged" : t.report_message, grey);
}

static Canvas render(const Tracking &t, bool mirror, int devices, uint64_t now)
{
    Canvas c;
    draw_grid(c);
    draw_points(c, t, mirror);
    draw_gyro(c, t, mirror);
    draw_details(c, t, mirror, devices, now);
    return c;
}

struct Renderer {
    Canvas canvas, background;
    uint64_t next_details = 0;
    bool initialized = false, last_mirror = false, last_gyro_view = false;
    int last_devices = 0;
    std::string last_path;
    std::string last_message;
    Renderer() { draw_grid(background); }
    void show(Framebuffer &fb, const Tracking &t, bool mirror, int devices, uint64_t now) {
        // Reuse both canvases; restore only the centre before drawing the latest
        // points. No full-screen allocation/clear/copy in the 60 Hz path.
        for (unsigned y = plot_top; y < plot_bottom; ++y)
            memcpy(&canvas.pixels[y * W + plot_left], &background.pixels[y * W + plot_left],
                (plot_right - plot_left) * sizeof(uint32_t));
        bool update_panel = t.gyro_view || last_gyro_view;
        if (update_panel) canvas.rect(24, 136, 136, 248, bg);
        draw_points(canvas, t, mirror);
        draw_gyro(canvas, t, mirror);
        if (!initialized) {
            draw_details(canvas, t, mirror, devices, now);
            fb.show(canvas);
        } else {
            // The centre always reaches the framebuffer before slower text.
            fb.show(canvas, plot_left, plot_top, plot_right, plot_bottom);
            if (update_panel) fb.show(canvas, 24, 136, 160, 384);
        }
        if (!initialized || now >= next_details || mirror != last_mirror ||
            devices != last_devices || t.selected.path != last_path || t.gyro_view != last_gyro_view ||
            t.report_message != last_message) {
            draw_details(canvas, t, mirror, devices, now);
            fb.show(canvas, 0, 0, W, plot_top);
            fb.show(canvas, 0, plot_bottom, W, H);
            next_details = now + 100; // Text and numeric readouts: 10 Hz.
            last_mirror = mirror; last_devices = devices; last_path = t.selected.path;
            last_gyro_view = t.gyro_view; last_message = t.report_message;
        }
        initialized = true;
    }
};

int main(int argc, char **argv)
{
    try {
        bool probe = false, headless = false, demo = false, mirror = false, gyro_view = false;
        const char *snapshot = nullptr;
        double seconds = 0;
        for (int i = 1; i < argc; ++i) {
            std::string a = argv[i];
            if (a == "--probe") probe = true;
            else if (a == "--headless") headless = true;
            else if (a == "--demo") demo = true;
            else if (a == "--gyro") gyro_view = true;
            else if (a == "--snapshot" && i + 1 < argc) snapshot = argv[++i];
            else if (a == "--seconds" && i + 1 < argc) {
                char *end = nullptr;
                seconds = strtod(argv[++i], &end);
                if (*end || !std::isfinite(seconds) || seconds <= 0 || seconds > 86400) throw std::runtime_error("Invalid --seconds value");
            } else {
                printf("Usage: %s [--probe | --headless | --demo] [--gyro] [--seconds N] [--snapshot FILE]\n", argv[0]);
                return a == "--help" ? 0 : 1;
            }
        }
        if (snapshot && !demo) throw std::runtime_error("--snapshot requires --demo");
        if (probe) {
            for (const auto &n : scan()) printf("%s: %s %s [%s] pid=%04x\n", is_ir(n) ? "IR" : "Sensor",
                n.path.c_str(), n.name.c_str(), n.uniq.c_str(), n.product);
            Framebuffer f; f.open_display(true); return 0;
        }
        Tracking t;
        t.gyro_view = gyro_view;
        t.capture_buttons = !headless && !demo;
        if (demo) {
            t.selected = {"synthetic points", "Demo", "DEMO"};
            t.ir.update(ABS_HAT0X, 300); t.ir.update(ABS_HAT0Y, 330);
            t.ir.update(ABS_HAT1X, 700); t.ir.update(ABS_HAT1Y, 400);
            t.resolve();
            // Add an extra light after acquiring the pair to exercise continuity.
            t.ir.update(ABS_HAT2X, 900); t.ir.update(ABS_HAT2Y, 100); t.resolve();
            t.gyro_name = "DEMO synthetic MotionPlus";
            t.gyro.fresh = t.gyro.calibration.ready = t.gyro.have_pair = true;
            t.gyro.overlay_valid = true;
            t.gyro.rate[0] = -24; t.gyro.rate[1] = 12;
            for (int i = 0; i < 2; ++i) for (int a = 0; a < 2; ++a) t.gyro.latest_pair[i][a] = t.ir.previous[i][a];
            t.gyro.overlay_pair = t.gyro.latest_pair;
            t.gyro.status = "DEMO synthetic rates; not a measurement";
            if (snapshot) { render(t, mirror, 1, milliseconds()).save(snapshot); return 0; }
        }
        signal(SIGINT, stop); signal(SIGTERM, stop); signal(SIGHUP, stop);
        // Destroy framebuffer first, then restore the console renderer.
        Terminal terminal;
        Framebuffer fb;
        if (!headless) { terminal.setup(); fb.open_display(); }
        uint64_t start = milliseconds(), next_scan = 0;
        FrameClock frame_clock;
        frame_clock.next = microseconds();
        Renderer renderer;
        int device_count = demo ? 1 : 0;
        bool next_device = false;
        Keyboard keyboard;
        auto command = [&](Keyboard::Command key) {
            if (key == Keyboard::QUIT) stopping = 1;
            if (key == Keyboard::NEXT) next_device = true;
            if (key == Keyboard::MIRROR) mirror = !mirror;
            if (key == Keyboard::RESET) {
                t.ir.tracking_lost(); t.ir.changed = true; t.resolve();
                t.gyro.break_window(); t.gyro.overlay_valid = false;
            }
            if (key == Keyboard::GYRO) t.gyro_view = !t.gyro_view;
            if (key == Keyboard::CALIBRATE) { t.gyro.reset(); t.next_gyro = 0; t.report_message.clear(); }
            if (key == Keyboard::SAVE) t.save_report();
        };
        while (!stopping) {
            uint64_t now = milliseconds();
            if (seconds && now - start >= seconds * 1000) break;
            if (!demo && (now >= next_scan || next_device)) {
                auto nodes = scan();
                std::vector<Node> remotes;
                for (const auto &n : nodes) if (is_ir(n)) remotes.push_back(n);
                device_count = remotes.size();
                if (!t.alive()) t.disconnect();
                if (!remotes.empty() && (t.fd < 0 || next_device)) {
                    size_t chosen = 0;
                    if (next_device) for (size_t j = 0; j < remotes.size(); ++j)
                        if (remotes[j].path == t.selected.path) chosen = (j + 1) % remotes.size();
                    t.connect(remotes[chosen], nodes);
                } else if (t.fd >= 0) t.attach_sensors(nodes);
                next_scan = now + 1000; next_device = false;
            }
            pollfd fds[] = {{t.fd, POLLIN, 0}, {headless ? -1 : 0, POLLIN, 0}, {t.buttons, POLLIN, 0}};
            uint64_t current_us = microseconds();
            uint64_t wait_us = headless ? 10000 : std::min<uint64_t>(10000,
                frame_clock.next > current_us ? frame_clock.next - current_us : 0);
            if (t.gyro_fd >= 0) wait_us = std::min(wait_us, t.next_gyro > current_us ? t.next_gyro - current_us : 0);
            timespec timeout = {0, static_cast<long>(wait_us * 1000)};
            if (ppoll(fds, 3, &timeout, nullptr) < 0 && errno != EINTR) fail("poll");
            if (fds[0].revents & (POLLERR | POLLHUP | POLLNVAL)) t.disconnect();
            else if (!demo) t.read_events();
            if (!demo) t.poll_gravity(microseconds());
            if (!demo) t.poll_gyro(microseconds());
            if (fds[1].revents & POLLIN) {
                unsigned char key;
                while (read(0, &key, 1) == 1) command(keyboard.feed(key, milliseconds()));
            }
            // Wait briefly for following bytes before recognizing a lone ESC.
            command(keyboard.expire(milliseconds()));
            if (!headless && microseconds() >= frame_clock.next) {
                renderer.show(fb, t, mirror, device_count, milliseconds());
                frame_clock.advance(microseconds());
            }
        }
        if (headless) {
            printf("Device: %s [%s], reports=%llu, pair=%s\n", t.selected.path.c_str(), t.selected.uniq.c_str(),
                static_cast<unsigned long long>(t.reports), t.ir.have_pair ? "yes" : "no");
            for (int i = 0; i < 4; ++i) printf("Point %d: %d,%d %s\n", i + 1, t.ir.point[i][0], t.ir.point[i][1],
                wiimote_ir_state::visible(t.ir.point[i]) ? "visible" : "not visible");
            printf("Gyro: %s, zero=%s, raw=(%d,%d,%d), nominal deg/s=(%.2f,%.2f,%.2f)\n",
                t.gyro.fresh ? "sampling" : "unavailable", t.gyro.calibration.ready ? "ready" : "learning",
                t.gyro.raw[0], t.gyro.raw[1], t.gyro.raw[2], t.gyro.rate[0], t.gyro.rate[1], t.gyro.rate[2]);
        }
        return 0;
    } catch (const std::exception &e) { fprintf(stderr, "Wiimote viewer: %s\n", e.what()); return 1; }
}
