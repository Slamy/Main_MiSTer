// Included by viewer_test.cpp so the analysis shares the viewer's build flags.
static void check_gyro_analysis()
{
    const GyroAnalysis::Pair pair = {{{{400, 384}}, {{624, 384}}}};
    const double gains[3] = {-1.6, 0.65, -0.8};
    GyroAnalysis analysis;
    for (int axis = 0; axis < 3; ++axis) {
        double angle[3] = {}; angle[axis] = 0.01;
        GyroAnalysis::Pair predicted;
        assert(GyroAnalysis::project(pair, angle, predicted));
        if (axis == 0) assert(predicted[0][0] > pair[0][0] && predicted[1][0] > pair[1][0]);
        if (axis == 1) assert(predicted[0][1] > pair[0][1] && predicted[1][1] < pair[1][1]);
        if (axis == 2) assert(predicted[0][1] > pair[0][1] && predicted[1][1] > pair[1][1]);
        // Verify the diagnostic projection against Main's actual quaternion path.
        wiimote_gyro_state main;
        main.reset(); main.ready = true; main.last_sample = 1000000;
        int points[2][2] = {{400, 384}, {624, 384}};
        main.anchor(points, 1000000);
        int rate[3] = {}; rate[axis] = 5000;
        main.sample(rate, 1020000);
        for (int a = 0; a < 3; ++a) angle[a] = rate[a] / GyroAnalysis::units * 0.02 * GyroAnalysis::radians;
        assert(GyroAnalysis::project(pair, angle, predicted));
        int output[2][2]; assert(main.predict(1020000, 5000, output));
        for (int i = 0; i < 2; ++i) for (int a = 0; a < 2; ++a) assert(fabs(output[i][a] - predicted[i][a]) <= 0.51);

        for (int i = 0; i < 30; ++i) {
            double measured[3] = {}, actual[3] = {};
            measured[axis] = (axis == 1 ? 0.04 : 0.005) * (i % 2 ? -1 : 1) * (1 + (i % 3) * 0.1);
            actual[axis] = measured[axis] * gains[axis];
            GyroAnalysis::Pair observed;
            assert(GyroAnalysis::project(pair, actual, observed));
            assert(analysis.observe(pair, observed, measured));
        }
        assert(analysis.fit[axis].consistent());
        assert(fabs(analysis.fit[axis].gain() - gains[axis]) < 0.03);
    }
    double mixed[3] = {0.01, 0.01, 0};
    assert(!analysis.observe(pair, pair, mixed));
    double yaw[3] = {0.01, 0, 0};
    auto zoomed = pair; zoomed[0][0] -= 50; zoomed[1][0] += 50;
    assert(!analysis.observe(pair, zoomed, yaw));
    auto jumped = pair; jumped[0][0] += 200; jumped[1][0] += 200;
    assert(!analysis.observe(pair, jumped, yaw));
    // Mixed sign observations must lose confidence instead of choosing a sign.
    GyroAnalysis ambiguous;
    for (int i = 0; i < 40; ++i) {
        double input[3] = {0.005 * (i % 2 ? -1 : 1), 0, 0};
        double actual[3] = {input[0] * (i % 4 < 2 ? 1 : -1), 0, 0};
        GyroAnalysis::Pair observed; assert(GyroAnalysis::project(pair, actual, observed));
        assert(ambiguous.observe(pair, observed, input));
    }
    assert(!ambiguous.fit[0].consistent());
    assert(fabs(ambiguous.fit[0].correlation()) < 0.1);

    GyroAnalysis sampling;
    int resting[3] = {1728, 1368, -8500}, acceleration[3] = {0, 0, 100};
    for (int i = 0; i < 90; ++i) sampling.sample(resting, acceleration, nullptr, 1000000 + i * 8000);
    assert(sampling.calibration.ready);
    for (int a = 0; a < 3; ++a) assert(fabs(sampling.rate[a]) < 0.001);
    int points[2][2] = {{400, 384}, {624, 384}};
    sampling.sample(resting, acceleration, points, 1720000);
    assert(sampling.window_start && sampling.have_pair);
    sampling.sample(resting, acceleration, nullptr, 1728000);
    assert(!sampling.window_start && !sampling.have_ir_delta);
    sampling.sample(resting, acceleration, points, 1736000);
    sampling.sample(resting, acceleration, points, 2000000); // Sample gap.
    assert(!sampling.window_start);
    int invalid[3] = {500000, 0, 0}; sampling.sample(invalid, acceleration, points, 2008000);
    assert(!sampling.fresh);
    // Time-aligned overlay must track measured IR instead of looking ahead.
    GyroAnalysis aligned;
    aligned.calibration.ready = true;
    int yaw_rate[3] = {1000, 0, 0};
    for (int i = 0; i <= 30; ++i) {
        double angles[3] = {yaw_rate[0] / GyroAnalysis::units * (i * 0.008) * GyroAnalysis::radians, 0, 0};
        GyroAnalysis::Pair observed; assert(GyroAnalysis::project(pair, angles, observed));
        for (int p = 0; p < 2; ++p) for (int a = 0; a < 2; ++a) points[p][a] = int(lround(observed[p][a]));
        aligned.sample(yaw_rate, acceleration, points, 4000000 + i * 8000);
        assert(aligned.overlay_valid);
        for (int p = 0; p < 2; ++p) for (int a = 0; a < 2; ++a)
            assert(fabs(aligned.overlay_pair[p][a] - observed[p][a]) <= 0.6);
    }
    // Wrong sensor direction remains visible as a disagreement, not corrected
    // away by following the IR pair on each sample.
    GyroAnalysis reversed;
    reversed.calibration.ready = true;
    for (int i = 0; i <= 140; ++i) {
        double angles[3] = {-yaw_rate[0] / GyroAnalysis::units * (i * 0.008) * GyroAnalysis::radians, 0, 0};
        GyroAnalysis::Pair observed; assert(GyroAnalysis::project(pair, angles, observed));
        for (int p = 0; p < 2; ++p) for (int a = 0; a < 2; ++a) points[p][a] = int(lround(observed[p][a]));
        reversed.sample(yaw_rate, acceleration, points, 5000000 + i * 8000);
        if (i == 30) assert(reversed.overlay_pair[0][0] > pair[0][0] && observed[0][0] < pair[0][0]);
        if (i == 125) assert(fabs(reversed.overlay_pair[0][0] - points[0][0]) < 0.1); // 1s anchor.
    }
    for (int i = 141; i <= 260; ++i) reversed.sample(yaw_rate, acceleration, nullptr, 5000000 + i * 8000);
    assert(!reversed.overlay_valid);
    reversed.sample(yaw_rate, acceleration, points, 7088000);
    assert(reversed.overlay_valid && reversed.overlay_pair[0][0] == points[0][0]);
    // Any strong-acceleration sample invalidates the entire analysis window,
    // even if acceleration has returned to 1g by the end of the window.
    GyroAnalysis accelerated;
    accelerated.calibration.ready = true;
    int motion[3] = {2000, 0, 0}, strong[3] = {0, 0, 200};
    for (int i = 0; i < 15; ++i) {
        double angles[3] = {motion[0] / GyroAnalysis::units * (i * 0.008) * GyroAnalysis::radians, 0, 0};
        GyroAnalysis::Pair observed; assert(GyroAnalysis::project(pair, angles, observed));
        for (int p = 0; p < 2; ++p) for (int a = 0; a < 2; ++a) points[p][a] = int(lround(observed[p][a]));
        accelerated.sample(motion, i == 6 ? strong : acceleration, points, 3000000 + i * 8000);
    }
    assert(!accelerated.accepted && accelerated.rejected == 1);

    // Reports preserve signed estimates and explicitly identify their limits.
    char directory[] = "/tmp/wiimote-gyro-report-XXXXXX";
    assert(mkdtemp(directory));
    Tracking report;
    report.selected = {"test", "test remote", "00:11:22:33:44:55", 0x0330};
    report.gyro = analysis;
    report.save_report(directory);
    std::string path = std::string(directory) + "/wiimote_gyro_00-11-22-33-44-55.txt";
    FILE *file = fopen(path.c_str(), "r"); assert(file);
    char text[4096] = {}; assert(fread(text, 1, sizeof(text)-1, file) > 0); fclose(file);
    assert(strstr(text, "gain=-1.") && strstr(text, "consistent estimate") && strstr(text, "not factory sensitivities"));
    assert(!unlink(path.c_str())); assert(!rmdir(directory));
    sampling.reset();
    assert(!sampling.calibration.ready && !sampling.accepted && !sampling.fit[0].xx);
}
