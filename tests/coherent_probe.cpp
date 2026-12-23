//------------------------------------------------------------------------------
// coherent_probe.cpp - why did the streaming coherent receiver deliver nothing?
//------------------------------------------------------------------------------
// A diagnostic for recordings, not part of the receiver. It prints two things.
//
// 1. LEVELS, one line per quarter second: the rms level, and the strongest
//    narrow spectral line within 20 kHz of centre with its own level. A steady
//    carrier in the channel shows up here as the same line in every block,
//    whether or not a transmission is present.
//
// 2. FRAMES: every frame that ANY of the four parity/polarity hypotheses
//    collects, with its sync quality and Viterbi metric, whether or not the
//    receiver would have committed to it. CoherentChannelReceiver delivers a
//    frame only after one hypothesis scores a metric of 1072 or less; this
//    shows what the hypotheses actually scored. "cost" is the decoder's
//    correction cost (FrameDecoder::last_correction_cost) and "weak" is the
//    share of soft values under 86% of the mean size.
//
// 3. COPIES: every MSK signal the de Buda lines reveal in the busiest quarter
//    second, with its carrier offset. One transmission should give one entry.
//    Two entries whose carriers are in the ratio -3 are the same transmission
//    arriving twice: once on the fundamental and once by way of the third
//    harmonic of the transmitter's and the receiver's local oscillators. The
//    two beat against each other and damage the signal however strong it is.
//
// Usage: coherent_probe [-A] < capture.iq      (16-bit I/Q at 2.168 Msps)
//   -A   no acquisition: loops free-running from the first sample
//------------------------------------------------------------------------------
#include "opv_demod.hpp"

int main(int argc, char** argv) {
    bool acquisition = true;
    for (int i = 1; i < argc; ++i) if (!strcmp(argv[i], "-A")) acquisition = false;

    const double fs = (double)SAMPLES_PER_SYMBOL * SYMBOL_RATE;
    std::vector<sample_t> all;
    IQSample iq;
    while (fread(&iq, sizeof(iq), 1, stdin) == 1) all.emplace_back(iq.I, iq.Q);
    printf("Read %zu samples (%.2f s)\n\n", all.size(), all.size() / fs);

    // ---- 1. levels ----
    printf("LEVELS (rms in counts; strongest narrow line within 20 kHz of centre)\n");
    const size_t block = (size_t)(fs / 4), N = 65536;
    for (size_t start = 0; start + block <= all.size(); start += block) {
        double p = 0, mi = 0, mq = 0;
        for (size_t i = start; i < start + block; ++i) {
            p += std::norm(all[i]); mi += all[i].real(); mq += all[i].imag();
        }
        const double rms = std::sqrt(p / block), dc = std::hypot(mi, mq) / block;
        std::vector<std::complex<double>> x(N);
        for (size_t i = 0; i < N; ++i)
            x[i] = all[start + i] * (0.5 - 0.5 * std::cos(TWO_PI * i / N));   // Hann
        CoherentMSKDemodulator::fft_inplace(x);
        const long span = (long)(20000.0 / (fs / N));
        std::vector<double> pw;
        long best = 0; double bestp = -1;
        for (long k = -span; k <= span; ++k) {
            const double v = std::norm(x[(size_t)((k + (long)N) % (long)N)]);
            pw.push_back(v);
            if (v > bestp) { bestp = v; best = k; }
        }
        std::nth_element(pw.begin(), pw.begin() + pw.size() / 2, pw.end());
        const double median = pw[pw.size() / 2] + 1e-30;
        const double line_amp = std::sqrt(bestp) / (0.5 * N);   // Hann coherent gain is 0.5
        printf("  %5.2f s  rms %7.1f  dc %6.1f  line %+8.0f Hz  %6.1f counts  (%4.1f dB over the local floor)\n",
               start / fs, rms, dc, best * fs / N, line_amp, 10 * std::log10(bestp / median));
    }

    // ---- 3. copies (printed before the frames; the frame list is long) ----
    {
        // Same arithmetic as DeBudaAcquisition, with a longer window for finer
        // frequency steps: square, mix by -Rs/2 and +Rs/2, sum blocks of 32,
        // Hann, FFT. M = 8192 blocks is 121 ms; one bin is 4.1 Hz of carrier.
        // Every 121 ms stretch of the recording is examined and the one with
        // the strongest MSK lines is reported. (Until 22 December 2026 this
        // looked only at the start of the loudest quarter second, which can be
        // a transmitter's unmodulated lead-in and show nothing.)
        const size_t D = 32, M = 8192;
        struct Copy { double hz, db; };
        auto examine = [&](size_t start) {
            std::vector<Copy> found;
            std::vector<std::complex<double>> up(M), dn(M);
            for (size_t b = 0; b < M; ++b) {
                std::complex<double> au(0, 0), ad(0, 0);
                for (size_t j = 0; j < D; ++j) {
                    const size_t n = start + b * D + j;
                    const std::complex<double> sq = all[n] * all[n];
                    const double ph = PI * (double)(n % 80) / 40.0;     // half the symbol rate
                    const std::complex<double> mix(std::cos(ph), -std::sin(ph));
                    au += sq * mix; ad += sq * std::conj(mix);
                }
                const double w = 0.5 - 0.5 * std::cos(TWO_PI * b / M);
                up[b] = au * w; dn[b] = ad * w;
            }
            CoherentMSKDemodulator::fft_inplace(up);
            CoherentMSKDemodulator::fft_inplace(dn);
            std::vector<double> weaker(M), sorted;
            for (size_t k = 0; k < M; ++k) weaker[k] = std::min(std::norm(up[k]), std::norm(dn[k]));
            sorted = weaker;
            std::nth_element(sorted.begin(), sorted.begin() + M / 2, sorted.end());
            const double floor = sorted[M / 2] + 1e-30;
            const double bin_hz = fs / (double)(D * M);                 // in 2 x carrier
            const long span = (long)(2.0 * 8000.0 / bin_hz);            // carriers within 8 kHz
            for (int pass = 0, tries = 0; pass < 6 && tries < 40; ++pass, ++tries) {
                long best = 0; double bestp = -1;
                for (long k = -span; k <= span; ++k) {
                    const double hz = 0.5 * k * bin_hz;
                    bool taken = false;
                    for (auto& c : found) if (std::fabs(c.hz - hz) < 40.0) taken = true;
                    const double v = weaker[(size_t)((k + (long)M) % (long)M)];
                    if (!taken && v > bestp) { bestp = v; best = k; }
                }
                const double db = 10.0 * std::log10(bestp / floor);
                // A preamble (repeating data) also shows false pairs 6775 Hz,
                // an eighth of the symbol rate, either side of the real one.
                // Blank those so they are neither listed nor searched again.
                bool alias = false;
                for (auto& c : found) {
                    const double away = std::fabs(0.5 * best * bin_hz - c.hz);
                    if (std::fabs(away - 6775.0) < 40.0 || std::fabs(away - 13550.0) < 40.0) alias = true;
                }
                if (alias) {
                    for (long k = best - 20; k <= best + 20; ++k) weaker[(size_t)((k + (long)M) % (long)M)] = 0.0;
                    --pass;
                    continue;
                }
                // Keep what stands 20 dB clear of the floor and within 15 dB of
                // the strongest. (Frames of identical data, such as dummy
                // frames, put faint side lines about 150 Hz either side of a
                // signal, some 20 dB down; this leaves them out.)
                if (db < 20.0 || (!found.empty() && db < found[0].db - 15.0)) break;
                found.push_back({0.5 * best * bin_hz, db});
            }
            return found;
        };

        std::vector<Copy> found;
        size_t where = 0;
        for (size_t start = 0; start + D * M <= all.size(); start += D * M) {
            std::vector<Copy> here = examine(start);
            // Prefer the stretch that shows the most signals, then the strongest.
            if (!here.empty() && (found.empty() || here.size() > found.size() ||
                                  (here.size() == found.size() && here[0].db > found[0].db))) {
                found = here; where = start;
            }
        }
        if (found.empty()) {
            printf("\nCOPIES (MSK signals in the recording)\n  none found in any 121 ms stretch\n");
        } else {
            printf("\nCOPIES (MSK signals in the 121 ms starting at %.2f s, the stretch that shows the most)\n",
                   where / fs);
            for (auto& c : found)
                printf("  carrier %+8.1f Hz   lines %5.1f dB over the floor\n", c.hz, c.db);
            for (size_t a = 0; a < found.size(); ++a)
                for (size_t b = 0; b < found.size(); ++b) {
                    if (a == b || std::fabs(found[b].hz) < 20.0) continue;
                    const double ratio = found[a].hz / found[b].hz;
                    if (std::fabs(ratio + 3.0) < 0.15)
                        printf("  %+.1f Hz is -3 x %+.1f Hz (ratio %.2f): the same transmission twice, fundamental and\n"
                               "  third harmonic. They beat at %.0f Hz.\n",
                               found[a].hz, found[b].hz, ratio, std::fabs(found[a].hz - found[b].hz));
                }
        }
    }

    // ---- 2. frames from every hypothesis ----
    printf("\nFRAMES (every hypothesis; the receiver commits only at metric <= 1072)\n");
    CoherentMSKDemodulator demod;
    demod.reset_stream();
    DeBudaAcquisition acq;
    SyncTracker trk[4];
    FrameDecoder fdec;
    bool signal = !acquisition;
    int settle = 0;
    double carrier = 0;
    for (auto& t : trk) t.set_symbol_lock(!acquisition, false);
    demod.set_tracking(!acquisition);

    std::vector<sample_t> pending, left;
    size_t symbols = 0;
    int counts[4] = {0, 0, 0, 0}, good[4] = {0, 0, 0, 0};
    auto run = [&]() {
        std::vector<sample_t> buf(left);
        buf.insert(buf.end(), pending.begin(), pending.end());
        pending.clear();
        std::vector<double> d0, d1;
        size_t used = 0;
        demod.demodulate_stream(buf.data(), buf.size(), d0, d1, used);
        left.assign(buf.begin() + std::min(used, buf.size()), buf.end());
        for (size_t i = 0; i < d0.size(); ++i, ++symbols) {
            const double soft[4] = { d0[i], -d0[i], d1[i], -d1[i] };
            if (settle > 0 && --settle == 0) for (auto& t : trk) t.set_symbol_lock(true, false);
            for (int h = 0; h < 4; ++h) {
                auto res = trk[h].process(soft[h], symbols);
                if (!res.frame_ready || res.payload.empty()) continue;
                std::array<uint8_t, FRAME_BYTES> f;
                const int metric = fdec.decode(res.payload.data(), f);
                const int cost = fdec.last_correction_cost();
                // How even are the soft values? Share of them under 86% of the
                // mean size: those are the ones that fall short of full scale
                // in the decoder and add to the metric even when they are right.
                double mean = 0;
                for (size_t j = 0; j < ENCODED_BITS; ++j) mean += std::fabs(res.payload[j]);
                mean /= (double)ENCODED_BITS;
                int weak = 0;
                for (size_t j = 0; j < ENCODED_BITS; ++j)
                    if (std::fabs(res.payload[j]) < 0.86 * mean) weak++;
                const bool token = (f[6] == 0xBB && f[7] == 0xAA && f[8] == 0xDD);
                counts[h]++;
                if (metric <= 1072) good[h]++;
                printf("  %6.3f s  hyp %d  sync %.2f  metric %5d  cost %4d  weak %2d%%  %s  %s  %s\n",
                       symbols / SYMBOL_RATE, h, res.sync_quality, metric, cost,
                       (int)(100.0 * weak / ENCODED_BITS + 0.5),
                       metric <= 1072 ? "would commit" : "            ",
                       token ? "token ok " : "token BAD", decode_base40(&f[0]).c_str());
            }
        }
    };
    for (size_t n = 0; n < all.size(); ++n) {
        pending.push_back(all[n]);
        DeBudaAcquisition::Result v;
        const bool window = acquisition && acq.push(all[n], (double)n, v);
        if (!window && pending.size() < 4096) continue;
        run();
        if (!window) continue;
        bool locked = false;
        for (auto& t : trk) if (t.get_state() == SyncState::LOCKED) locked = true;
        if (v.detected && !locked && (!signal || std::fabs(v.carrier_hz - carrier) > 60.0)) {
            demod.acquire(v.carrier_hz, v.boundary);
            carrier = v.carrier_hz; signal = true; settle = 256;
            for (auto& t : trk) t.set_symbol_lock(false, false);
            printf("  %6.3f s  acquired: carrier %+.0f Hz, lines %.0f dB over noise\n",
                   n / fs, v.carrier_hz, v.strength_db);
        }
    }
    run();
    printf("\nPer hypothesis: frames collected / with metric <= 1072\n");
    for (int h = 0; h < 4; ++h) printf("  hyp %d: %d / %d\n", h, counts[h], good[h]);
    return 0;
}
