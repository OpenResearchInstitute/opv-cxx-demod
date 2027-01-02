//------------------------------------------------------------------------------
// channel_sim.cpp - put a modulated transmission on a simulated receive channel
//------------------------------------------------------------------------------
// Reads ONE transmission from stdin (16-bit I/Q from opv-mod) and writes what a
// receiver that was already listening would see:
//
//     noise (lead) | burst | noise (gap) | burst | ... | noise (tail)
//
// The receiver noise is there the whole time, before, during and after each
// burst, the way it is on a radio. That is the point of this tool: the
// repository's loopback tests start a burst at sample 0 with nothing in front
// of it, which a real receiver never sees.
//
// Levels are in PlutoSDR counts so the numbers look like a recording. The
// defaults come from opv-b hearing opv-a on 15 December 2026: idle level about
// 94 counts rms, and the signal about 12 dB above that.
//
// Options (all optional):
//   -l MS     noise before the first burst, milliseconds        (default 400)
//   -g MS     noise between bursts                              (default 400)
//   -t MS     noise after the last burst                        (default 200)
//   -b N      number of times the burst is sent; 0 for no burst at all,
//             only the lead-in (noise, and any always-on carrier) (default 1)
//   -s DB     signal power over noise power, per sample         (default 12)
//   -n RMS    noise level, counts rms (complex)                 (default 94)
//   -f HZ     carrier frequency offset of the transmitter       (default 0)
//   -d HZ     change in offset from one burst to the next       (default 0)
//   -c DB     unmodulated carrier during the lead-in to each burst,
//             level relative to the burst; models the transmitter's local
//             oscillator leaking while its lead silence plays (default off)
//   -m MS     how long that carrier lasts before the burst      (default 100)
//   -e MS     the same carrier again for MS after each burst: the transmitter
//             still keyed while its key-down delay runs         (default 0)
//   -a DB     an unmodulated carrier for the WHOLE output, level relative to
//             the noise per sample: some other transmitter left keyed up, or
//             any steady tone in the channel                    (default off)
//   -A HZ     frequency of that always-on carrier from centre   (default 2000)
//   -k MS     leave out the first MS of the output, so the receiver starts
//             listening part way in. With "-l 0" that is a receiver joining
//             a transmission already in progress                (default 0)
//   -z        lead/gap/tail are digital silence (all zero) instead of noise;
//             noise is still added under the bursts
//   -r SEED   random seed                                       (default 1)
//   -R RATE   sample rate of the input, Hz (default 2168000; 625000 for a
//             transmission already resampled to the channel rate)
//
// Each burst gets a random carrier phase and a random start sample, so symbol
// timing is never lined up with the receiver's sample counter by accident.
//------------------------------------------------------------------------------
#include <algorithm>
#include <cmath>
#include <complex>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <vector>

static double SAMPLE_RATE = 2168000.0;
static constexpr double TWO_PI = 6.283185307179586;

int main(int argc, char** argv) {
    double lead_ms = 400, gap_ms = 400, tail_ms = 200;
    int    bursts = 1;
    double snr_db = 12, noise_rms = 94, offset_hz = 0, offset_step_hz = 0;
    double carrier_db = 0, carrier_ms = 100, carrier_tail_ms = 0;
    double always_db = 0, always_hz = 2000, skip_ms = 0;
    bool   carrier = false, silence = false, always = false;
    unsigned seed = 1;

    for (int i = 1; i < argc; ++i) {
        auto arg = [&](const char* name) { return !strcmp(argv[i], name) && i + 1 < argc; };
        if      (arg("-l")) lead_ms = atof(argv[++i]);
        else if (arg("-g")) gap_ms = atof(argv[++i]);
        else if (arg("-t")) tail_ms = atof(argv[++i]);
        else if (arg("-b")) bursts = atoi(argv[++i]);
        else if (arg("-s")) snr_db = atof(argv[++i]);
        else if (arg("-n")) noise_rms = atof(argv[++i]);
        else if (arg("-f")) offset_hz = atof(argv[++i]);
        else if (arg("-d")) offset_step_hz = atof(argv[++i]);
        else if (arg("-c")) { carrier_db = atof(argv[++i]); carrier = true; }
        else if (arg("-m")) carrier_ms = atof(argv[++i]);
        else if (arg("-e")) carrier_tail_ms = atof(argv[++i]);
        else if (arg("-a")) { always_db = atof(argv[++i]); always = true; }
        else if (arg("-A")) always_hz = atof(argv[++i]);
        else if (arg("-k")) skip_ms = atof(argv[++i]);
        else if (arg("-R")) SAMPLE_RATE = atof(argv[++i]);
        else if (arg("-r")) seed = (unsigned)atoi(argv[++i]);
        else if (!strcmp(argv[i], "-z")) silence = true;
        else { fprintf(stderr, "channel_sim: unknown option %s\n", argv[i]); return 2; }
    }

    // Read the transmission and drop opv-mod's trailing run of zero samples.
    std::vector<std::complex<double>> tx;
    int16_t iq[2];
    if (bursts > 0) {
        while (fread(iq, sizeof(int16_t), 2, stdin) == 2) tx.emplace_back(iq[0], iq[1]);
        while (!tx.empty() && tx.back() == std::complex<double>(0, 0)) tx.pop_back();
        if (tx.empty()) { fprintf(stderr, "channel_sim: no input\n"); return 2; }
    }

    // Scale so the burst sits snr_db above the noise.
    double p = 1;
    if (!tx.empty()) {
        p = 0;
        for (auto& s : tx) p += std::norm(s);
        p /= (double)tx.size();
    }
    const double sig_rms = noise_rms * std::pow(10.0, snr_db / 20.0);
    const double gain = sig_rms / std::sqrt(p);

    std::mt19937_64 rng(seed);
    std::normal_distribution<double> gauss(0.0, noise_rms / std::sqrt(2.0));
    std::uniform_real_distribution<double> uni(0.0, 1.0);

    auto ms_to_samples = [](double ms) { return (size_t)std::llround(ms * SAMPLE_RATE / 1000.0); };
    // The always-on carrier and the part left out at the start apply to every
    // sample written, so they live here, where every sample passes.
    const double always_amp = noise_rms * std::pow(10.0, always_db / 20.0);
    const double always_step = TWO_PI * always_hz / SAMPLE_RATE;
    double always_phase = 0;
    size_t to_skip = ms_to_samples(skip_ms);
    auto put = [&](std::complex<double> s, bool with_noise) {
        if (with_noise) s += std::complex<double>(gauss(rng), gauss(rng));
        if (always) {
            s += std::polar(always_amp, always_phase);
            always_phase += always_step;
            if (always_phase > TWO_PI) always_phase -= TWO_PI;
        }
        if (to_skip > 0) { --to_skip; return; }
        int16_t out[2] = { (int16_t)std::clamp(std::lround(s.real()), -32768L, 32767L),
                           (int16_t)std::clamp(std::lround(s.imag()), -32768L, 32767L) };
        fwrite(out, sizeof(int16_t), 2, stdout);
    };

    const size_t carrier_n = carrier ? ms_to_samples(carrier_ms) : 0;
    const size_t carrier_tail_n = carrier ? ms_to_samples(carrier_tail_ms) : 0;
    const double carrier_amp = sig_rms * std::pow(10.0, carrier_db / 20.0);

    for (int b = 0; b < bursts; ++b) {
        // Quiet stretch, with a random extra 0..39 samples so symbol timing
        // lands anywhere relative to the receiver.
        size_t quiet = ms_to_samples(b == 0 ? lead_ms : gap_ms);
        if (quiet > 0) quiet += (size_t)(uni(rng) * 40.0);
        const double f = offset_hz + b * offset_step_hz;
        const double w = TWO_PI * f / SAMPLE_RATE;
        double ph = TWO_PI * uni(rng);
        for (size_t i = 0; i < quiet; ++i) {
            std::complex<double> s(0, 0);
            if (carrier && quiet - i <= carrier_n) {      // LO leak just before the burst
                s = std::polar(carrier_amp, ph);
                ph += w;
            }
            put(s, !silence);
        }
        for (auto& x : tx) {
            put(gain * x * std::polar(1.0, ph), true);
            ph += w;
        }
        for (size_t i = 0; i < carrier_tail_n; ++i) {     // still keyed after the postamble
            put(std::polar(carrier_amp, ph), !silence);
            ph += w;
        }
    }
    if (bursts == 0) {                                    // no burst: the lead-in is all there is
        const size_t quiet = ms_to_samples(lead_ms);
        for (size_t i = 0; i < quiet; ++i) put({0, 0}, !silence);
    }
    const size_t tail = ms_to_samples(tail_ms);
    for (size_t i = 0; i < tail; ++i) put({0, 0}, !silence);
    return 0;
}
