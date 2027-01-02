#pragma once
//------------------------------------------------------------------------------
// opv_demod.hpp - OPV MSK demodulator DSP core (header-only library)
//------------------------------------------------------------------------------
// The reusable OPV *receive* DSP: constants, the MSK demodulators (non-coherent
// AFC + coherent Costas), symbol-lock detector, sync tracker, Viterbi decoder,
// and frame decoder.  Consumed two ways:
//
//   1. by opv-demod.cpp - the standalone PlutoSDR/LibreSDR/Interlocutor program
//      (unchanged in behaviour; it just #includes this header now), and
//   2. as a git submodule by other designs (e.g. the Haifuraiya 'dogu' payload)
//      that embed the demodulator as a library and run many channel instances
//      instead of forking the program per channel.
//
// Header-only: no separate build or link step, so the repo keeps its
// self-contained, dependency-free character.  License: CERN-OHL-S v2.
//------------------------------------------------------------------------------

#include <iostream>
#include <vector>
#include <complex>
#include <cmath>
#include <cstdint>
#include <algorithm>
#include <array>
#include <iomanip>
#include <cstring>
#include <string>
#include <cstdio>
#include <chrono>

//------------------------------------------------------------------------------
// Portable sincos: one transcendental call per angle on GCC (A53/Linux build);
// falls back to separate sin/cos on compilers without the builtin (Apple Clang).
// Identical math either way -- decode results are unaffected, only speed.
//------------------------------------------------------------------------------
#if defined(__has_builtin)
#  if __has_builtin(__builtin_sincos)
#    define OPV_HAS_BUILTIN_SINCOS 1
#  endif
#elif defined(__GNUC__) && !defined(__clang__)
#  define OPV_HAS_BUILTIN_SINCOS 1
#endif

static inline void opv_sincos(double x, double* s, double* c) {
#if defined(OPV_HAS_BUILTIN_SINCOS)
    __builtin_sincos(x, s, c);
#else
    *s = std::sin(x);
    *c = std::cos(x);
#endif
}

//------------------------------------------------------------------------------
// Constants
//------------------------------------------------------------------------------
constexpr size_t SAMPLES_PER_SYMBOL = 40;
constexpr double SAMPLE_RATE = 2168000.0;
constexpr double SYMBOL_RATE = SAMPLE_RATE / SAMPLES_PER_SYMBOL;
constexpr double FREQ_DEV = 13550.0;
constexpr double PI = 3.14159265358979323846;
constexpr double TWO_PI = 2.0 * PI;

constexpr uint32_t SYNC_WORD = 0x02B8DB;
constexpr size_t SYNC_BITS = 24;

constexpr size_t FRAME_BYTES = 134;
constexpr size_t FRAME_BITS = FRAME_BYTES * 8;
constexpr size_t ENCODED_BITS = FRAME_BITS * 2;
constexpr size_t FRAME_SYMBOLS = SYNC_BITS + ENCODED_BITS;

constexpr int SOFT_MAX = 7;
constexpr uint8_t G1_MASK = 0x67;  // 171 octal, delays {0,1,2,3,6} (was 0x4F=174, WRONG)
constexpr uint8_t G2_MASK = 0x76;  // 133 octal, delays {0,2,3,5,6} (was 0x6D=155, WRONG)
constexpr int NUM_STATES = 64;

// Sync thresholds
constexpr int SYNC_MISS_LIMIT = 3;          // Allow more misses before losing lock

// OPV Header
constexpr size_t OPV_STATION_ID_SIZE = 6;
constexpr size_t OPV_TOKEN_OFFSET = 6;
constexpr size_t OPV_RESERVED_OFFSET = 9;

using sample_t = std::complex<double>;
struct IQSample { int16_t I, Q; };

//------------------------------------------------------------------------------
// Sync State Machine
//------------------------------------------------------------------------------
// State machine mirrors frame_sync_detector_soft.vhd: HUNTING searches for the
// sync peak and on a peak goes STRAIGHT to LOCKED (capturing P(0)); LOCKED
// collects/emits the frame and performs the per-frame sync check + flywheel
// (the VHDL's VERIFYING_SYNC post-frame check is folded into LOCKED here). There
// is deliberately NO pre-frame "verify second sync" state -- the VHDL emits on
// the first peak and must never drop the leading frame.
enum class SyncState { HUNTING, LOCKED };

inline const char* state_name(SyncState s) {
    switch (s) {
        case SyncState::HUNTING: return "HUNTING";
        case SyncState::LOCKED: return "LOCKED";
    }
    return "?";
}

//------------------------------------------------------------------------------
// Symbol Lock Detector
//------------------------------------------------------------------------------
// Tracks the magnitude of the Timing Error Detector (TED) output over a
// sliding window.  When the timing loop has converged on a real signal the
// TED residual is small and stable; when running on noise it is large and
// erratic.  This gate prevents the frame-sync correlator from searching on
// noise, eliminating false locks that waste preamble frames.
//
// Hysteresis (separate lock/unlock thresholds) prevents chattering at the
// boundary.  Window size of ~100 symbols ≈ 1/20 of a frame period — fast
// enough to declare lock well within one preamble frame.
//------------------------------------------------------------------------------
class SymbolLockDetector {
public:
    static constexpr size_t  WINDOW        = 100;   // symbols to average
    static constexpr double  LOCK_THRESH   = 0.25;  // avg |TED| below → locked
    static constexpr double  UNLOCK_THRESH = 0.50;  // avg |TED| above → unlocked

    SymbolLockDetector()
        : buf_{}, idx_(0), sum_(0.0), count_(0), locked_(false) {}

    // Call once per symbol with the raw TED output from the demodulator.
    // Returns true when symbol timing is considered locked.
    //
    // may_take_lock: the timing test alone cannot tell a signal from a bare
    // carrier (a steady tone has equal early and late energy, which reads as
    // perfect timing). A caller that knows whether an MSK signal is present
    // passes that here, and lock is then never TAKEN without one. Holding a
    // lock already taken does not depend on it.
    bool update(double ted, bool may_take_lock = true) {
        double mag = std::abs(ted);

        // Subtract oldest value, add newest
        sum_ -= buf_[idx_];
        buf_[idx_] = mag;
        sum_ += mag;
        idx_ = (idx_ + 1) % WINDOW;
        if (count_ < WINDOW) ++count_;

        double avg = sum_ / count_;

        if (!locked_ && may_take_lock && count_ >= WINDOW && avg < LOCK_THRESH) {
            locked_ = true;
            fprintf(stderr, "[sym_lock] LOCKED  (avg |TED| = %.3f)\n", avg);
        } else if (locked_ && avg > UNLOCK_THRESH) {
            locked_ = false;
            fprintf(stderr, "[sym_lock] UNLOCKED (avg |TED| = %.3f)\n", avg);
        }

        return locked_;
    }

    bool is_locked() const { return locked_; }
    void reset() { sum_ = 0; count_ = 0; idx_ = 0; locked_ = false; buf_ = {}; }

    // Give up a lock for a reason other than the timing test, keeping the
    // running average so the next lock is not delayed by a refill.
    void drop(const char* why) {
        if (!locked_) return;
        locked_ = false;
        fprintf(stderr, "[sym_lock] UNLOCKED (%s)\n", why);
    }

private:
    std::array<double, WINDOW> buf_;
    size_t idx_;
    double sum_;
    size_t count_;
    bool locked_;
};

//------------------------------------------------------------------------------
// Base-40 Decoder
//------------------------------------------------------------------------------
inline std::string decode_base40(const uint8_t* bytes, size_t len = 6) {
    uint64_t value = 0;
    for (size_t i = 0; i < len; ++i) value = (value << 8) | bytes[i];
    if (value == 0) return "(empty)";
    
    std::string result;
    while (value > 0) {
        int d = value % 40;
        value /= 40;
        char c = (d == 0) ? '\0' : 
                 (d <= 26) ? ('A' + d - 1) :
                 (d <= 36) ? ('0' + d - 27) :
                 (d == 37) ? '-' : (d == 38) ? '/' : '.';
        if (c) result += c;  // Append to match HDL byte order
    }
    return result.empty() ? "(empty)" : result;
}

//------------------------------------------------------------------------------
// MSK Demodulator with AFC (Non-coherent energy detection)
//------------------------------------------------------------------------------
class MSKDemodulatorAFC {
public:
    MSKDemodulatorAFC() 
        : freq_offset_(0), phase_f1_(0), phase_f2_(0),
          prev_corr_f1_(0), prev_corr_f2_(0),
          afc_alpha_(0.001),
          // Timing recovery state
          mu_(0.0),              // Fractional sample offset (0 to 1)
          timing_freq_(0.0),     // Clock frequency offset estimate
          alpha_timing_(0.005),  // Timing loop proportional gain
          beta_timing_(0.00001), // Timing loop integral gain
          last_ted_(0.0),        // Last TED output (for symbol lock detector)
          tracking_enabled_(true) // AFC/timing integrators active (frozen when no signal)
    {}
    
    // Linear interpolation
    sample_t interp(const sample_t* s, double idx, size_t len) {
        if (idx < 0) idx = 0;
        if (idx >= len - 1) idx = len - 2;
        size_t i = static_cast<size_t>(idx);
        double f = idx - i;
        return s[i] * (1.0 - f) + s[i + 1] * f;
    }
    
    // Estimate carrier offset from spectrum (coarse AFC)
    double estimate_offset(const sample_t* samples, size_t num_samples) {
        double best_offset = 0;
        double best_energy = 0;
        
        for (double offset = -1500; offset <= 1500; offset += 25) {
            double phase_f1 = 0, phase_f2 = 0;
            double phase_inc_f1 = TWO_PI * (-FREQ_DEV + offset) / SAMPLE_RATE;
            double phase_inc_f2 = TWO_PI * (+FREQ_DEV + offset) / SAMPLE_RATE;
            
            double total_energy = 0;
            size_t test_samples = std::min(num_samples, size_t(SAMPLES_PER_SYMBOL * 1000));
            
            for (size_t sym = 0; sym < test_samples / SAMPLES_PER_SYMBOL; ++sym) {
                std::complex<double> corr_f1(0), corr_f2(0);
                
                for (size_t i = 0; i < SAMPLES_PER_SYMBOL; ++i) {
                    size_t idx = sym * SAMPLES_PER_SYMBOL + i;
                    std::complex<double> lo_f1(std::cos(phase_f1), std::sin(phase_f1));
                    std::complex<double> lo_f2(std::cos(phase_f2), std::sin(phase_f2));
                    
                    corr_f1 += samples[idx] * std::conj(lo_f1);
                    corr_f2 += samples[idx] * std::conj(lo_f2);
                    
                    phase_f1 += phase_inc_f1;
                    phase_f2 += phase_inc_f2;
                }
                
                total_energy += std::norm(corr_f1) + std::norm(corr_f2);
            }
            
            if (total_energy > best_energy) {
                best_energy = total_energy;
                best_offset = offset;
            }
        }
        
        // Fine tune
        double fine_best = best_offset;
        for (double offset = best_offset - 30; offset <= best_offset + 30; offset += 5) {
            double phase_f1 = 0, phase_f2 = 0;
            double phase_inc_f1 = TWO_PI * (-FREQ_DEV + offset) / SAMPLE_RATE;
            double phase_inc_f2 = TWO_PI * (+FREQ_DEV + offset) / SAMPLE_RATE;
            
            double total_energy = 0;
            size_t test_samples = std::min(num_samples, size_t(SAMPLES_PER_SYMBOL * 1000));
            
            for (size_t sym = 0; sym < test_samples / SAMPLES_PER_SYMBOL; ++sym) {
                std::complex<double> corr_f1(0), corr_f2(0);
                
                for (size_t i = 0; i < SAMPLES_PER_SYMBOL; ++i) {
                    size_t idx = sym * SAMPLES_PER_SYMBOL + i;
                    std::complex<double> lo_f1(std::cos(phase_f1), std::sin(phase_f1));
                    std::complex<double> lo_f2(std::cos(phase_f2), std::sin(phase_f2));
                    
                    corr_f1 += samples[idx] * std::conj(lo_f1);
                    corr_f2 += samples[idx] * std::conj(lo_f2);
                    
                    phase_f1 += phase_inc_f1;
                    phase_f2 += phase_inc_f2;
                }
                
                total_energy += std::norm(corr_f1) + std::norm(corr_f2);
            }
            
            if (total_energy > best_energy) {
                best_energy = total_energy;
                fine_best = offset;
            }
        }
        
        return fine_best;
    }
    
    void set_freq_offset(double offset) { freq_offset_ = offset; }
    
    void demodulate(const sample_t* samples, size_t num_samples,
                    std::vector<double>& soft_out,
                    std::vector<double>* ted_out = nullptr) {
        soft_out.clear();
        if (ted_out) ted_out->clear();
        
        double phase_inc_f1 = TWO_PI * (-FREQ_DEV + freq_offset_) / SAMPLE_RATE;
        double phase_inc_f2 = TWO_PI * (+FREQ_DEV + freq_offset_) / SAMPLE_RATE;
        
        // Early-late spacing: T/4 = 10 samples
        const double EL_OFFSET = SAMPLES_PER_SYMBOL / 4.0;
        
        // Current sample position (fractional)
        double pos = mu_;
        
        // Process symbols while we have enough samples
        // Need: pos + SPS + EL_OFFSET < num_samples
        while (pos + SAMPLES_PER_SYMBOL + EL_OFFSET < num_samples) {
            
            std::complex<double> corr_f1(0, 0), corr_f2(0, 0);
            std::complex<double> corr_f1_e(0, 0), corr_f2_e(0, 0);  // Early
            std::complex<double> corr_f1_l(0, 0), corr_f2_l(0, 0);  // Late
            
            // Recursive NCO: seed the two LO phasors once per symbol (one sincos
            // pair each) and the per-sample step rotators from the current phase
            // increments, then advance with a complex multiply per sample instead
            // of cos/sin every sample. Re-seeding each symbol bounds the phasor
            // magnitude drift to <= SPS steps, so no renormalization is needed.
            // Bit-equivalent to the original: lo = exp(j*(phase + i*phase_inc)).
            std::complex<double> lo1(std::cos(phase_f1_), std::sin(phase_f1_));
            std::complex<double> lo2(std::cos(phase_f2_), std::sin(phase_f2_));
            const std::complex<double> w1(std::cos(phase_inc_f1), std::sin(phase_inc_f1));
            const std::complex<double> w2(std::cos(phase_inc_f2), std::sin(phase_inc_f2));
            
            // Integrate over symbol period
            for (size_t i = 0; i < SAMPLES_PER_SYMBOL; ++i) {
                double p_on = pos + i;
                double p_early = p_on - EL_OFFSET;
                double p_late = p_on + EL_OFFSET;
                
                sample_t s_on = interp(samples, p_on, num_samples);
                sample_t s_e = (p_early >= 0) ? interp(samples, p_early, num_samples) : samples[0];
                sample_t s_l = interp(samples, p_late, num_samples);
                
                corr_f1 += s_on * std::conj(lo1);
                corr_f2 += s_on * std::conj(lo2);
                corr_f1_e += s_e * std::conj(lo1);
                corr_f2_e += s_e * std::conj(lo2);
                corr_f1_l += s_l * std::conj(lo1);
                corr_f2_l += s_l * std::conj(lo2);
                
                lo1 *= w1;
                lo2 *= w2;
            }
            
            // Update persistent phases (advance one symbol's worth of phase)
            phase_f1_ += SAMPLES_PER_SYMBOL * phase_inc_f1;
            phase_f2_ += SAMPLES_PER_SYMBOL * phase_inc_f2;
            
            // Wrap phases
            while (phase_f1_ > PI) phase_f1_ -= TWO_PI;
            while (phase_f1_ < -PI) phase_f1_ += TWO_PI;
            while (phase_f2_ > PI) phase_f2_ -= TWO_PI;
            while (phase_f2_ < -PI) phase_f2_ += TWO_PI;
            
            double e1 = std::norm(corr_f1);
            double e2 = std::norm(corr_f2);
            
            // Soft decision
            soft_out.push_back(e2 - e1);
            
            // === Timing Error Detector (Early-Late Gate) ===
            double ted;
            if (e1 > e2) {
                double ee = std::norm(corr_f1_e);
                double el = std::norm(corr_f1_l);
                ted = (el - ee) / (el + ee + 1e-10);
            } else {
                double ee = std::norm(corr_f2_e);
                double el = std::norm(corr_f2_l);
                ted = (el - ee) / (el + ee + 1e-10);
            }
            
            // 2nd order loop filter
            // Only update integrators when tracking a real signal.
            // On noise the TED and AFC chase random correlations,
            // causing drift that hurts acquisition when a real signal arrives.
            if (tracking_enabled_) {
                timing_freq_ += beta_timing_ * ted;
                timing_freq_ = std::clamp(timing_freq_, -0.1, 0.1);
            }
            double timing_adj = alpha_timing_ * ted + timing_freq_;
            timing_adj = std::clamp(timing_adj, -2.0, 2.0);  // Max 2 samples per symbol
            
            // Record TED for symbol lock detector
            last_ted_ = ted;
            if (ted_out) ted_out->push_back(ted);
            
            // === AFC ===
            if (tracking_enabled_ && soft_out.size() > 1) {
                std::complex<double> dom, prev_dom;
                if (e1 > e2) {
                    dom = corr_f1;
                    prev_dom = prev_corr_f1_;
                } else {
                    dom = corr_f2;
                    prev_dom = prev_corr_f2_;
                }
                
                double pd = std::arg(dom * std::conj(prev_dom));
                double ferr = pd * SYMBOL_RATE / TWO_PI;
                
                freq_offset_ += afc_alpha_ * ferr;
                freq_offset_ = std::clamp(freq_offset_, -2000.0, 2000.0);
                
                phase_inc_f1 = TWO_PI * (-FREQ_DEV + freq_offset_) / SAMPLE_RATE;
                phase_inc_f2 = TWO_PI * (+FREQ_DEV + freq_offset_) / SAMPLE_RATE;
            }
            
            prev_corr_f1_ = corr_f1;
            prev_corr_f2_ = corr_f2;
            
            // Advance to next symbol with timing adjustment
            pos += SAMPLES_PER_SYMBOL + timing_adj;
        }
        
        // Save fractional remainder for next chunk
        // mu_ = how far into the next symbol period we are
        size_t samples_used = static_cast<size_t>(pos);
        mu_ = pos - samples_used;
        
        // We need to remember how many samples to skip at the start of next chunk
        // This is stored implicitly: next call should start at sample 0, but
        // we need to account for the fact that we stopped mid-stream.
        // Actually, for streaming, we need to handle this differently...
        
        // For streaming: we consumed 'pos' samples worth, next chunk starts fresh
        // but mu_ tells us our timing phase within a symbol
        leftover_samples_ = num_samples - samples_used;
    }
    
    double get_freq_offset() const { return freq_offset_; }
    double get_timing_freq() const { return timing_freq_; }
    double get_last_ted() const { return last_ted_; }
    void set_afc_bandwidth(double alpha) { afc_alpha_ = alpha; }
    void set_tracking_enabled(bool en) { tracking_enabled_ = en; }
    // Forget the clock-rate estimate. While tracking is off the estimate is
    // frozen but still applied to every symbol, so a value left over from the
    // last transmission keeps walking the timing, and the next transmission
    // starts from wherever that led. Stations' clocks differ by parts per
    // million; the leftover values seen were a hundred times that, which is
    // loop noise and not a measurement worth keeping.
    void restart_timing() { timing_freq_ = 0.0; }
    // Where, within the first sample of the next block, the next symbol starts
    // (0 to 1). Used with a block that the caller has cut to start on a symbol
    // boundary it knows from elsewhere (DeBudaAcquisition).
    void set_timing_phase(double fraction_of_a_sample) { mu_ = fraction_of_a_sample; }
    size_t get_leftover() const { return leftover_samples_; }

private:
    double freq_offset_;
    double phase_f1_, phase_f2_;
    std::complex<double> prev_corr_f1_, prev_corr_f2_;
    double afc_alpha_;
    
    // Timing recovery
    double mu_;              // Fractional timing offset (0 to 1 symbol)
    double timing_freq_;     // Timing frequency offset estimate
    double alpha_timing_;    // Loop proportional gain
    double beta_timing_;     // Loop integral gain
    double last_ted_;        // Last TED output for symbol lock detection
    bool tracking_enabled_;   // When false, freeze AFC and timing integrators
    size_t leftover_samples_ = 0;
};

//------------------------------------------------------------------------------
// Coherent MSK Demodulator with Costas Loop
//------------------------------------------------------------------------------
// This demodulator recovers carrier phase using a decision-directed Costas loop.
// Instead of energy detection (|corr|²), it uses the real part of phase-aligned
// correlations, providing ~3dB improvement at low SNR.
//
// Architecture:
//   1. Correlate with F1 and F2 tones (same as non-coherent)
//   2. Track carrier phase using Costas loop feedback
//   3. Rotate correlations to align with reference phase
//   4. Soft decision = Re(corr_f2) - Re(corr_f1) (signed, not magnitude!)
//
// The differential encoding in OPV resolves the 180° phase ambiguity.
//------------------------------------------------------------------------------
class CoherentMSKDemodulator {
public:
    CoherentMSKDemodulator() 
        : freq_offset_(0),
          // pll_alpha_/pll_beta_ are vestigial now: demodulate() uses fixed Costas
          // gains; set_pll_bandwidth() (called from the driver) still writes them.
          pll_alpha_(0.01),
          pll_beta_(0.001)
    { recompute_corr_consts(); default_timing_gains(); }
    
    // Estimate carrier offset from spectrum (coarse AFC) - same as non-coherent
    // ---- iterative radix-2 FFT (in-place, N a power of two) ----
    static void fft_inplace(std::vector<std::complex<double>>& a) {
        size_t N = a.size();
        for (size_t i = 1, j = 0; i < N; ++i) {          // bit-reversal permutation
            size_t bit = N >> 1;
            for (; j & bit; bit >>= 1) j ^= bit;
            j ^= bit;
            if (i < j) std::swap(a[i], a[j]);
        }
        for (size_t len = 2; len <= N; len <<= 1) {
            double ang = -TWO_PI / (double)len;
            std::complex<double> wlen(std::cos(ang), std::sin(ang));
            for (size_t i = 0; i < N; i += len) {
                std::complex<double> w(1.0, 0.0);
                for (size_t k = 0; k < len/2; ++k) {
                    std::complex<double> u = a[i+k], v = a[i+k+len/2]*w;
                    a[i+k] = u + v; a[i+k+len/2] = u - v;
                    w *= wlen;
                }
            }
        }
    }

    // de Buda coarse carrier estimate. Squaring removes the MSK data, leaving
    // spectral lines at 2*foff +/- 2*FREQ_DEV; their midpoint/2 is foff. Returns
    // the REFERENCE CORRECTION (= -foff): set_freq_offset() of this value centres
    // the tone correlators so the Costas only has to track the residual. (The
    // seed sign was validated in the offline model -- +foff diverges.)
    // de Buda coarse carrier estimate (Welch-averaged for low-SNR robustness).
    // Square removes the MSK data -> deterministic lines at 2*foff +/- 2*FREQ_DEV;
    // averaging |FFT(s^2)|^2 over many windows stacks the lines while noise averages
    // down. Midpoint of the two lines is 2*foff. Returns the REFERENCE CORRECTION
    // (= -foff) for set_freq_offset(); a confidence gate returns 0 (do no harm) when
    // no clear line is present. Seed sign validated in the offline model.
    // de Buda coarse carrier estimate (Welch-averaged, joint two-line search).
    // Squaring removes the MSK data, leaving deterministic lines at 2*foff +/- 2*FREQ_DEV
    // (always exactly 4*FREQ_DEV apart). Averaging |FFT(s^2)|^2 over many windows stacks
    // the lines while noise averages down; a joint scan over candidate offsets finds the
    // pair. Returns the REFERENCE CORRECTION (= -foff) for set_freq_offset(); a confidence
    // gate returns 0 (do no harm) when no clear pair is present. Seed sign and the +/-15 kHz
    // span (LEO Doppler at 435 MHz + LO offset) chosen to cover real on-orbit conditions.
    double estimate_offset(const sample_t* samples, size_t num_samples) {
        const size_t W = 32768;
        if (num_samples < W) return 0.0;
        const size_t K = std::min<size_t>(512, num_samples / W);
        std::vector<double> P(W, 0.0);
        std::vector<std::complex<double>> buf(W);
        for (size_t w = 0; w < K; ++w) {
            const sample_t* base = samples + w * W;
            for (size_t i = 0; i < W; ++i) { std::complex<double> s = base[i]; buf[i] = s * s; }
            fft_inplace(buf);
            for (size_t k = 0; k < W; ++k) P[k] += std::norm(buf[k]);
        }
        const double binHz = SAMPLE_RATE / (double)W;
        auto Pat = [&](double f)->double {              // power at frequency f (wraps)
            long k = std::lround(f / binHz) % (long)W; if (k < 0) k += (long)W;
            return P[(size_t)k];
        };
        // joint scan: the two lines sit at 2*foff +/- 2*FREQ_DEV
        const double foff_max = 5000.0;   // pre-corrected residual + LO offset; widen if uncorrected
        double best = -1.0, bestf = 0.0;
        for (double fc = -foff_max; fc <= foff_max; fc += binHz * 0.5) {
            double sc = Pat(2.0*fc - 2.0*FREQ_DEV) + Pat(2.0*fc + 2.0*FREQ_DEV);
            if (sc > best) { best = sc; bestf = fc; }
        }
        std::vector<double> tmp(P);                      // confidence gate vs median floor
        std::nth_element(tmp.begin(), tmp.begin() + W/2, tmp.end());
        double floor = tmp[W/2] + 1e-12;
        if (best < 16.0 * floor) return 0.0;             // no clear pair -> don't detune
        return -bestf;                                   // reference correction
    }
    
    void set_freq_offset(double offset) { freq_offset_ = offset; recompute_corr_consts(); }
    
    // Front-end (batch / native 40 sps): per-symbol tone correlations over fixed
    // integer windows, continuous-phase reference. Active tone lands its energy
    // on the imaginary axis (sign = differential precoding); wrong-tone crosstalk
    // lands on the real axis. Feeds combine(); the fractional track_correlations()
    // is the channelized-rate alternative. No sync word -- protocol-agnostic.
    void batch_correlations(const sample_t* samples, size_t num_samples,
                            std::vector<std::complex<double>>& Y1,
                            std::vector<std::complex<double>>& Y2) const {
        size_t nsym = num_samples / SAMPLES_PER_SYMBOL;
        Y1.assign(nsym, std::complex<double>(0,0));
        Y2.assign(nsym, std::complex<double>(0,0));
        if (nsym < 3) return;
        const double inc1 = TWO_PI * (-FREQ_DEV + freq_offset_) / SAMPLE_RATE;
        const double inc2 = TWO_PI * (+FREQ_DEV + freq_offset_) / SAMPLE_RATE;
        const std::complex<double> w1(std::cos(inc1), std::sin(inc1));
        const std::complex<double> w2(std::cos(inc2), std::sin(inc2));
        for (size_t k = 0; k < nsym; ++k) {
            double b1 = inc1 * (double)(k * SAMPLES_PER_SYMBOL);
            double b2 = inc2 * (double)(k * SAMPLES_PER_SYMBOL);
            std::complex<double> lo1(std::cos(b1), std::sin(b1));
            std::complex<double> lo2(std::cos(b2), std::sin(b2));
            std::complex<double> a1(0,0), a2(0,0);
            for (size_t i = 0; i < SAMPLES_PER_SYMBOL; ++i) {
                size_t n = k * SAMPLES_PER_SYMBOL + i;
                a1 += samples[n] * lo1;  a2 += samples[n] * lo2;
                lo1 *= w1;               lo2 *= w2;
            }
            Y1[k] = a1;  Y2[k] = a2;
        }
    }
    double get_freq_offset() const { return freq_offset_; }

    // ====================================================================
    // Fractional-timing front-end (for the A53 / native channelized rate)
    // --------------------------------------------------------------------
    // The batch demodulate() above assumes an integer SAMPLES_PER_SYMBOL and
    // fixed windows k*SPS. At a channelized rate (~11.53 sps for a 625 ksps
    // FunCube+ channel) the samples/symbol is non-integer, so we recover symbol
    // timing with a PI loop instead of slicing fixed windows. SPS becomes a
    // nominal real number (sps_nom_); the loop tracks the true symbol instants.
    //
    // track_correlations() emits the per-symbol tone correlations Y1,Y2 at the
    // recovered instants -- the SAME quantities the batch path builds -- so the
    // existing Costas + Massey + parity back-end consumes them unchanged.
    // ====================================================================
    void set_nominal_sps(double sps) {
        sps_nom_ = sps;
        recompute_corr_consts();
        if (!timing_gains_set_) default_timing_gains();
    }
    void set_ted_decim(int d) { ted_decim_ = (d < 1) ? 1 : d; }
    void set_mf_taps(int m)   { mf_taps_ = (m < 0) ? 0 : m; recompute_corr_consts(); }
    int  get_mf_taps() const  { return cc_M_; }
    int  get_ted_decim() const { return ted_decim_; }
    double get_nominal_sps() const { return sps_nom_; }

    // Design the PI timing loop from a normalized loop bandwidth (Bn*T) and
    // damping. ted_slope_ is the measured normalized TED gain (err per sample
    // of timing error); defaults are validated in the offline model.
    void set_timing_bandwidth(double BnT, double zeta = 1.0) {
        double wnT = TWO_PI * BnT;
        alpha_t_ = (2.0 * zeta * wnT) / ted_slope_;
        beta_t_  = (wnT * wnT)        / ted_slope_;
        timing_gains_set_ = true;
    }
    void set_timing_gains(double a, double b) { alpha_t_ = a; beta_t_ = b; timing_gains_set_ = true; }
    double timing_alpha() const { return alpha_t_; }
    double timing_beta()  const { return beta_t_; }

    // Default timing loop gains, proportional to samples per symbol:
    //     alpha = 0.0032 * sps      beta = 2.56e-6 * sps
    // (0.128 and 1.02e-4 at 40 sps; 0.0369 and 2.95e-5 at 11.53 sps).
    //
    // These replace fixed gains of 0.06 and 0.0025, which let the integrator
    // random-walk on noise even while tracking a signal. Measured 21 December
    // 2026, frames intact out of 276, 300 ms of noise before each burst,
    // 500 Hz carrier offset, signal-to-noise ratio per sample at 40 sps:
    //
    //     gains (alpha, beta)      -4 dB   -6 dB   -8 dB   -9 dB
    //     0.06,  0.0025  (old)      276     199      70      75
    //     0.64,  0.00256            276     276     163      76
    //     0.256, 0.00041            276     276     266     238
    //     0.128, 0.0001024 (new)    276     276     276     273
    //
    // All four tracked a 40 ppm sample clock difference at 12 dB, and the new
    // gains a 100 ppm one. At 11.53 sps (625 ksps channel), at 1.4, -0.6, -2.6
    // and -3.6 dB per sample, the old gains delivered 257, 123, 59 and 35 of
    // 276 and the new ones 276 each time.
    //
    // The numbers were chosen by measurement, not from a loop design: this
    // error detector's response is almost flat within a sample or two of
    // correct timing (mean error 1e-5 at one sample off and 8e-5 at two, at
    // 40 sps on a clean signal), so a bandwidth-and-damping calculation from a
    // fixed slope does not describe it.
    void default_timing_gains() {
        alpha_t_ = 0.0032  * sps_nom_;
        beta_t_  = 2.56e-6 * sps_nom_;
    }

    // Interpolating matched filter: tone correlations over one symbol of length
    // sps_nom_, sampled at MF_M sub-points, continuous-phase reference evaluated
    // at the absolute fractional position `base`. Mirrors the batch reference
    // (lo = e^{+j inc n}; Y = sum s*lo) but at fractional positions.
    void corr_at(const sample_t* s, size_t n, double base,
                 std::complex<double>& Y1, std::complex<double>& Y2) const {
        // inc1/inc2/M/step and the per-step rotators w1/w2 depend only on
        // sps_nom_ and freq_offset_ -- loop invariants, cached by
        // recompute_corr_consts() and refreshed when either setter is called.
        // Only lo1/lo2 (which depend on the per-call position) are computed here.
        const int    M    = cc_M_;
        const double step = cc_step_;
        // LO phase is referenced to the ABSOLUTE sample position (base + the
        // cumulative streaming offset) so the tone reference is phase-continuous
        // across streaming chunk boundaries (strm_abs_base_ is 0 for batch).
        // The phasor lo*_0 is factored OUT of the loop; inside, the cached power
        // table cc_wpow*[j] replaces the old loop-carried `lo *= w`, leaving an
        // independent float MAC the compiler/NEON can vectorize. cos/sin stay in
        // double (the phase argument grows large); the loop and Y are float/double.
        const double ph   = base + strm_abs_base_;
        double c1, sn1, c2, sn2;
        opv_sincos(cc_inc1_*ph, &sn1, &c1);   // one sincos per tone, not cos+sin
        opv_sincos(cc_inc2_*ph, &sn2, &c2);
        const std::complex<float> lo1_0((float)c1, (float)sn1);
        const std::complex<float> lo2_0((float)c2, (float)sn2);
        const std::complex<float>* __restrict wp1 = cc_wpow1_.data();
        const std::complex<float>* __restrict wp2 = cc_wpow2_.data();
        std::complex<float> s1(0.f, 0.f), s2(0.f, 0.f);
        for (int j = 0; j < M; ++j) {
            std::complex<float> v = interp_cubic_f(s, base + j*step, n);
            s1 += v*wp1[j];  s2 += v*wp2[j];
        }
        std::complex<float> a1 = lo1_0*s1, a2 = lo2_0*s2;
        Y1 = std::complex<double>(a1.real(), a1.imag());
        Y2 = std::complex<double>(a2.real(), a2.imag());
    }

    // PI timing loop with normalized ML-gradient TED (err = Re{conj(y)*dy/dtau},
    // y the dominant tone). Produces timing-recovered Y1,Y2.
    void track_correlations(const sample_t* s, size_t n,
                            std::vector<std::complex<double>>& Y1o,
                            std::vector<std::complex<double>>& Y2o) {
        Y1o.clear();  Y2o.clear();
        const double EL = el_offset_;
        double pos = EL + 1.0, freq = 0.0;
        while (pos + sps_nom_ + EL + 2.0 < (double)n) {
            std::complex<double> Y1, Y2, Y1e, Y2e, Y1l, Y2l;
            corr_at(s, n, pos,      Y1,  Y2);
            corr_at(s, n, pos - EL, Y1e, Y2e);
            corr_at(s, n, pos + EL, Y1l, Y2l);
            bool t1 = std::norm(Y1) > std::norm(Y2);
            std::complex<double> ya = t1 ? Y1 : Y2;
            std::complex<double> dy = t1 ? (Y1l - Y1e) : (Y2l - Y2e);
            double err = (ya.real()*dy.real() + ya.imag()*dy.imag())
                       / (std::norm(ya) + 1e-9);
            freq += beta_t_ * err;
            freq  = std::clamp(freq, -0.05, 0.05);
            double adj = alpha_t_ * err + freq;
            adj = std::clamp(adj, -2.0, 2.0);
            Y1o.push_back(Y1);  Y2o.push_back(Y2);
            pos += sps_nom_ + adj;
        }
    }

    // Back-end: decision-switched Costas + Massey 2T combine + soft differential
    // decode, emitting BOTH parity interpretations (dec0, dec1). No sync word and
    // no polarity decision are made here -- the sync correlator (which owns the
    // protocol) resolves the 4-fold parity/polarity ambiguity downstream. The
    // front-end (batch or fractional-tracked) supplies the tone correlations.
    // This is what keeps the demodulator protocol-agnostic and reusable.
    void combine(const std::vector<std::complex<double>>& Y1,
                 const std::vector<std::complex<double>>& Y2,
                 std::vector<double>& dec0, std::vector<double>& dec1) const {
        size_t nsym = Y1.size();
        dec0.assign(nsym, 0.0);  dec1.assign(nsym, 0.0);
        if (nsym < 3) return;
        // Decision-switched Costas (Hodgart form) -> de-rotated arms X, Yv.
        // Runs once; it is parity-independent (operates on the dominant tone).
        std::vector<double> X(nsym, 0.0), Yv(nsym, 0.0);
        {
            const double pll_a = 0.01, pll_b = 2e-4;
            double theta = 0.0, freq = 0.0;
            for (size_t k = 0; k < nsym; ++k) {
                std::complex<double> rot(std::cos(theta), -std::sin(theta));
                std::complex<double> y1 = Y1[k]*rot, y2 = Y2[k]*rot;
                X[k]  = y1.imag();  Yv[k] = y2.imag();
                const std::complex<double>& act = (std::norm(y2) > std::norm(y1)) ? y2 : y1;
                double m = std::abs(act) + 1e-9;
                double err = -(act.real() * ((act.imag() < 0) ? -1.0 : 1.0)) / m;
                freq  += pll_b * err;
                theta += pll_a * err + freq;
            }
        }
        auto boxplus = [](double a, double b) {
            double s = ((a < 0) != (b < 0)) ? -1.0 : 1.0;
            return s * std::min(std::fabs(a), std::fabs(b));
        };
        for (int parity = 0; parity < 2; ++parity) {
            std::vector<double> enc(nsym, 0.0);
            for (size_t i = 0; i + 1 < nsym; ++i) {
                double A = X[i] + X[i+1], B = Yv[i] + Yv[i+1];
                double sgn = (((i + parity) & 1) == 0) ? 1.0 : -1.0;
                enc[i] = A - sgn * B;
            }
            std::vector<double>& dec = (parity == 0) ? dec0 : dec1;
            dec[0] = 0.0;
            for (size_t i = 1; i < nsym; ++i) dec[i] = boxplus(enc[i], enc[i-1]);
        }
    }

    // Streaming front-end: stateful across chunks. Carries the timing loop, the
    // Costas phase, and the 2T/differential boundary state so the symbol stream
    // is CONTINUOUS across block boundaries (a dropped symbol would flip parity).
    // Emits both parity streams (dec0,dec1) for the symbols completed in this
    // block, and reports how many input samples were consumed; the caller keeps
    // the unconsumed tail and prepends it to the next block.
    void demodulate_stream(const sample_t* s, size_t n,
                           std::vector<double>& dec0, std::vector<double>& dec1,
                           size_t& consumed,
                           std::vector<std::complex<double>>* Y1dbg = nullptr,
                           std::vector<std::complex<double>>* Y2dbg = nullptr) {
        if (!strm_init_) { strm_pos_ = el_offset_ + 1.0; strm_init_ = true; }
        const double EL = el_offset_;
        auto boxplus = [](double a, double b) {
            double sg = ((a < 0) != (b < 0)) ? -1.0 : 1.0;
            return sg * std::min(std::fabs(a), std::fabs(b));
        };
        double pos = strm_pos_;
        // Forward margin must cover the LATE gate's matched-filter footprint
        // (base=pos+EL, M sub-samples spanning ~sps_nom_) plus the cubic interp
        // margin, with slack -- otherwise interp_lin clamps the tail samples and
        // corrupts X[last] (which also poisons the prior symbol's 2T pairing).
        // Any symbol short of this is deferred; the leftover tail carries it to
        // the next block where the prepended samples give it clean context.
        const double fwd_margin = sps_nom_ + EL + 4.0;
        while (pos + fwd_margin < (double)n && pos - EL - 1.0 >= 0.0) {
            std::complex<double> Y1, Y2;
            corr_at(s, n, pos, Y1, Y2);          // on-time gate: needed every symbol
            if (Y1dbg) Y1dbg->push_back(Y1);
            if (Y2dbg) Y2dbg->push_back(Y2);

            // Timing TED needs the early/late gates (2 extra corr_at). They drive
            // tracking only, so once running we update every ted_decim_ symbols and
            // coast on the integral (NCO frequency) between updates -- cutting the
            // dominant cost toward 1 corr_at/symbol. ted_decim_==1 -> every symbol
            // (bit-exact with the pre-decimation path).
            double adj;
            if (!tracking_) {
                // No signal: do not let the loops chase noise. The early and
                // late gates are skipped altogether (they only feed the loop),
                // which also cuts the idle cost to one correlation per symbol.
                adj = 0.0;
            } else if (ted_decim_ <= 1 || (strm_symctr_ % (long)ted_decim_) == 0) {
                std::complex<double> Y1e, Y2e, Y1l, Y2l;
                corr_at(s, n, pos - EL, Y1e, Y2e);
                corr_at(s, n, pos + EL, Y1l, Y2l);
                bool t1 = std::norm(Y1) > std::norm(Y2);
                std::complex<double> ya = t1 ? Y1 : Y2;
                std::complex<double> dy = t1 ? (Y1l - Y1e) : (Y2l - Y2e);
                double terr = (ya.real()*dy.real() + ya.imag()*dy.imag()) / (std::norm(ya) + 1e-9);
                strm_tfreq_ += beta_t_ * terr;
                strm_tfreq_  = std::clamp(strm_tfreq_, -0.05, 0.05);
                adj = std::clamp(alpha_t_ * terr + strm_tfreq_, -2.0, 2.0);
            } else {
                adj = std::clamp(strm_tfreq_, -2.0, 2.0);   // coast on the integral
            }
            strm_symctr_++;

            // decision-switched Costas (streaming) -> de-rotated arms.
            // TWO DECOUPLED per-tone carrier loops: the two MSK tones share carrier
            // frequency but sit at a constant phase offset, so a single switched
            // accumulator cannot lock both. Track each tone's phase independently.
            double cth1, sth1, cth2, sth2;
            opv_sincos(cb_theta_,  &sth1, &cth1);
            opv_sincos(cb_theta2_, &sth2, &cth2);
            std::complex<double> y1 = Y1*std::complex<double>(cth1, -sth1);
            std::complex<double> y2 = Y2*std::complex<double>(cth2, -sth2);
            double Xk = y1.imag(), Yvk = y2.imag();
            if (!tracking_) {
                // held: phases stay where they are, integrators stay at zero
            } else if (std::norm(y2) > std::norm(y1)) {
                double m = std::abs(y2) + 1e-9;
                double cerr = -(y2.real() * ((y2.imag() < 0) ? -1.0 : 1.0)) / m;
                cb_cfreq2_ += 2e-4 * cerr;  cb_theta2_ += 0.01 * cerr;
            } else {
                double m = std::abs(y1) + 1e-9;
                double cerr = -(y1.real() * ((y1.imag() < 0) ? -1.0 : 1.0)) / m;
                cb_cfreq_  += 2e-4 * cerr;  cb_theta_  += 0.01 * cerr;
            }
            cb_theta_  += cb_cfreq_;   // free-run both every symbol
            cb_theta2_ += cb_cfreq2_;

            // 2T combine + soft-differential, one-symbol delayed (needs X[k+1]).
            if (cb_have_) {
                double A = cb_Xp_ + Xk, B = cb_Yvp_ + Yvk;
                for (int parity = 0; parity < 2; ++parity) {
                    double sgn = (((cb_idx_ + parity) & 1) == 0) ? 1.0 : -1.0;
                    double enc = A - sgn * B;
                    double encprev = (parity == 0) ? cb_e0p_ : cb_e1p_;
                    double decv = cb_have2_ ? boxplus(enc, encprev) : 0.0;
                    if (parity == 0) { dec0.push_back(decv); cb_e0p_ = enc; }
                    else             { dec1.push_back(decv); cb_e1p_ = enc; }
                }
                cb_have2_ = true;
                cb_idx_++;
            }
            cb_Xp_ = Xk; cb_Yvp_ = Yvk; cb_have_ = true;
            pos += sps_nom_ + adj;
        }
        double keep_from = pos - EL - 1.0;
        if (keep_from < 0.0) keep_from = 0.0;
        if (keep_from > (double)n) keep_from = (double)n;
        consumed = (size_t)keep_from;
        strm_pos_ = pos - (double)consumed;
        strm_abs_base_ += (double)consumed;   // keep tone LO phase continuous across chunks
    }

    // Loop hold. With tracking off, the timing loop and both Costas loops are
    // frozen with their integrators at zero, so noise cannot walk them away
    // from nominal before a signal arrives. Tracking is ON by default, which is
    // the behaviour this class always had; CoherentChannelReceiver turns it off
    // while it has no signal.
    //
    // Why this matters (measured 19 and 21 December 2026): left running on
    // noise, the timing integrator random-walks to a large fraction of its
    // +/-0.05 limit within a few hundred milliseconds. Its time constant is
    // seconds, so it is still far off when a burst arrives and the receiver
    // samples the whole burst with a standing timing error.
    void set_tracking(bool on) {
        tracking_ = on;
        if (!on) { strm_tfreq_ = 0.0; cb_cfreq_ = 0.0; cb_cfreq2_ = 0.0; }
    }
    bool tracking() const { return tracking_; }

    // Start (or restart) on a signal that DeBudaAcquisition has just found.
    //   carrier_hz : the signal's carrier offset
    //   boundary   : a symbol starts at absolute sample == boundary (mod sps)
    // The tone references are moved onto the carrier, the loops start from
    // zero, and the next symbol window is slid forward (by less than one
    // symbol) to start on a symbol boundary. The symbol stream is NOT
    // continuous across this call, so only call it while no frame is being
    // collected.
    void acquire(double carrier_hz, double boundary) {
        set_freq_offset(-carrier_hz);     // freq_offset_ is the reference correction (= -offset)
        if (!strm_init_) { strm_pos_ = el_offset_ + 1.0; strm_init_ = true; }
        double slide = std::fmod(boundary - (strm_abs_base_ + strm_pos_), sps_nom_);
        if (slide < 0.0) slide += sps_nom_;
        strm_pos_ += slide;
        strm_tfreq_ = 0.0;
        cb_theta_ = 0.0;  cb_cfreq_ = 0.0;
        cb_theta2_ = 0.0; cb_cfreq2_ = 0.0;
        cb_have_ = false; cb_have2_ = false;   // 2T pairing restarts after the slide
        tracking_ = true;
    }

    // How far the current symbol window is from a boundary reported by
    // DeBudaAcquisition, in samples, within +/- half a symbol.
    double timing_offset_from(double boundary) const {
        double d = std::fmod(strm_abs_base_ + strm_pos_ - boundary, sps_nom_);
        if (d >  0.5 * sps_nom_) d -= sps_nom_;
        if (d < -0.5 * sps_nom_) d += sps_nom_;
        return d;
    }

    void reset_stream() {
        strm_init_ = false; strm_tfreq_ = 0.0; strm_abs_base_ = 0.0; strm_symctr_ = 0;
        cb_theta_ = 0.0; cb_cfreq_ = 0.0;
        cb_theta2_ = 0.0; cb_cfreq2_ = 0.0;
        cb_have_ = false; cb_have2_ = false; cb_idx_ = 0;
        cb_Xp_ = cb_Yvp_ = cb_e0p_ = cb_e1p_ = 0.0;
    }

    // Float (complex<float>) cubic Catmull-Rom interpolator for the corr_at hot
    // loop. Indexing/clamping is done in double for positional accuracy; the
    // sample arithmetic runs in float for NEON lane width + bandwidth on the A53.
    static std::complex<float> interp_cubic_f(const sample_t* s, double idx, size_t len) {
        if (idx < 1) idx = 1;
        if (idx >= (double)(len - 2)) idx = (double)(len - 3);
        size_t i = (size_t)idx;
        float f = (float)(idx - (double)i);
        std::complex<float> a((float)s[i-1].real(), (float)s[i-1].imag());
        std::complex<float> b((float)s[i  ].real(), (float)s[i  ].imag());
        std::complex<float> c((float)s[i+1].real(), (float)s[i+1].imag());
        std::complex<float> d((float)s[i+2].real(), (float)s[i+2].imag());
        return b + 0.5f*f*(c - a + f*(2.0f*a - 5.0f*b + 4.0f*c - d + f*(3.0f*(b - c) + d - a)));
    }

    static sample_t interp_lin(const sample_t* s, double idx, size_t len) {
        // Cubic (Catmull-Rom) interpolation; the coherent 2T detector is more
        // timing-sensitive than the non-coherent path, and cubic measurably
        // out-performs linear here (validated in the offline model).
        if (idx < 1) idx = 1;
        if (idx >= (double)(len - 2)) idx = (double)(len - 3);
        size_t i = (size_t)idx;
        double f = idx - (double)i;
        sample_t a = s[i-1], b = s[i], c = s[i+1], d = s[i+2];
        return b + 0.5*f*(c - a + f*(2.0*a - 5.0*b + 4.0*c - d + f*(3.0*(b - c) + d - a)));
    }

    // Set Costas loop bandwidth
    // Wider bandwidth: faster acquisition, more noise
    // Narrower bandwidth: better noise rejection, slower tracking
    void set_pll_bandwidth(double bw) {
        // Natural frequency ωn and damping ζ for 2nd order loop
        // bw ≈ ωn / (2π) for critically damped loop
        double wn = bw * TWO_PI;
        double zeta = 0.707;  // Critically damped
        pll_alpha_ = 2.0 * zeta * wn / SYMBOL_RATE;
        pll_beta_ = wn * wn / (SYMBOL_RATE * SYMBOL_RATE);
    }

private:
    double freq_offset_;
    double pll_alpha_;          // set by set_pll_bandwidth(); demodulate() uses fixed gains
    double pll_beta_;

    // Fractional-timing front-end state / parameters
    static constexpr int MF_M = 12;     // matched-filter sub-sample FLOOR (adaptive: max(12, round(sps)))
    int    mf_taps_   = 0;              // 0 = adaptive max(MF_M, round(sps)); >0 = force this M
    double sps_nom_   = (double)SAMPLES_PER_SYMBOL;  // nominal samples/symbol (40 default)
    double el_offset_ = 0.5;               // early-late spacing, samples
    double ted_slope_ = 0.018;             // measured normalized TED gain (err / sample)
    double alpha_t_   = 0.128;             // PI proportional gain; see default_timing_gains()
    double beta_t_    = 1.024e-4;          // PI integral gain
    bool   timing_gains_set_ = false;      // true once a caller has chosen gains explicitly

    // Cached corr_at LO constants (loop-invariant in sps_nom_ and freq_offset_).
    // Refreshed by recompute_corr_consts() from the constructor and the
    // set_nominal_sps / set_freq_offset setters -- hoisted out of the per-call
    // (and per-symbol x3-gate) hot path. cc_w1_/cc_w2_ remove 4 trig per call.
    double               cc_inc1_ = 0.0, cc_inc2_ = 0.0, cc_step_ = 1.0;
    int                  cc_M_    = MF_M;
    std::complex<double> cc_w1_{1.0, 0.0}, cc_w2_{1.0, 0.0};
    std::vector<std::complex<float>> cc_wpow1_, cc_wpow2_;   // w^0..w^(M-1), cached

    void recompute_corr_consts() {
        const double Fs = sps_nom_ * SYMBOL_RATE;
        cc_inc1_ = TWO_PI * (-FREQ_DEV + freq_offset_) / Fs;
        cc_inc2_ = TWO_PI * (+FREQ_DEV + freq_offset_) / Fs;
        cc_M_    = (mf_taps_ > 0) ? mf_taps_
                                  : std::max(MF_M, (int)std::lround(sps_nom_));   // >=1 sub-sample/sample
        cc_step_ = sps_nom_ / (double)cc_M_;
        cc_w1_   = std::complex<double>(std::cos(cc_inc1_*cc_step_), std::sin(cc_inc1_*cc_step_));
        cc_w2_   = std::complex<double>(std::cos(cc_inc2_*cc_step_), std::sin(cc_inc2_*cc_step_));
        // Per-step phasor power tables w^0..w^(M-1), cached (constant per run).
        // Factoring the per-call phasor out of corr_at and indexing this table
        // removes the loop-carried `lo *= w` dependency, so the MAC can vectorize.
        cc_wpow1_.resize(cc_M_);  cc_wpow2_.resize(cc_M_);
        std::complex<double> p1(1.0, 0.0), p2(1.0, 0.0);
        for (int j = 0; j < cc_M_; ++j) {
            cc_wpow1_[j] = std::complex<float>((float)p1.real(), (float)p1.imag());
            cc_wpow2_[j] = std::complex<float>((float)p2.real(), (float)p2.imag());
            p1 *= cc_w1_;  p2 *= cc_w2_;
        }
    }

    // Streaming (demodulate_stream) state, carried across chunk boundaries.
    bool   tracking_   = true;             // false = loops held (no signal); see set_tracking()
    bool   strm_init_  = false;            // lazy init of strm_pos_ to EL+1
    long   strm_symctr_ = 0;               // streaming symbol counter (TED decimation phase)
    int    ted_decim_  = 1;                // TED update every Nth symbol (1 = every symbol)
    double strm_abs_base_ = 0.0;           // cumulative consumed samples (absolute LO phase ref)
    double strm_pos_   = 0.0;              // fractional timing position within the block
    double strm_tfreq_ = 0.0;              // timing-loop integral (NCO frequency)
    double cb_theta_   = 0.0;              // Costas phase accumulator
    double cb_theta2_  = 0.0;              // Costas phase accumulator, tone2
    double cb_cfreq2_  = 0.0;              // Costas frequency integral, tone2
    double cb_cfreq_   = 0.0;              // Costas frequency integral
    bool   cb_have_    = false;            // a prior symbol's X/Yv is held (for 2T pairing)
    bool   cb_have2_   = false;            // a prior enc is held (for soft-differential)
    long   cb_idx_     = 0;                // global symbol index, for (-1)^i parity continuity
    double cb_Xp_      = 0.0;              // held X[k-1]  (Im of de-rotated tone-1 corr)
    double cb_Yvp_     = 0.0;              // held Yv[k-1] (Im of de-rotated tone-2 corr)
    double cb_e0p_     = 0.0;              // held enc[k-1] for parity 0
    double cb_e1p_     = 0.0;              // held enc[k-1] for parity 1
};

//------------------------------------------------------------------------------
// De Buda acquisition: is an MSK signal there, where is its carrier, and where
// do its symbols start?
//------------------------------------------------------------------------------
// Squaring an MSK signal removes the data and leaves two steady spectral lines,
// at twice the carrier offset plus and minus half the symbol rate (de Buda,
// 1972). The two lines carry everything acquisition needs:
//
//   * both present            -> an MSK signal at our symbol rate is on the air
//   * where the pair sits     -> twice the carrier offset
//   * their phase difference  -> the symbol clock (zero at a symbol boundary)
//
// Noise has no lines. An unmodulated carrier squares to ONE line, never the
// pair, so it is not mistaken for a signal. This is the same estimator the
// batch receiver has always used for its coarse carrier (estimate_offset); the
// streaming receiver had no coarse carrier estimate and no signal detector at
// all, and this supplies both.
//
// How it is computed. The squared signal is mixed down by -Rs/2 and by +Rs/2
// (Rs = symbol rate), putting the upper line and the lower line at the SAME
// frequency, 2*foff, in two separate branches. Each branch is summed in blocks
// of D samples (a crude low-pass and decimator) and N of those blocks make one
// window, which gets a Hann taper and an N-point FFT. A signal is declared
// when the same bin stands clear of the noise floor in BOTH branches. One
// window is N*D samples: 32768 samples (15.1 ms, 819 symbols) at the native
// 40 samples per symbol. The cost is one complex square and two complex
// multiplies per sample plus two small FFTs per window, far less than a
// full-rate FFT.
//
// It is used only while the receiver has no frame lock. Once frames are
// flowing, the Costas and timing loops own the carrier and the clock.
//------------------------------------------------------------------------------
class DeBudaAcquisition {
public:
    struct Result {
        bool   detected     = false;
        double carrier_hz   = 0.0;   // carrier offset of the signal, Hz
        double boundary     = 0.0;   // a symbol starts at absolute samples == boundary (mod sps)
        double strength_db  = 0.0;   // weaker of the two lines, dB over the noise floor
    };

    DeBudaAcquisition() { configure((double)SAMPLES_PER_SYMBOL); }

    // Set the samples per symbol (40 native, about 11.53 on a 625 ksps channel).
    void configure(double sps) {
        sps_   = sps;
        decim_ = std::max<size_t>(1, (size_t)(sps * 0.8));   // keep ~1.25 Rs after decimation
        hann_.resize(N);
        for (size_t i = 0; i < N; ++i)
            hann_[i] = 0.5 - 0.5 * std::cos(TWO_PI * (double)i / (double)N);
        up_.assign(N, {0.0, 0.0});
        dn_.assign(N, {0.0, 0.0});
        double sn, cs;
        opv_sincos(PI / sps_, &sn, &cs);
        step_ = {cs, -sn};                             // mixer advance per sample
        restart();
    }

    size_t window_samples() const { return N * decim_; }
    void   set_max_offset(double hz) { max_offset_hz_ = hz; }
    void   set_threshold(double ratio) { threshold_ = ratio; }

    // Throw away the window in progress and start a new one at the next sample.
    void restart() { fill_ = 0; sub_ = 0; acc_up_ = acc_dn_ = {0.0, 0.0}; }

    // Feed one sample; abs_index is its position in the receiver's sample count
    // (the mixers are referenced to it, so the symbol boundary comes out in the
    // same count). Returns true when this sample completed a window, with the
    // verdict in `out`.
    bool push(const sample_t& s, double abs_index, Result& out) {
        if (sub_ == 0) {
            // Seed the half-symbol-rate mixer once per block of D samples and
            // step it with a complex multiply in between.
            double sn, cs;
            opv_sincos(PI * abs_index / sps_, &sn, &cs);
            mix_ = {cs, -sn};                          // e^{-j*pi*n/sps}
        }
        const std::complex<double> sq = s * s;
        acc_up_ += sq * mix_;                          // upper line -> 2*foff
        acc_dn_ += sq * std::conj(mix_);               // lower line -> 2*foff
        mix_ *= step_;
        if (++sub_ < decim_) return false;
        sub_ = 0;
        up_[fill_] = acc_up_ * hann_[fill_];
        dn_[fill_] = acc_dn_ * hann_[fill_];
        acc_up_ = acc_dn_ = {0.0, 0.0};
        if (++fill_ < N) return false;
        fill_ = 0;
        out = evaluate();
        return true;
    }

private:
    Result evaluate() {
        CoherentMSKDemodulator::fft_inplace(up_);
        CoherentMSKDemodulator::fft_inplace(dn_);

        // Noise floor: median bin power across both branches.
        std::vector<double> power(2 * N);
        for (size_t k = 0; k < N; ++k) {
            power[k]     = std::norm(up_[k]);
            power[N + k] = std::norm(dn_[k]);
        }
        std::vector<double> sorted(power);
        std::nth_element(sorted.begin(), sorted.begin() + N, sorted.end());
        const double floor = sorted[N] + 1e-30;

        // Search bins within +/- max offset. A bin is 2*foff, so the span is
        // twice the carrier range. Score a bin by the WEAKER of its two lines:
        // a signal has both, a lone carrier or a noise spike has one.
        const double bin_hz = sps_ * SYMBOL_RATE / (double)(N * decim_);
        const long   span   = (long)std::ceil(2.0 * max_offset_hz_ / bin_hz);
        long best_k = 0;
        double best = -1.0;
        for (long k = -span; k <= span; ++k) {
            const size_t i = (size_t)((k + (long)N) % (long)N);
            const double weaker = std::min(power[i], power[N + i]);
            if (weaker > best) { best = weaker; best_k = k; }
        }

        Result r;
        r.strength_db = 10.0 * std::log10(best / floor + 1e-30);
        r.detected    = (best >= threshold_ * floor);
        if (!r.detected) return r;

        // Refine the line position between bins from the two neighbours
        // (parabola through the summed log powers of both branches).
        auto pair_db = [&](long k) {
            const size_t i = (size_t)((k + (long)N) % (long)N);
            return std::log(power[i] + power[N + i] + 1e-30);
        };
        const double a = pair_db(best_k - 1), b = pair_db(best_k), c = pair_db(best_k + 1);
        const double denom = a - 2.0 * b + c;
        const double frac  = (denom < 0.0) ? std::clamp(0.5 * (a - c) / denom, -0.5, 0.5) : 0.0;
        r.carrier_hz = 0.5 * ((double)best_k + frac) * bin_hz;

        // Symbol clock: the phase of (upper line x conj lower line) is
        // -2*pi*n0/sps, where n0 is the absolute sample at a symbol boundary.
        const size_t i = (size_t)((best_k + (long)N) % (long)N);
        const double phi = std::arg(up_[i] * std::conj(dn_[i]));
        double n0 = -phi * sps_ / TWO_PI;
        n0 = std::fmod(n0, sps_);
        if (n0 < 0.0) n0 += sps_;
        r.boundary = n0;
        return r;
    }

    static constexpr size_t N = 1024;      // decimated samples (and FFT bins) per window

    double sps_   = (double)SAMPLES_PER_SYMBOL;
    size_t decim_ = 32;
    double max_offset_hz_ = 5000.0;        // same span the batch estimator searches
    // Both lines must be this many times the median noise bin (16 = 12.0 dB).
    // Measured 21 December 2026 with tests/debuda_probe.cpp: in 120 s of noise
    // (7900 windows) the strongest reading was 11.4 dB; on data frames every
    // window was detected down to 9 dB under the noise per sample, 155 of 161
    // at 10 dB under, and 102 of 161 at 11 dB under. The preamble reads about
    // 15 dB stronger than data, because all of its power is in the lines.
    double threshold_ = 16.0;

    std::vector<double> hann_;
    std::vector<std::complex<double>> up_, dn_;
    std::complex<double> acc_up_{0.0, 0.0}, acc_dn_{0.0, 0.0};
    std::complex<double> mix_{1.0, 0.0}, step_{1.0, 0.0};
    size_t fill_ = 0, sub_ = 0;
};

//------------------------------------------------------------------------------
// Sync State Machine with Circular Buffer (like HDL)
//------------------------------------------------------------------------------
// Key insight from HDL: Use a FIXED-SIZE circular buffer with wrap-around.
// This eliminates index shifting and buffer trimming issues.
//
// Architecture:
// 1. Large circular buffer holds ~2 frames of soft symbols
// 2. Write pointer advances and wraps around
// 3. When sync found, we record payload position RELATIVE to write pointer
// 4. Frame extraction uses circular indexing into the buffer
// 5. Multiple frames can be "in flight" without index corruption
//------------------------------------------------------------------------------
class SyncTracker {
public:
    static constexpr size_t CIRC_BUF_SIZE = FRAME_SYMBOLS * 3;  // 3 frames worth
    
    SyncTracker() : state_(SyncState::HUNTING),
                    symbol_locked_(false),
                    corr_buf_idx_(0), circ_write_idx_(0), total_symbols_(0),
                    symbols_since_sync_(0), consecutive_misses_(0),
                    total_frames_(0) {
        // Precompute sync word correlation pattern
        // For each bit: '1' expects negative soft (F1), '0' expects positive (F2)
        for (int i = 0; i < (int)SYNC_BITS; ++i) {
            int bit = (SYNC_WORD >> (SYNC_BITS - 1 - i)) & 1;
            sync_pattern_[i] = (bit == 1) ? -1.0 : +1.0;
        }
        // Initialize buffers
        soft_corr_buf_.fill(0.0);
        circ_buf_.fill(0.0);
        
        // Clear pending frame
        pending_frame_.reserve(ENCODED_BITS);
    }
    
    struct Result {
        bool frame_ready;
        double sync_quality;  // Normalized correlation value (-1 to +1)
        std::vector<double> payload;  // The actual payload data (copied out)
    };
    
    // Symbol lock gate: call from main loop with SymbolLockDetector output
    // announce=false is for a receiver that runs several trackers side by side
    // (the coherent one runs four) and reports the event once itself.
    void set_symbol_lock(bool locked, bool announce = true) {
        if (!symbol_locked_ && locked) {
            if (announce) fprintf(stderr, "[sync] Symbol lock acquired — enabling frame sync search\n");
        } else if (symbol_locked_ && !locked) {
            if (announce) fprintf(stderr, "[sync] Symbol lock lost — disabling frame sync search\n");
            // If we lose symbol lock, drop back to HUNTING
            if (state_ != SyncState::HUNTING) {
                if (announce) fprintf(stderr, "[sync] Forcing HUNTING (symbol lock lost)\n");
                state_ = SyncState::HUNTING;
                collecting_payload_ = false;
            }
            prev_norm_corr_ = 0.0;   // clear peak history on lock loss
            prev_raw_corr_  = 0.0;
        }
        symbol_locked_ = locked;
    }
    
    Result process(double soft_val, size_t sym_idx) {
        Result res = {false, 0.0, {}};
        
        // Update circular buffer for soft correlation (sync detection)
        soft_corr_buf_[corr_buf_idx_] = soft_val;
        corr_buf_idx_ = (corr_buf_idx_ + 1) % SYNC_BITS;
        
        // Update main circular buffer (for payload extraction)
        circ_buf_[circ_write_idx_] = soft_val;
        circ_write_idx_ = (circ_write_idx_ + 1) % CIRC_BUF_SIZE;
        total_symbols_++;
        
        // If collecting payload, add to pending frame
        if (collecting_payload_) {
            pending_frame_.push_back(soft_val);
        }
        
        symbols_since_sync_++;
        
        switch (state_) {
        case SyncState::HUNTING: {
            // ── Symbol lock gate ──────────────────────────────────────
            // Don't search for frame sync until the timing loop has
            // converged.  This prevents false locks on noise that would
            // waste preamble frames while the flywheel runs down.
            if (!symbol_locked_) break;
            
            // Need at least 24 symbols before checking for sync
            if (total_symbols_ < SYNC_BITS) break;
            
            double raw_corr;
            double norm_corr = soft_correlate(&raw_corr);

            // VHDL frame_sync_detector_soft HUNTING peak detection:
            //   corr_prev >= HUNTING_THRESHOLD  AND  corr_v <= corr_prev
            // i.e. the PREVIOUS symbol was an above-threshold correlation peak
            // (sync word aligned there) and the correlation is now falling/flat.
            //
            // Level detection (corr_v >= threshold) is WRONG and diverges from
            // the VHDL state machine: at the fractional channel rate (11.53 sps)
            // the correlation skirt crosses threshold one or more symbols early,
            // firing on the rising edge. That produces false locks (garbage
            // leading frames) and a one-symbol P(0) misalignment. At the native
            // integer rate the peak is so sharp that level==peak, which is why
            // the bug was invisible there.
            //
            // On the falling edge the peak was the PREVIOUS symbol (= SYNC[23]
            // alignment), so the CURRENT symbol is P(0). The VHDL captures P(0)
            // on this transition clock (byte_v := "0000000" & rx_bit_r); we do
            // the same and seed symbols_since_sync_ = 1 so the timed resync lands
            // on SYNC[23] at count FRAME_SYMBOLS -- byte-for-byte identical
            // framing to the steady-state LOCKED resync path.
            bool prev_above = (prev_raw_corr_  >= RAW_SYNC_HUNTING_THRESHOLD &&
                               prev_norm_corr_ >= SOFT_SYNC_HUNTING_THRESHOLD);
            bool falling    = (raw_corr <= prev_raw_corr_);   // VHDL: corr_v <= corr_prev

            if (prev_above && falling) {
                state_ = SyncState::LOCKED;
                sync_quality_ = prev_norm_corr_;   // quality of the PEAK (prev symbol)
                consecutive_misses_ = 0;

                // Capture P(0) now (current symbol), matching the VHDL which loads
                // P(0) into byte_v on the HUNTING transition clock. NOTE the
                // top-of-process() push did NOT run for this symbol (collecting
                // was false while HUNTING), so we push P(0) explicitly here.
                collecting_payload_ = true;
                pending_frame_.clear();
                pending_frame_.push_back(soft_val);
                symbols_since_sync_ = 1;            // P(0) collected -> count = 1

                if (kSyncTrace)
                    fprintf(stderr, "[%zu] HUNTING->LOCKED peak (prev_corr=%.3f, prev_raw=%.0f)\n",
                            sym_idx, prev_norm_corr_, prev_raw_corr_);
            }

            // Track previous correlation for next-symbol peak detection.
            prev_norm_corr_ = norm_corr;
            prev_raw_corr_  = raw_corr;
            break;
        }

        case SyncState::LOCKED: {
            // Check for sync at expected position
            if (symbols_since_sync_ == FRAME_SYMBOLS) {
                double raw_corr;
                double corr = soft_correlate(&raw_corr);
                
                if (corr >= SOFT_SYNC_LOCKED_THRESHOLD) {
                    // Good sync - start collecting next payload
                    consecutive_misses_ = 0;
                    sync_quality_ = corr;
                    collecting_payload_ = true;
                    pending_frame_.clear();
                    
                    if (kSyncTrace)
                        fprintf(stderr, "[%zu] LOCKED: sync OK (corr=%.3f)\n", sym_idx, corr);
                } else {
                    // Missed sync
                    consecutive_misses_++;
                    if (kSyncTrace)
                        fprintf(stderr, "[%zu] LOCKED: sync MISS #%d (corr=%.3f)\n", 
                                sym_idx, consecutive_misses_, corr);
                    
                    if (consecutive_misses_ >= SYNC_MISS_LIMIT) {
                        state_ = SyncState::HUNTING;
                        collecting_payload_ = false;
                        prev_norm_corr_ = 0.0;   // clear peak history: no stale re-trigger
                        prev_raw_corr_  = 0.0;
                        if (kSyncTrace)
                            fprintf(stderr, "[%zu] LOCKED->HUNTING (lost lock)\n", sym_idx);
                        break;
                    }
                    
                    // Flywheel: collect payload anyway assuming sync was there
                    sync_quality_ = corr;
                    collecting_payload_ = true;
                    pending_frame_.clear();
                }
                
                // Reset counter for next frame
                symbols_since_sync_ = 0;
            }
            
            // Output frame when payload is complete
            if (collecting_payload_ && pending_frame_.size() >= ENCODED_BITS) {
                res.frame_ready = true;
                res.sync_quality = sync_quality_;
                res.payload = std::move(pending_frame_);
                total_frames_++;
                
                // Prepare for next frame (will start collecting after sync)
                pending_frame_.clear();
                pending_frame_.reserve(ENCODED_BITS);
                collecting_payload_ = false;
            }
            break;
        }
        }
        
        return res;
    }
    
    SyncState get_state() const { return state_; }
    int get_total_frames() const { return total_frames_; }

    // End-of-transmission reset (postamble seen). Drops to HUNTING and forgets
    // all per-acquisition state. Deliberately does NOT touch symbol_locked_:
    // that gate belongs to the caller. ChannelReceiver re-drives it every
    // symbol; SingleStreamDecodeReceiver and CoherentChannelReceiver set it
    // true once and never again, so clearing it here would deafen them.
    void force_reset() {
        state_ = SyncState::HUNTING;
        collecting_payload_ = false;
        pending_frame_.clear();
        consecutive_misses_ = 0;
        symbols_since_sync_ = 0;
        prev_norm_corr_ = 0.0;
        prev_raw_corr_  = 0.0;
    }

    // Resolve the 4-fold parity/polarity ambiguity using the sync word, returning
    // the single soft stream (polarity applied) that process()/FrameDecoder use.
    // Valid because parity and polarity are global constants for the stream. This
    // is where the protocol's sync knowledge lives -- NOT in the demodulator, so
    // the demod stays reusable under a different framing.
    static std::vector<double> resolve(const std::vector<double>& dec0,
                                       const std::vector<double>& dec1);

private:
    // Soft correlation: returns normalized correlation (-1 to +1)
    double soft_correlate(double* raw_corr = nullptr) {
        double sum = 0.0;
        double energy = 0.0;
        
        for (size_t i = 0; i < SYNC_BITS; ++i) {
            size_t buf_idx = (corr_buf_idx_ + i) % SYNC_BITS;
            double soft = soft_corr_buf_[buf_idx];
            sum += soft * sync_pattern_[i];
            energy += std::abs(soft);
        }
        
        if (raw_corr) *raw_corr = sum;
        if (energy < MIN_SYNC_ENERGY) return 0.0;
        return sum / energy;
    }
    
    SyncState state_;
    bool symbol_locked_;     // Gate: don't search for sync unless timing is locked
    
    // Circular buffer for sync correlation (last 24 symbols)
    std::array<double, SYNC_BITS> soft_corr_buf_;
    size_t corr_buf_idx_;
    
    // Main circular buffer for all symbols
    std::array<double, CIRC_BUF_SIZE> circ_buf_;
    size_t circ_write_idx_;
    size_t total_symbols_;
    
    // Precomputed sync pattern
    std::array<double, SYNC_BITS> sync_pattern_;
    
    // Frame collection state
    bool collecting_payload_ = false;
    std::vector<double> pending_frame_;  // Collects payload symbols directly
    
    // Per-event sync tracing. OFF by default: at 64 channels x 4 hypotheses x
    // 25 frames/s this would flood stderr and stall the pipeline. The compiler
    // drops the guarded fprintf branches entirely when false.
    static constexpr bool kSyncTrace = false;

    // Previous-symbol correlation, for VHDL-style peak detection in HUNTING
    // (lock on the falling edge after an above-threshold sample, not on the
    // rising level crossing). Reset to 0 whenever we (re)enter HUNTING.
    double prev_norm_corr_ = 0.0;
    double prev_raw_corr_  = 0.0;

    size_t symbols_since_sync_;
    double sync_quality_;
    int consecutive_misses_;
    int total_frames_;
    
    // Thresholds
    static constexpr double SOFT_SYNC_HUNTING_THRESHOLD = 0.85;
    static constexpr double SOFT_SYNC_LOCKED_THRESHOLD = 0.70;  // Was 0.40, raised to reject noise
    static constexpr double RAW_SYNC_HUNTING_THRESHOLD = 5000.0;
    static constexpr double MIN_SYNC_ENERGY = 100.0;
};

//------------------------------------------------------------------------------
// Deinterleave
//------------------------------------------------------------------------------
inline size_t deinterleave_addr(size_t idx) {
    size_t pos = (idx % 32) * 67 + (idx / 32);
    return (pos / 8) * 8 + (7 - pos % 8);
}

//------------------------------------------------------------------------------
// Viterbi Decoder
//------------------------------------------------------------------------------
class ViterbiDecoder {
public:
    ViterbiDecoder() {
        // The trellis is fixed by the generator polynomials, so the predecessors
        // and the expected-symbol parities for every state are constant for all
        // timesteps and all frames. Build them once here instead of recomputing
        // 4 parities x 64 states x 1072 steps inside the hot loop.
        for (int s = 0; s < NUM_STATES; ++s) {
            int p0 = s / 2, in = s % 2;
            int f0 = (in << 6) | p0, f1 = (in << 6) | (p0 + 32);
            int e1_0 = __builtin_parity(f0 & G1_MASK), e2_0 = __builtin_parity(f0 & G2_MASK);
            int e1_1 = __builtin_parity(f1 & G1_MASK), e2_1 = __builtin_parity(f1 & G2_MASK);
            pred0_[s] = static_cast<uint8_t>(p0);
            pred1_[s] = static_cast<uint8_t>(p0 + 32);
            pat0_[s]  = static_cast<uint8_t>((e1_0 << 1) | e2_0);  // 2-bit branch-metric index
            pat1_[s]  = static_cast<uint8_t>((e1_1 << 1) | e2_1);
        }
        decisions_.resize(FRAME_BITS);
    }

    int decode(const std::array<int, ENCODED_BITS>& soft_in,
               std::array<uint8_t, FRAME_BITS>& bits_out) {
        int buf0[NUM_STATES], buf1[NUM_STATES];
        int* cur = buf0;
        int* nxt = buf1;
        for (int s = 0; s < NUM_STATES; ++s) cur[s] = 0x7FFFFFFF;
        cur[0] = 0;   // zero-terminated decode assumes start state 0

        for (size_t t = 0; t < FRAME_BITS; ++t) {
            const int sg1 = soft_in[t * 2], sg2 = soft_in[t * 2 + 1];
            // Four possible branch metrics for this symbol pair, indexed by the
            // 2-bit expected-symbol pattern (e1<<1)|e2 -- same values the old
            // per-state conditional produced, just shared across all 64 states.
            const int bmtab[4] = {
                sg1 + sg2,                              // 00
                sg1 + (SOFT_MAX - sg2),                 // 01
                (SOFT_MAX - sg1) + sg2,                 // 10
                (SOFT_MAX - sg1) + (SOFT_MAX - sg2)     // 11
            };
            auto& dec = decisions_[t];

            for (int s = 0; s < NUM_STATES; ++s) {
                const int p0 = pred0_[s], p1 = pred1_[s];
                const int bm0 = bmtab[pat0_[s]], bm1 = bmtab[pat1_[s]];
                const int m0 = (cur[p0] < 0x7FFFFFF0) ? cur[p0] + bm0 : 0x7FFFFFFF;
                const int m1 = (cur[p1] < 0x7FFFFFF0) ? cur[p1] + bm1 : 0x7FFFFFFF;
                if (m0 <= m1) { nxt[s] = m0; dec[s] = 0; }
                else          { nxt[s] = m1; dec[s] = 1; }
            }
            std::swap(cur, nxt);   // O(1) pointer swap, not a 64-int copy
        }

        int best = 0;
        for (int s = 1; s < NUM_STATES; ++s)
            if (cur[s] < cur[best]) best = s;

        int s = best;
        for (int t = FRAME_BITS - 1; t >= 0; --t) {
            bits_out[t] = s % 2;
            s = (decisions_[t][s] == 0) ? s / 2 : s / 2 + 32;
        }

        return cur[best];
    }



    // Wrap-around Viterbi (WAVA) for a TAIL-BITING (ring) codeword.
    // The frame is circular, so its true neighbours are its own ends: prepend the
    // last W symbol-pairs and append the first W, decode the K+2W stream, and keep
    // the MIDDLE K bits -- every one then has real context on both sides (no seam,
    // no tail-floor). W must exceed traceback convergence (~5*(K_c-1) ≈ 30).
    static constexpr int WAVA_W   = 48;
    static constexpr int WRAP_BITS = FRAME_BITS + 2 * WAVA_W;   // 1168

    int decode_tailbiting(const std::array<int, ENCODED_BITS>& soft_in,
                          std::array<uint8_t, FRAME_BITS>& bits_out) {
        std::vector<std::array<uint8_t, NUM_STATES>> wdec(WRAP_BITS);
        int cur[NUM_STATES], nxt[NUM_STATES];
        for (int s = 0; s < NUM_STATES; ++s) cur[s] = 0;   // WAVA: start state unknown -> all states equal

        for (int t = 0; t < WRAP_BITS; ++t) {
            int src = t - WAVA_W;                     // wrapped index -> frame symbol-pair index
            if (src < 0)                    src += FRAME_BITS;   // head wrap (from the tail)
            else if (src >= (int)FRAME_BITS) src -= FRAME_BITS;  // tail wrap (from the head)
            const int sg1 = soft_in[src*2], sg2 = soft_in[src*2 + 1];
            const int bmtab[4] = { sg1 + sg2, sg1 + (SOFT_MAX - sg2),
                               (SOFT_MAX - sg1) + sg2, (SOFT_MAX - sg1) + (SOFT_MAX - sg2) };
            auto& dec = wdec[t];
            for (int s = 0; s < NUM_STATES; ++s) {
                const int p0 = pred0_[s], p1 = pred1_[s];
                const int bm0 = bmtab[pat0_[s]], bm1 = bmtab[pat1_[s]];
                const int m0 = (cur[p0] < 0x7FFFFFF0) ? cur[p0] + bm0 : 0x7FFFFFFF;
                const int m1 = (cur[p1] < 0x7FFFFFF0) ? cur[p1] + bm1 : 0x7FFFFFFF;
                if (m0 <= m1) { nxt[s] = m0; dec[s] = 0; }
                else          { nxt[s] = m1; dec[s] = 1; }
            }
            for (int s = 0; s < NUM_STATES; ++s) cur[s] = nxt[s];
        }
        int best = 0;
        for (int s = 1; s < NUM_STATES; ++s) if (cur[s] < cur[best]) best = s;

        std::vector<uint8_t> full(WRAP_BITS);
        int s = best;
        for (int t = WRAP_BITS - 1; t >= 0; --t) { full[t] = s % 2; s = (wdec[t][s] == 0) ? s/2 : s/2 + 32; }
        for (int i = 0; i < (int)FRAME_BITS; ++i) bits_out[i] = full[WAVA_W + i];   // keep the middle K
        return cur[best];
    }

private:
    std::array<uint8_t, NUM_STATES> pred0_, pred1_, pat0_, pat1_;
    std::vector<std::array<uint8_t, NUM_STATES>> decisions_;
};

//------------------------------------------------------------------------------
// Frame Decoder
//------------------------------------------------------------------------------
class FrameDecoder {
public:
    int decode(const double* soft, std::array<uint8_t, FRAME_BYTES>& out) {
        // Scale
        double scale = 0;
        for (size_t i = 0; i < ENCODED_BITS; ++i) scale += std::abs(soft[i]);
        scale /= ENCODED_BITS;
        if (scale < 1e-10) return -1;

        // Quantize to the 0..SOFT_MAX domain (NASA/CCSDS soft-Viterbi convention)
        std::array<int, ENCODED_BITS> qs;
        for (size_t i = 0; i < ENCODED_BITS; ++i) {
            double n = (-soft[i] / scale) * 3.5 + 3.5;
            qs[i] = std::clamp(int(n + 0.5), 0, SOFT_MAX);
        }
        return decode_from_qs(qs, out);
    }

    // Decode directly from pre-quantized 3-bit soft values (0..SOFT_MAX), in the
    // INTERLEAVED on-air order -- i.e. exactly what the fabric frame_sync_detector
    // emits on m_axis_soft_bit (SOFT_WIDTH=3, 2144 values/frame). Same metric
    // convention as the fabric viterbi (expected 0 -> sg, expected 1 -> 7-sg), so
    // no rescale and no sign flip: the fabric's bytes drop straight in.
    int decode_soft3(const uint8_t* sg, std::array<uint8_t, FRAME_BYTES>& out) {
        std::array<int, ENCODED_BITS> qs;
        for (size_t i = 0; i < ENCODED_BITS; ++i)
            qs[i] = std::clamp((int)sg[i], 0, SOFT_MAX);
        return decode_from_qs(qs, out);
    }

private:
    // Shared tail: deinterleave -> Viterbi -> pack -> derandomize.
    int decode_from_qs(const std::array<int, ENCODED_BITS>& qs,
                       std::array<uint8_t, FRAME_BYTES>& out) {
        // Deinterleave
        std::array<int, ENCODED_BITS> deint;
        for (size_t i = 0; i < ENCODED_BITS; ++i)
            deint[i] = qs[deinterleave_addr(i)];

        // Viterbi
        std::array<uint8_t, FRAME_BITS> bits;
        int metric = vit_.decode_tailbiting(deint, bits);

        // What the metric would be if every received bit were taken at face
        // value: the distance no decode can avoid, because a soft value that is
        // not at full scale costs something even when it is right. Summed over
        // the same wrapped span the decoder walks. See last_correction_cost().
        int unavoidable = 0;
        const int W = ViterbiDecoder::WAVA_W;
        for (int t = 0; t < ViterbiDecoder::WRAP_BITS; ++t) {
            int src = t - W;
            if (src < 0)                     src += (int)FRAME_BITS;
            else if (src >= (int)FRAME_BITS) src -= (int)FRAME_BITS;
            const int a = deint[src * 2], b = deint[src * 2 + 1];
            unavoidable += std::min(a, SOFT_MAX - a) + std::min(b, SOFT_MAX - b);
        }
        correction_cost_ = metric - unavoidable;

        // Pack
        std::array<uint8_t, FRAME_BYTES> packed;
        for (size_t i = 0; i < FRAME_BYTES; ++i) {
            uint8_t b = 0;
            for (int j = 0; j < 8; ++j)
                b |= bits[FRAME_BITS - 1 - i * 8 - j] << j;
            packed[i] = b;
        }

        // Derandomize
        uint8_t lfsr = 0xFF;
        for (size_t i = 0; i < FRAME_BYTES; ++i) {
            uint8_t r = 0;
            for (int b = 7; b >= 0; --b) {
                r |= ((lfsr >> 7) & 1) << b;
                lfsr = (lfsr << 1) | (((lfsr >> 7) ^ (lfsr >> 6) ^ (lfsr >> 4) ^ (lfsr >> 2)) & 1);
            }
            out[i] = packed[i] ^ r;
        }
        return metric;
    }

public:
    // Correction cost of the most recent decode: the Viterbi metric minus the
    // part of it that no decode could have avoided. It is how far the decoder
    // had to overrule the received bits to reach a valid codeword, each
    // overruled bit weighted by how confident it had looked. 0 means nothing
    // was overruled. Reported only; nothing in the receivers uses it yet.
    int last_correction_cost() const { return correction_cost_; }

private:
    ViterbiDecoder vit_;
    int correction_cost_ = 0;
};

inline std::vector<double> SyncTracker::resolve(const std::vector<double>& dec0,
                                                const std::vector<double>& dec1) {
    std::array<double, SYNC_BITS> pattern;
    for (size_t i = 0; i < SYNC_BITS; ++i) {
        const int bit = (SYNC_WORD >> (SYNC_BITS - 1 - i)) & 1;
        pattern[i] = (bit == 1) ? -1.0 : +1.0;
    }

    struct Hypothesis {
        const std::vector<double>* stream = nullptr;
        size_t sync_pos = 0;
        double polarity = 1.0;
        double correlation = -1.0;
        int metric = -1;
    };

    const std::vector<double>* streams[2] = {&dec0, &dec1};
    std::array<Hypothesis, 2> hypotheses;
    bool have_decodable_hypothesis = false;

    const auto find_peak = [&pattern](const std::vector<double>& stream,
                                      size_t last_sync) {
        Hypothesis hypothesis;
        hypothesis.stream = &stream;
        for (size_t pos = 0; pos <= last_sync; ++pos) {
            double sum = 0.0;
            double energy = 1e-9;
            for (size_t j = 0; j < SYNC_BITS; ++j) {
                const double value = stream[pos + j];
                sum += pattern[j] * value;
                energy += std::fabs(value);
            }
            const double correlation = sum / energy;
            if (std::fabs(correlation) > hypothesis.correlation) {
                hypothesis.sync_pos = pos;
                hypothesis.polarity = (correlation < 0.0) ? -1.0 : 1.0;
                hypothesis.correlation = std::fabs(correlation);
            }
        }
        return hypothesis;
    };

    for (int parity = 0; parity < 2; ++parity) {
        const std::vector<double>& stream = *streams[parity];

        // A candidate needs a complete encoded frame after its sync word. A
        // peak at the end of a capture cannot be verified and must not displace
        // an earlier, decodable peak.
        if (stream.size() < SYNC_BITS + ENCODED_BITS) continue;
        const size_t last_sync = stream.size() - SYNC_BITS - ENCODED_BITS;
        Hypothesis& hypothesis = hypotheses[parity];
        hypothesis = find_peak(stream, last_sync);

        std::array<double, ENCODED_BITS> payload;
        const size_t payload_pos = hypothesis.sync_pos + SYNC_BITS;
        for (size_t i = 0; i < ENCODED_BITS; ++i)
            payload[i] = hypothesis.polarity * stream[payload_pos + i];

        FrameDecoder decoder;
        std::array<uint8_t, FRAME_BYTES> decoded;
        hypothesis.metric = decoder.decode(payload.data(), decoded);
        have_decodable_hypothesis |= hypothesis.metric >= 0;
    }

    if (have_decodable_hypothesis) {
        const Hypothesis* best = nullptr;
        for (const Hypothesis& hypothesis : hypotheses) {
            if (hypothesis.metric < 0) continue;
            if (best == nullptr || hypothesis.metric < best->metric ||
                (hypothesis.metric == best->metric &&
                 hypothesis.correlation > best->correlation)) {
                best = &hypothesis;
            }
        }
        std::vector<double> out = *best->stream;
        if (best->polarity < 0.0)
            for (double& value : out) value = -value;
        return out;
    }

    // Preserve the correlation-only behavior for short captures and
    // zero-energy payloads where no complete frame can be decoded yet.
    double best_correlation = -1.0;
    int best_parity = 0;
    double best_polarity = 1.0;
    for (int parity = 0; parity < 2; ++parity) {
        const std::vector<double>& stream = *streams[parity];
        if (stream.size() < SYNC_BITS) continue;
        const Hypothesis hypothesis = find_peak(stream, stream.size() - SYNC_BITS);
        if (hypothesis.correlation > best_correlation) {
            best_correlation = hypothesis.correlation;
            best_parity = parity;
            best_polarity = hypothesis.polarity;
        }
    }

    std::vector<double> out = *streams[best_parity];
    if (best_polarity < 0.0)
        for (double& value : out) value = -value;
    return out;
}

//------------------------------------------------------------------------------
// PostambleRecognizer
//------------------------------------------------------------------------------
// The postamble is an ordinary encoded frame (randomized, FEC, interleaved), so
// its Barker-11 fill is only visible AFTER decoding. Frame alignment is already
// known at that point, so this is a fixed-position comparison of the decoded
// payload against the known fill, not a sliding correlator.
//
// The receiver DELIVERS the postamble like any other frame and then returns to
// searching. It is not swallowed the way the preamble is: the preamble is a
// training waveform with no header, the postamble is a frame that says "this
// station is done", and hosts and repeaters downstream need to see it.
//
// Payload bytes 12..132 hold 88 back-to-back copies of 11100010010 (968 bits);
// byte 133 is the 0x00 COBS delimiter and is not scored.
//------------------------------------------------------------------------------
class PostambleRecognizer {
public:
    static constexpr size_t HEADER_BYTES = 12;
    static constexpr size_t FILL_BYTES   = FRAME_BYTES - HEADER_BYTES - 1;  // 121
    static constexpr int    FILL_BITS    = int(FILL_BYTES) * 8;             // 968
    // Unrelated payloads mismatch in about half the bits (484 +/- 16); a dummy
    // frame mismatches in exactly 440. One quarter leaves a wide margin both ways.
    static constexpr int    MAX_BIT_ERRORS = FILL_BITS / 4;                 // 242

    // Number of payload bits that differ from the postamble fill (0..968).
    static int bit_errors(const std::array<uint8_t, FRAME_BYTES>& frame) {
        static constexpr uint8_t BARKER_11_FILL[11] = {
            0xE2, 0x5C, 0x4B, 0x89, 0x71, 0x2E, 0x25, 0xC4, 0xB8, 0x97, 0x12 };
        int errors = 0;
        for (size_t i = 0; i < FILL_BYTES; ++i)
            errors += __builtin_popcount(frame[HEADER_BYTES + i] ^ BARKER_11_FILL[i % 11]);
        return errors;
    }

    static bool is_a_postamble(const std::array<uint8_t, FRAME_BYTES>& frame) {
        return bit_errors(frame) <= MAX_BIT_ERRORS;
    }
};

//------------------------------------------------------------------------------
// ChannelReceiver - high-level per-channel orchestration (streaming)
//------------------------------------------------------------------------------
// Owns one channel's complete receive chain (demodulator + symbol-lock detector
// + sync tracker + frame decoder) and turns blocks of complex baseband into
// decoded frames.  This is the single-channel unit a multi-channel design holds
// many of: the Haifuraiya 'dogu' payload keeps one ChannelReceiver per
// channelizer output and schedules them, while the standalone opv-demod program
// drives exactly one in streaming mode.  Keeping the orchestration here (rather
// than only in opv-demod.cpp's main) means the standalone program's loopback /
// Doppler / coherent test suite exercises the very same code a host design reuses.
//
// This mirrors the non-coherent streaming path exactly: per-symbol symbol-lock
// gating drives both the sync tracker's lock input and the demodulator's tracking
// enable.  The 'gate' argument to process() reproduces the un-gated tail flush of
// the streaming loop (the final partial block of leftover samples).
//------------------------------------------------------------------------------
class ChannelReceiver {
public:
    struct Frame {
        std::array<uint8_t, FRAME_BYTES> bytes;  // decoded 134-byte frame
        int    metric       = -1;                // FEC metric (0 = perfect decode)
        double sync_quality = 0.0;               // sync correlation at capture
    };

    ChannelReceiver() = default;

    // --- "is an MSK signal there?" ---------------------------------------------
    // Symbol lock alone cannot tell a signal from a bare carrier: its test is
    // that early and late energy are equal, and a steady tone passes that
    // perfectly. So while the receiver is HUNTING, symbol lock is only believed
    // when DeBudaAcquisition also sees the two spectral lines of an MSK signal.
    // A carrier squares to one line and never opens this gate.
    //
    // What the gate holds back while it is closed: the sync-word search, and
    // the frequency and clock tracking. The second matters as much as the
    // first. On a carrier the frequency tracker measures an error of a quarter
    // of the symbol rate on every symbol and runs to its limit in about 3 ms,
    // which cost the first frames of transmissions that followed 100 ms of
    // lead-in carrier (measured over the air, 20 December 2026).
    //
    // When a signal is first seen, the frequency tracker is started on the
    // detector's carrier estimate instead of wherever it was left.
    //
    // Once a sync word has been found the gate steps aside: frame lock, the
    // flywheel through fades and the return to HUNTING are exactly as before.
    // No state was added to the sync state machine.
    //
    // set_acquisition(false) gives the receiver as it was before 1 January 2027,
    // for comparison (opv-demod -A).
    void set_acquisition(bool on)       { acquisition_ = on; }
    void set_acquisition_quiet(bool q)  { acq_quiet_ = q; }
    bool signal_present() const         { return signal_present_; }
    size_t acquisitions() const         { return acquisitions_; }
    double carrier_offset() const       { return signal_hz_; }

    // --- configuration passthrough (callers need not reach into the demod) ---
    void   set_freq_offset(double hz)      { demod_.set_freq_offset(hz); }
    double get_freq_offset() const         { return demod_.get_freq_offset(); }
    void   set_afc_bandwidth(double alpha) { demod_.set_afc_bandwidth(alpha); }
    double estimate_offset(const sample_t* s, size_t n) { return demod_.estimate_offset(s, n); }

    // --- status accessors ---
    double    get_timing_freq() const { return demod_.get_timing_freq(); }
    bool      symbol_locked()   const { return sym_lock_.is_locked(); }
    SyncState sync_state()      const { return tracker_.get_state(); }
    size_t    get_leftover()    const { return demod_.get_leftover(); }
    size_t    total_symbols()   const { return total_symbols_; }

    // Primary streaming entry point.  Invokes on_frame(const Frame&) the instant
    // each frame completes, inline within this block's processing — so a host
    // receives frames with minimal latency and no per-block buffering.  (It also
    // keeps frame emission interleaved with the receiver's own diagnostics in the
    // exact order the original streaming loop produced.)
    //
    // gate=true applies per-symbol symbol-lock gating (the normal streaming chunk
    // path); gate=false runs un-gated, reproducing the streaming loop's final tail
    // flush of leftover samples.
    template <class OnFrame>
    void process(const sample_t* samples, size_t n, OnFrame&& on_frame, bool gate = true) {
        if (!gate || !acquisition_) {
            demodulate_and_frame(samples, n, on_frame, gate);
            return;
        }

        // The demodulator is built with its tracking switched on, and the
        // switch only takes effect a block later. Without this, the very first
        // block after start-up is tracked whatever it holds. On a station
        // started while a carrier was on the air, that one block ran the
        // frequency tracker to its limit (seen on opv-c, 1 January 2027).
        if (!started_) {
            demod_.set_tracking_enabled(false);
            started_ = true;
        }

        // Look for an MSK signal in the samples of this block. The caller hands
        // back the last few samples of the previous block (get_leftover()), and
        // the detector must not see those twice.
        size_t signal_first_seen_at = n;      // sample in this block; n = not in this block
        const bool was_present = signal_present_;
        // Position of samples[0] in the count the detector uses.
        const double block_starts_at = (double)samples_seen_ - (double)std::min(repeated_samples_, n);
        for (size_t k = std::min(repeated_samples_, n); k < n; ++k) {
            DeBudaAcquisition::Result verdict;
            if (acq_.push(samples[k], (double)samples_seen_, verdict)) {
                note_verdict(verdict);
                if (!was_present && signal_present_ && signal_first_seen_at == n)
                    signal_first_seen_at = k + 1;
            }
            ++samples_seen_;
        }

        const bool hunting = (tracker_.get_state() == SyncState::HUNTING);
        if (signal_first_seen_at < n && hunting) {
            // A signal appeared part way through this block. Treat the samples
            // before that point as "no signal" and the rest as "signal", so the
            // tracking loops start at the moment it was seen and not up to a
            // whole block later (or earlier, on whatever came before it).
            signal_present_ = false;
            demodulate_and_frame(samples, signal_first_seen_at, on_frame, true);

            signal_present_ = true;
            if (std::abs(signal_hz_ - demod_.get_freq_offset()) > RESEED_HZ)
                demod_.set_freq_offset(signal_hz_);
            demod_.set_tracking_enabled(sym_lock_.is_locked());
            demod_.restart_timing();
            // The demodulator did not use the last few samples of the first
            // part; they go at the front of the second, as between blocks.
            const size_t back = std::min(demod_.get_leftover(), signal_first_seen_at);
            size_t start = signal_first_seen_at - back;

            // Start the second part ON a symbol boundary. The detector knows
            // where the boundaries are, from the phase between its two lines.
            //
            // Measured on the bench, 1 January 2027: left to start anywhere,
            // between one transmission in eighty (noise before it) and one in
            // thirteen (a strong carrier before it) lost its first frames, and
            // once all 27, with the sync word found each time and the payload
            // undecodable. Started on the boundary: none in 480.
            //
            // The explanation that fits (the timing itself was not measured):
            // the timing loop's error signal is zero at the right timing and
            // also half a symbol away, the preamble gives the loop nothing to
            // choose between them, and a loop that starts near the wrong zero
            // creeps away from it slowly.
            double slide = std::fmod(signal_boundary_ - (block_starts_at + (double)start),
                                     (double)SAMPLES_PER_SYMBOL);
            if (slide < 0.0) slide += (double)SAMPLES_PER_SYMBOL;
            const size_t whole_samples = (size_t)slide;
            if (start + whole_samples + 2 * SAMPLES_PER_SYMBOL < n) {
                start += whole_samples;
                demod_.set_timing_phase(slide - (double)whole_samples);
            }
            demodulate_and_frame(samples + start, n - start, on_frame, true);
        } else {
            demodulate_and_frame(samples, n, on_frame, true);
        }
        repeated_samples_ = demod_.get_leftover();
    }

private:
    // One detector window has finished.
    void note_verdict(const DeBudaAcquisition::Result& verdict) {
        if (verdict.detected) {
            windows_without_signal_ = 0;
            if (!signal_present_) {
                signal_present_ = true;
                signal_hz_ = verdict.carrier_hz;
                signal_boundary_ = verdict.boundary;
                ++acquisitions_;
                if (!acq_quiet_)
                    fprintf(stderr, "[acq] MSK signal found: carrier %+.0f Hz, lines %.0f dB over noise\n",
                            verdict.carrier_hz, verdict.strength_db);
            }
        } else if (signal_present_ && ++windows_without_signal_ >= WINDOWS_TO_GIVE_UP) {
            signal_present_ = false;
            if (!acq_quiet_) fprintf(stderr, "[acq] signal gone\n");
        }
    }

    // Demodulate a run of samples and pass the symbols to the frame logic.
    template <class OnFrame>
    void demodulate_and_frame(const sample_t* samples, size_t n, OnFrame&& on_frame, bool gate) {
        std::vector<double> soft, ted_vals;
        demod_.demodulate(samples, n, soft, &ted_vals);

        for (size_t i = 0; i < soft.size(); ++i) {
            if (gate) {
                double ted = (i < ted_vals.size()) ? ted_vals[i] : 0.0;
                // Symbol lock is never taken without an MSK signal. One already
                // held is kept through a fade while frames are flowing (the
                // flywheel needs it), and given up if the receiver is back to
                // HUNTING with no signal in sight.
                const bool signal = !acquisition_ || signal_present_;
                bool sym_locked = sym_lock_.update(ted, signal);
                if (sym_locked && !signal && tracker_.get_state() == SyncState::HUNTING) {
                    sym_lock_.drop("no MSK signal");
                    demod_.restart_timing();
                    sym_locked = false;
                }
                tracker_.set_symbol_lock(sym_locked);
                demod_.set_tracking_enabled(sym_locked);
            }

            auto res = tracker_.process(soft[i], total_symbols_ + i);
            if (res.frame_ready && !res.payload.empty()) {
                Frame f;
                int metric = fdec_.decode(res.payload.data(), f.bytes);
                if (metric >= 0) {
                    f.metric       = metric;
                    f.sync_quality = res.sync_quality;
                    // Every decoded frame is delivered, the postamble included:
                    // it is a real frame with a header, and whatever sits above
                    // the modem needs it to know the transmission is over.
                    on_frame(static_cast<const Frame&>(f));
                    if (PostambleRecognizer::is_a_postamble(f.bytes)) {
                        // The transmitter is committed to stopping, so the next
                        // frame boundary means nothing. Go back to searching
                        // now instead of flywheeling through noise.
                        sym_lock_.reset();
                        tracker_.force_reset();
                        tracker_.set_symbol_lock(false);
                        demod_.set_tracking_enabled(false);
                        // What follows a postamble is the transmitter's carrier
                        // until it keys down, not a signal. Start the detector's
                        // window afresh so the end of the postamble cannot carry
                        // a "signal" verdict over onto that carrier.
                        signal_present_ = false;
                        windows_without_signal_ = 0;
                        acq_.restart();
                        demod_.restart_timing();
                    }
                }
            }
        }
        total_symbols_ += soft.size();
    }

public:

    // Convenience: collect this block's completed frames into a vector instead of
    // supplying a callback.  Frames are returned after the whole block is
    // processed (fine for offline/file use; for live hosts prefer the callback
    // form above so frames are delivered the moment they complete).
    std::vector<Frame> process(const sample_t* samples, size_t n, bool gate = true) {
        std::vector<Frame> frames;
        process(samples, n, [&frames](const Frame& f){ frames.push_back(f); }, gate);
        return frames;
    }

private:
    // Two detector windows (30 ms) with no lines: the signal has gone.
    static constexpr int    WINDOWS_TO_GIVE_UP = 2;
    // Restart the frequency tracker on the detector's estimate only if it is
    // further than this from where the tracker already is.
    static constexpr double RESEED_HZ = 60.0;

    MSKDemodulatorAFC  demod_;
    SyncTracker        tracker_;
    FrameDecoder       fdec_;
    SymbolLockDetector sym_lock_;
    size_t             total_symbols_ = 0;

    DeBudaAcquisition  acq_;
    bool               acquisition_ = true;
    bool               acq_quiet_ = false;
    bool               signal_present_ = false;
    int                windows_without_signal_ = 0;
    double             signal_hz_ = 0.0;
    double             signal_boundary_ = 0.0;  // a symbol starts at samples == this (mod 40)
    size_t             acquisitions_ = 0;
    size_t             samples_seen_ = 0;       // new samples fed so far
    size_t             repeated_samples_ = 0;   // samples at the front of the next block seen before
    bool               started_ = false;        // first block has been seen
};

//------------------------------------------------------------------------------
// CoherentChannelReceiver  --  live (streaming) coherent sibling of
// ChannelReceiver. The proven non-coherent ChannelReceiver above is UNTOUCHED;
// coherent does not become the default until it is proven over the air.
//
// Four layers, mirroring the HDL's modular split:
//   (0) acquire   : DeBudaAcquisition watches the raw samples for the two
//                   spectral lines an MSK signal leaves when squared. Until it
//                   sees them the receiver is SEARCHING: loops held, no sync
//                   search. When it does, the demodulator is started on the
//                   signal's carrier offset and symbol timing. This is the
//                   coherent receiver's "symbol lock": the sync word is not
//                   looked for until it is true.
//   (1) waveform  : CoherentMSKDemodulator streaming front-end (fractional
//                   timing + Costas + 2T/differential), carried statefully
//                   across chunks. Emits BOTH parity interpretations (dec0,dec1)
//                   with no sync-word or polarity decision -- protocol-agnostic.
//   (2) framing   : FOUR unmodified SyncTrackers fed dec0, -dec0, dec1, -dec1.
//                   Only the correct parity+polarity hypothesis correlates the
//                   sync word and locks. Per-ACQUISITION 4-fold resolution
//                   falls out for free: every burst, the matching tracker
//                   locks; at the end all drop to HUNTING and the next burst
//                   re-resolves (just as the radio did via sync).
//   (3) fec       : FrameDecoder on whichever hypothesis produced a frame.
//
// Receiver states:
//   SEARCHING  no signal. Loops held at zero, trackers gated off.
//   ACQUIRED   signal seen, no frame yet. Loops running, trackers hunting.
//              Two windows in a row without the lines -> SEARCHING.
//   TRACKING   a hypothesis is committed and frames are flowing. Acquisition
//              verdicts are ignored. A postamble -> SEARCHING at once. Three
//              missed sync words -> ACQUIRED (and from there to SEARCHING if
//              the signal really has gone).
//
// What layer (0) fixed (measured 21 December 2026, tests/coherent_noise_test.sh):
// before it, this receiver worked only when a burst began at the first sample
// or followed digital silence. With receiver noise in front, which is every
// burst on the air, the loops had drifted and the four trackers were usually
// already flywheeling on false sync hits when the real sync word arrived. And
// with no coarse carrier estimate it lost the start of any burst more than a
// few hundred hertz off frequency, and all of one 1.9 kHz off.
//
// Symbol continuity across chunk boundaries is mandatory for coherent (a dropped
// symbol flips the (-1)^n parity), so this receiver buffers the leftover sample
// tail and prepends it to the next block -- unlike the AFC path which tolerates
// boundary slips.
//------------------------------------------------------------------------------
class CoherentChannelReceiver {
public:
    struct Frame {
        std::array<uint8_t, FRAME_BYTES> bytes;
        int    metric       = -1;
        double sync_quality = 0.0;
        int    hypothesis   = -1;   // 0..3 = {dec0+, dec0-, dec1+, dec1-}
    };

    CoherentChannelReceiver() {
        demod_.reset_stream();
        set_acquisition(true);
    }

    // --- configuration passthrough ---
    void   set_nominal_sps(double sps)      { demod_.set_nominal_sps(sps); acq_.configure(sps); }
    double get_nominal_sps() const          { return demod_.get_nominal_sps(); }
    void   set_freq_offset(double hz)       { demod_.set_freq_offset(hz); }
    double get_freq_offset() const          { return demod_.get_freq_offset(); }
    void   set_timing_bandwidth(double BnT, double zeta = 0.707) { demod_.set_timing_bandwidth(BnT, zeta); }
    void   set_timing_gains(double a, double b) { demod_.set_timing_gains(a, b); }
    void   set_ted_decim(int d)             { demod_.set_ted_decim(d); }
    void   set_mf_taps(int m)               { demod_.set_mf_taps(m); }
    int    get_mf_taps() const              { return demod_.get_mf_taps(); }

    // Acquisition (layer 0) is ON by default. Turning it off gives the receiver
    // as it was before 21 December 2026: loops always running, all four
    // trackers always searching, no carrier estimate. It is kept for A/B
    // comparison on recordings, not as a way to run a station.
    void set_acquisition(bool on) {
        acq_enabled_ = on;
        acq_.restart();
        signal_ = !on;
        misses_ = 0;
        settle_ = 0;
        for (auto& t : trk_) t.set_symbol_lock(!on, /*announce=*/false);
        demod_.set_tracking(!on);
    }
    void set_acquisition_max_offset(double hz) { acq_.set_max_offset(hz); }
    void set_acquisition_settle(int symbols)   { settle_symbols_ = symbols; }
    void set_acquisition_quiet(bool q)         { acq_quiet_ = q; }

    // --- status accessors ---
    SyncState sync_state()    const { return trk_[committed_ >= 0 ? committed_ : 0].get_state(); }
    int       locked_hyp()    const { return committed_; }
    size_t    total_symbols() const { return total_symbols_; }
    bool      signal_present() const { return signal_; }
    double    carrier_offset() const { return -demod_.get_freq_offset(); }   // Hz, last acquisition
    int       acquisitions()  const { return acquisitions_; }

    // Streaming entry point. Buffers the leftover sample tail internally so the
    // symbol stream is continuous across calls; emits each frame the instant it
    // completes. gate is accepted for interface symmetry with ChannelReceiver.
    //
    // The block is cut at acquisition-window boundaries so that a verdict takes
    // effect on the same sample whatever block size the caller uses.
    template <class OnFrame>
    void process(const sample_t* samples, size_t n, OnFrame&& on_frame, bool /*gate*/ = true) {
        if (!acq_enabled_) {
            demod_block(samples, n, on_frame);
            samples_in_ += n;
            return;
        }
        size_t start = 0;
        for (size_t i = 0; i < n; ++i) {
            DeBudaAcquisition::Result verdict;
            if (!acq_.push(samples[i], (double)(samples_in_ + i), verdict)) continue;
            demod_block(samples + start, i + 1 - start, on_frame);   // up to the window's last sample
            start = i + 1;
            on_window(verdict);
        }
        if (start < n) demod_block(samples + start, n - start, on_frame);
        samples_in_ += n;
    }

    double frontend_secs() const { return t_frontend_; }   // demodulate_stream (corr_at + Costas + 2T)
    double framing_secs()  const { return t_framing_;  }    // 4 trackers + FEC decode
    void   set_soft_dump(std::FILE* f, double scale = 2000.0) { soft_dump_ = f; soft_dump_scale_ = scale; }

    std::vector<Frame> process(const sample_t* samples, size_t n, bool gate = true) {
        std::vector<Frame> frames;
        process(samples, n, [&frames](const Frame& f){ frames.push_back(f); }, gate);
        return frames;
    }

private:
    // One acquisition window has ended; act on its verdict.
    void on_window(const DeBudaAcquisition::Result& v) {
        if (committed_ >= 0) { misses_ = 0; return; }   // TRACKING: the loops own it

        if (v.detected) {
            misses_ = 0;
            // A tracker that is LOCKED is collecting a frame. Moving the symbol
            // clock under it would break that frame, so leave it alone.
            for (const auto& t : trk_)
                if (t.get_state() == SyncState::LOCKED) return;
            // Already on this signal? Then do not disturb the loops: restarting
            // them costs a few hundred symbols of carrier settling, and the
            // preamble is only 2168 symbols long.
            if (signal_ &&
                std::fabs(v.carrier_hz - carrier_offset()) <= ACQ_REJAM_HZ &&
                std::fabs(demod_.timing_offset_from(v.boundary)) <= get_nominal_sps() * ACQ_REJAM_SYMBOLS)
                return;
            demod_.acquire(v.carrier_hz, v.boundary);
            acquisitions_++;
            signal_ = true;
            // Give the Costas loops time to settle before looking for the sync
            // word, and let the trackers' 24-symbol windows fill with symbols
            // from after the restart. Searching straight away, on the loop
            // transient, can false-lock the very tracker that has to catch the
            // real sync word, and a locked tracker is deaf for three frames.
            settle_ = settle_symbols_;
            for (auto& t : trk_) t.set_symbol_lock(settle_ <= 0, /*announce=*/false);
            if (!acq_quiet_)
                fprintf(stderr, "[acq] MSK signal found: carrier %+.0f Hz, lines %.0f dB over noise\n",
                        v.carrier_hz, v.strength_db);
        } else if (signal_ && ++misses_ >= ACQ_MISS_LIMIT) {
            to_searching("signal gone");
        }
    }

    // Back to SEARCHING: loops held, trackers gated off and reset.
    void to_searching(const char* why) {
        committed_ = -1;
        misses_    = 0;
        if (!acq_enabled_) {                 // old behaviour: trackers just start over
            for (auto& t : trk_) t.force_reset();
            return;
        }
        signal_ = false;
        settle_ = 0;
        for (auto& t : trk_) { t.force_reset(); t.set_symbol_lock(false, /*announce=*/false); }
        demod_.set_tracking(false);
        acq_.restart();                      // next window starts clean, after this event
        if (!acq_quiet_) fprintf(stderr, "[acq] searching (%s)\n", why);
    }

    // Demodulate, frame and decode one run of samples.
    template <class OnFrame>
    void demod_block(const sample_t* samples, size_t n, OnFrame&& on_frame) {
        // buf = leftover tail ++ new samples
        std::vector<sample_t> buf;
        buf.reserve(leftover_.size() + n);
        buf.insert(buf.end(), leftover_.begin(), leftover_.end());
        buf.insert(buf.end(), samples, samples + n);

        std::vector<double> dec0, dec1;
        size_t consumed = 0;
        auto _t0 = std::chrono::steady_clock::now();
        demod_.demodulate_stream(buf.data(), buf.size(), dec0, dec1, consumed);
        auto _t1 = std::chrono::steady_clock::now();
        if (consumed > buf.size()) consumed = buf.size();
        leftover_.assign(buf.begin() + consumed, buf.end());

        const size_t nsym = std::min(dec0.size(), dec1.size());
        for (size_t i = 0; i < nsym; ++i) {
            const double soft[4] = { dec0[i], -dec0[i], dec1[i], -dec1[i] };
            if (settle_ > 0 && --settle_ == 0)      // loops settled: start the sync search
                for (auto& t : trk_) t.set_symbol_lock(true, /*announce=*/false);
            if (soft_dump_) {                       // tap: emit a fabric-like single soft stream
                int v = (int)std::lround(dec0[i] * soft_dump_scale_);
                int16_t s16 = (int16_t)std::clamp(v, -32768, 32767);
                std::fwrite(&s16, sizeof(s16), 1, soft_dump_);
            }
            for (int h = 0; h < 4; ++h) {
                auto res = trk_[h].process(soft[h], total_symbols_ + i);
                if (!res.frame_ready || res.payload.empty()) continue;
                // Once committed, only the committed hypothesis is decoded. The
                // other trackers still RUN every symbol (state machine identical to
                // the original / VHDL-style re-acquisition), but they also reach
                // frame_ready at sync and their output is suppressed anyway, so the
                // redundant Viterbi is skipped here. Output-identical to original.
                // (Freezing the non-committed trackers while locked -- "tracker
                // idle" -- was measured at only ~1.06x and changed re-acquisition,
                // so it is intentionally NOT done; re-add only after dedicated
                // multi-burst validation.)
                if (committed_ >= 0 && h != committed_) continue;
                Frame f;
                int metric = fdec_.decode(res.payload.data(), f.bytes);
                if (metric < 0) continue;
                f.metric       = metric;
                f.sync_quality = res.sync_quality;
                f.hypothesis   = h;

                if (committed_ < 0) {
                    // Resolve this acquisition. The sync word alone cannot separate
                    // the parities (when the orthogonal arm B~=0, dec0~=dec1 at sync,
                    // so multiple trackers correlate 1.0). FEC is the true arbiter:
                    // the correct parity/polarity decodes to valid codewords (low
                    // metric); the others are forced garbage (metric ~ ENCODED_BITS).
                    // Commit to the first hypothesis that clears the threshold.
                    if (metric <= COMMIT_METRIC_MAX) {
                        committed_ = h;
                        on_frame(static_cast<const Frame&>(f));
                        if (PostambleRecognizer::is_a_postamble(f.bytes)) {
                            to_searching("postamble");
                            break;
                        }
                    }
                    // else: wrong hypothesis -- suppress.
                } else if (h == committed_) {
                    // Committed: emit this hypothesis' frames (any metric -- real
                    // channel errors are valid corrected data); suppress the rest.
                    on_frame(static_cast<const Frame&>(f));
                    if (PostambleRecognizer::is_a_postamble(f.bytes)) {
                        // Delivered above; now end the transmission. Every
                        // hypothesis starts over and the next burst
                        // re-resolves from scratch.
                        to_searching("postamble");
                        break;
                    }
                }
            }
            // Release the commitment when the committed hypothesis loses lock
            // (three missed sync words: a fade, or the end of a burst whose
            // postamble was not heard). The other trackers keep whatever they
            // have, so a signal that is still there re-resolves on its next
            // sync word; if it has gone, two empty acquisition windows send the
            // receiver back to SEARCHING.
            if (committed_ >= 0 && trk_[committed_].get_state() == SyncState::HUNTING) {
                committed_ = -1;
                misses_    = 0;
                acq_.restart();
            }
        }
        auto _t2 = std::chrono::steady_clock::now();
        t_frontend_ += std::chrono::duration<double>(_t1 - _t0).count();
        t_framing_  += std::chrono::duration<double>(_t2 - _t1).count();
        total_symbols_ += nsym;
    }

    // FEC-metric ceiling for committing to a hypothesis. Far above a valid decode
    // (0..few) and far below forced garbage (~ENCODED_BITS); scales with frame size.
    static constexpr int COMMIT_METRIC_MAX = (int)(ENCODED_BITS / 2);

    // Acquisition windows without the lines before an uncommitted receiver
    // gives up on a signal (2 windows = 30 ms at the native rate).
    static constexpr int    ACQ_MISS_LIMIT    = 2;
    // While hunting on a signal, a later window restarts the loops only if it
    // disagrees with what is in use by more than this. The Costas loop pulls in
    // a residual of this size by itself; the timing loop likewise.
    static constexpr double ACQ_REJAM_HZ      = 60.0;
    static constexpr double ACQ_REJAM_SYMBOLS = 0.125;   // one eighth of a symbol

    CoherentMSKDemodulator demod_;
    DeBudaAcquisition      acq_;
    SyncTracker            trk_[4];          // dec0+, dec0-, dec1+, dec1-
    FrameDecoder           fdec_;
    std::vector<sample_t>  leftover_;        // un-consumed sample tail (symbol continuity)
    size_t                 samples_in_    = 0;    // samples accepted so far (absolute index of the next)
    size_t                 total_symbols_ = 0;
    int                    committed_     = -1;   // resolved hypothesis (-1 = re-resolving)
    bool                   acq_enabled_   = true;
    bool                   acq_quiet_     = false;
    bool                   signal_        = false; // acquisition says an MSK signal is present
    int                    misses_        = 0;    // consecutive windows without the lines
    // Symbols to wait after an acquisition before the sync search starts (256 =
    // 4.7 ms). Measured 21 December 2026, 30 strong-signal runs at each rate:
    // with no wait, one run at 625 ksps lost its first three frames to a false
    // sync lock 22 symbols after the restart; with 128, 256, 512 or 1024 none
    // did. No run at 40 samples per symbol was affected either way.
    int                    settle_symbols_ = 256;
    int                    settle_        = 0;    // symbols left to wait (0 = searching)
    int                    acquisitions_  = 0;    // times the loops were (re)started on a signal
    double                 t_frontend_    = 0.0;  // instrumentation: front-end seconds
    double                 t_framing_     = 0.0;  // instrumentation: framing+decode seconds
    std::FILE*             soft_dump_     = nullptr;  // optional: tap dec0 as int16 soft stream
    double                 soft_dump_scale_ = 2000.0;
};

//------------------------------------------------------------------------------
// SingleStreamDecodeReceiver -- decode-only path for the fabric-demod split.
//
// In the ZCU102 deployment the PL does channelizer -> MSK demod -> ONE
// differentially-decoded soft stream per channel (polarity already resolved in
// fabric, so there is no parity/polarity ambiguity to chase here). This class is
// the A53 side of that split: a single SyncTracker plus the FrameDecoder, fed
// soft symbols directly. No demodulator, no symbol-lock gating (the fabric emits
// only valid symbols via rx_dvalid), and crucially none of the 4-hypothesis
// commit machinery the coherent CoherentChannelReceiver needs -- that is the
// "extra work" the fabric resolves upstream, and dropping it is what lifts the
// A53 to ~24 decode-channels/core.
//
// Feed it the int16 soft metric (fabric rx_data_soft) per symbol; it emits a
// Frame the instant one completes.
//------------------------------------------------------------------------------
class SingleStreamDecodeReceiver {
public:
    struct Frame {
        std::array<uint8_t, FRAME_BYTES> bytes;  // decoded 134-byte frame
        int    metric       = -1;                // FEC metric (0 = perfect)
        double sync_quality = 0.0;               // sync correlation at capture
        int    channel      = -1;                // source channel (demux tag)
    };

    explicit SingleStreamDecodeReceiver(int channel = -1) : channel_(channel) {
        tracker_.set_symbol_lock(true);          // fabric gates with rx_dvalid; symbols here are valid
    }

    // Feed one soft symbol from fabric. Sign convention is the fabric contract:
    // positive soft_val must correspond to the same hard bit FrameDecoder's
    // quantizer expects (verify against a real fabric vector; invert at the
    // source if it decodes inverted). Emits via on_frame the moment a frame
    // completes.
    template <class OnFrame>
    void push(double soft_val, OnFrame&& on_frame) {
        auto res = tracker_.process(soft_val, total_symbols_++);
        if (res.frame_ready && !res.payload.empty()) {
            Frame f;
            int metric = fdec_.decode(res.payload.data(), f.bytes);
            if (metric >= 0) {
                f.metric       = metric;
                f.sync_quality = res.sync_quality;
                f.channel      = channel_;
                on_frame(static_cast<const Frame&>(f));
                if (PostambleRecognizer::is_a_postamble(f.bytes))
                    tracker_.force_reset();      // delivered; back to searching
            }
        }
    }

    // Block convenience: feed a run of int16 soft metrics (one channel's symbols).
    template <class OnFrame>
    void push_block(const int16_t* soft, size_t n, OnFrame&& on_frame) {
        for (size_t i = 0; i < n; ++i) push(static_cast<double>(soft[i]), on_frame);
    }

    SyncState sync_state()    const { return tracker_.get_state(); }
    size_t    total_symbols() const { return total_symbols_; }
    int       channel()       const { return channel_; }

private:
    SyncTracker  tracker_;
    FrameDecoder fdec_;
    size_t       total_symbols_ = 0;
    int          channel_       = -1;
};

//------------------------------------------------------------------------------
// DecodeBank -- demultiplexes the multiplexed, channel-tagged fabric soft stream
// into N per-channel SingleStreamDecodeReceivers. The fabric demod is shared/
// time-multiplexed across channels (like the channelizer), so it emits
// (channel_id, soft, valid) rather than N parallel streams; this routes each
// tagged sample to its channel's decoder.
//------------------------------------------------------------------------------
class DecodeBank {
public:
    explicit DecodeBank(int num_channels) {
        rx_.reserve(num_channels);
        for (int c = 0; c < num_channels; ++c) rx_.emplace_back(c);
    }
    // Route one tagged soft sample from the multiplexed fabric stream.
    template <class OnFrame>
    void push(int channel, double soft_val, OnFrame&& on_frame) {
        if (channel >= 0 && channel < (int)rx_.size())
            rx_[channel].push(soft_val, std::forward<OnFrame>(on_frame));
    }
    size_t channels() const { return rx_.size(); }
    SingleStreamDecodeReceiver& channel(int c) { return rx_[c]; }

private:
    std::vector<SingleStreamDecodeReceiver> rx_;
};
