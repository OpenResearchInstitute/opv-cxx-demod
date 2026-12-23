// debuda_probe.cpp - show what DeBudaAcquisition reports for a recording.
// Usage: debuda_probe [sps] < capture.iq     (16-bit I/Q; sps default 40)
// One line per window: time, verdict, line strength, carrier offset, boundary.
#include "opv_demod.hpp"

int main(int argc, char** argv) {
    DeBudaAcquisition acq;
    const double sps = (argc > 1) ? atof(argv[1]) : (double)SAMPLES_PER_SYMBOL;
    acq.configure(sps);
    IQSample iq;
    double n = 0;
    DeBudaAcquisition::Result r;
    while (fread(&iq, sizeof(iq), 1, stdin) == 1) {
        if (acq.push(sample_t(iq.I, iq.Q), n, r))
            printf("%9.1f ms  %s  %6.1f dB  %+8.1f Hz  boundary %6.2f\n",
                   1000.0 * (n + 1) / (sps * SYMBOL_RATE), r.detected ? "SIGNAL" : "  -   ",
                   r.strength_db, r.carrier_hz, r.boundary);
        n += 1.0;
    }
    return 0;
}
