"""How does a transmitter come back after being switched off and on?

Usage: python3 keyup.py recording.iq

The recording (raw 16-bit I and Q, 2,168,000 samples per second) is made on a
second station with its receive gain fixed, while the station under test sends
a steady signal and has its transmitter switched off and back on once:
    iio_attr -u ip:PLUTO -c ad9361-phy altvoltage1 powerdown 1    (then 0)
It prints the level and frequency after switch-on compared with before, and
then millisecond by millisecond around the moment the signal returns.

Do not use a station's own receiver for this: with the transmit and receive
oscillators on one frequency the level it reports changes at every power
cycle (10.7 dB in one test) while the true output does not.
"""
import sys
import numpy as np
sample_rate = 2168000
block = 2168                                   # one millisecond
raw = np.fromfile(sys.argv[1], dtype=np.int16)
z = raw[0::2].astype(np.float32) + 1j * raw[1::2].astype(np.float32)
blocks = len(z) // block
z = z[:blocks * block].reshape(blocks, block)
power = (np.abs(z) ** 2).mean(axis=1)
step = (z[:, 1:] * np.conj(z[:, :-1])).sum(axis=1)
freq = np.angle(step) * sample_rate / (2 * np.pi)

noise = np.percentile(power, 5)
present = power > noise * 4                    # signal at least 6 dB above the quietest moments
on = np.where(present)[0]
if len(on) < 2000:
    sys.exit('no transmission found in this recording')
first, last = on[0], on[-1]
gaps = np.where(~present[first:last])[0] + first
if len(gaps) < 100:
    sys.exit('transmission found (%d ms) but it never switched off' % (last - first))
went_off, came_back = gaps[0], gaps[-1] + 1
before = slice(max(first, went_off - 1000), went_off - 20)
level_before = np.median(power[before])
freq_before = np.median(freq[before])
after = slice(came_back + 300, min(last, came_back + 1300))

print('signal before switch-off: %.1f dB above the quietest moments' % (10 * np.log10(level_before / noise)))
print('off for %d ms' % (came_back - went_off))
print('signal after switch-on:   %+.1f dB compared with before, %+.0f Hz compared with before' % (
    10 * np.log10(np.median(power[after]) / level_before), np.median(freq[after]) - freq_before))
print()
print('ms after signal returns   level vs before   frequency vs before')
for ms in list(range(-2, 16)) + [20, 25, 30, 40, 50, 75, 100, 200, 500]:
    i = came_back + ms
    if 0 <= i < blocks:
        print('%10d              %7.1f dB       %9.0f Hz' % (
            ms, 10 * np.log10(power[i] / level_before), freq[i] - freq_before))
