"""Where is the strongest signal in a recording, second by second?

Usage: python3 look.py [recording]      (default /dev/shm/look.iq)

The recording is raw 16-bit I and Q, interleaved, at 2,168,000 samples per
second, as written by
    iio_readdev -u ip:PLUTO -b 43360 -s SAMPLES cf-ad9361-lpc > /dev/shm/look.iq
For each second it prints the strength, centre and width of the strongest
thing within 150 kHz of the tuned frequency. A good Opulent Voice signal is
30 to 35 kHz wide. Use the middle seconds of a transmission; the first and
last read a couple of kilohertz differently.

Caution: confirm any frequency setting with frame counts. A signal offset
from the receiver's centre has been seen to show a stronger copy at minus
three times the offset (ORI Remote Labs, 16 December 2026, unexplained).
"""
import sys
import numpy as np

sample_rate = 2168000
n = 65536
path = sys.argv[1] if len(sys.argv) > 1 else '/dev/shm/look.iq'
raw = np.memmap(path, dtype=np.int16, mode='r')
freqs = np.fft.fftshift(np.fft.fftfreq(n, 1 / sample_rate))
near = np.abs(freqs) < 150000
far = np.abs(freqs) > 400000
seconds = len(raw) // (2 * sample_rate)
for second in range(seconds):
    chunk = raw[second * 2 * sample_rate:(second + 1) * 2 * sample_rate]
    z = chunk[0::2].astype(np.float32) + 1j * chunk[1::2].astype(np.float32)
    spectrum = np.zeros(n)
    for i in range(0, len(z) - n, n):
        spectrum += np.abs(np.fft.fft(z[i:i+n] * np.hanning(n))) ** 2
    spectrum = np.convolve(np.fft.fftshift(spectrum), np.ones(61) / 61, mode='same')
    top = spectrum[near].max()
    half = freqs[near][spectrum[near] >= top / 2]
    print('second %2d: strongest thing within 150 kHz is %5.1f dB above noise, centred %8.0f Hz, %6.0f Hz wide' % (
        second, 10 * np.log10(top / np.median(spectrum[far])),
        (half.min() + half.max()) / 2, half.max() - half.min()))
