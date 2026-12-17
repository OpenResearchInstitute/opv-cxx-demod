"""Processor use on one Opulent Voice station (Raspberry Pi 4) through two robot transmissions.

Input: top_two.csv, one line per half-second sample of `top`:
    sample, clock, idle %, modem, receiver, sample transfer, browser, python, audio
where the process columns are percent of ONE core (100 = one full core).
Event times are from the robot's own log for the same run.

do something like:
top -b -d 0.5 -n 90 > ~/top_two.txt &
sleep 3
cd ~/interlocutor/traffic_generator && python3 robot_ptt.py ~/clips/clip_043.wav ~/clips/clip_045.wav --gap 6 --headless --sent-log ~/two_load_sent.csv
wait
awk '
function report() { printf "%d,%s,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f,%.1f\n", n - 1, clock, idle, modem, demod, iio, browser, python, audio }
/^top -/ { if (n++) report(); clock = $3; modem = demod = iio = browser = python = audio = 0 }
/^%Cpu/ { match($0, /[0-9.]+ id/); idle = substr($0, RSTART, RLENGTH - 3) }
$12 ~ /^opv-mod/ { modem += $9 }
$12 ~ /^opv-dem/ { demod += $9 }
$12 ~ /^iio_/ { iio += $9 }
$12 ~ /chrom/ { browser += $9 }
$12 ~ /python/ { python += $9 }
$12 ~ /pipewire|wireplumber|paplay/ { audio += $9 }
END { report() }
' ~/top_two.txt


"""
import csv
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Patch

INK = '#191919'
INK_SOFT = '#666666'
# fixed categorical order (validated palette, slots 1 to 6)
GROUPS = [('receiver (opv-demod)', '#257de0'),
          ('modem (opv-modem), builds the frames', '#f47230'),
          ('sample transfer to and from the PlutoSDR', '#00b894'),
          ('Interlocutor and the robot script', '#f2a600'),
          ('sound service', '#ee7fac'),
          ('the robot\'s headless browser', '#008a17')]
CAPTURE_START = 22.5        # seconds past 13:22:00 at which the capture began (aligned on the robot's start)
EVENTS = {'open': 27.375, 'connected': 28.920,
          'down1': 29.855, 'up1': 36.142, 'down2': 42.999, 'up2': 47.232, 'done': 47.789}

plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10, 'text.color': INK,
                     'axes.labelcolor': INK, 'xtick.color': INK_SOFT, 'ytick.color': INK_SOFT})

rows = list(csv.reader(open('top_two.csv')))
times = [(int(r[0]) - 1) * 0.5 for r in rows]                 # end of each half-second sample
modem, demod, iio, browser, python, audio = ([float(r[i]) / 100 for r in rows] for i in (3, 4, 5, 6, 7, 8))
stack = [demod, modem, iio, python, audio, browser]            # in cores

fig, ax = plt.subplots(figsize=(11, 5.8))
ax.stackplot(times, stack, colors=[c for _, c in GROUPS], step='pre', linewidth=0.6, edgecolor='white')
ax.axhline(4, color=INK, linewidth=1)
ax.text(44.3, 3.94, 'all four cores busy', ha='right', va='top', fontsize=9)

t = {k: v - CAPTURE_START for k, v in EVENTS.items()}
for down, up, label in ((t['down1'], t['up1'], 'transmission 1\n(6.0 s clip)'),
                        (t['down2'], t['up2'], 'transmission 2\n(3.9 s clip)')):
    ax.axvspan(down, up + 1.1, ymin=0, ymax=1, color='#000000', alpha=0.06, linewidth=0)
    ax.text((down + up + 1.1) / 2, 4.18, label.replace('\n', ' '), ha='center', va='center', fontsize=9)
ax.annotate('browser launching:\nmachine saturated\nas Push to Talk\ngoes down', xy=(7.3, 3.45), xytext=(15.4, 2.75),
            fontsize=9, va='center', ha='left', arrowprops=dict(arrowstyle='-', color=INK_SOFT, linewidth=0.8))
ax.annotate('station at rest:\nthe receiver alone', xy=(33, 0.42), xytext=(30.5, 1.5),
            fontsize=9, ha='left', arrowprops=dict(arrowstyle='-', color=INK_SOFT, linewidth=0.8))
ax.annotate('browser closing', xy=(t['done'] + 0.1, 1.9), xytext=(27.2, 2.6),
            fontsize=9, ha='left', arrowprops=dict(arrowstyle='-', color=INK_SOFT, linewidth=0.8))

ax.set_xlim(0, 44.5); ax.set_ylim(0, 4.35)
ax.set_yticks([0, 1, 2, 3, 4]); ax.set_xticks(range(0, 45, 5))
ax.set_xlabel('seconds'); ax.set_ylabel('processor in use (cores, of four)')
ax.grid(axis='y', color='#ececec', linewidth=1); ax.set_axisbelow(True)
for side in ('top', 'right'):
    ax.spines[side].set_visible(False)
ax.spines['left'].set_color('#cccccc'); ax.spines['bottom'].set_color('#cccccc')
ax.tick_params(length=0)

fig.suptitle('One radio station\'s processor through two transmissions',
             fontsize=14, fontweight='bold', x=0.02, ha='left', y=0.985)
fig.text(0.02, 0.918, 'Raspberry Pi 4 station opv-a. The radio work needs about one core. '
         'The test robot\'s browser briefly takes three.', fontsize=9.5, color=INK_SOFT, ha='left')
fig.legend(handles=[Patch(color=c, label=l) for l, c in reversed(GROUPS)], loc='lower left',
           bbox_to_anchor=(0.02, 0.035), ncol=3, frameon=False, fontsize=9)
fig.text(0.02, 0.012, 'Open Research Institute Remote Labs, 17 December 2026. Half-second samples from top; '
         'shaded bands are Push to Talk down to the end of the hang time.', fontsize=8, color=INK_SOFT, ha='left')
fig.subplots_adjust(left=0.07, right=0.98, top=0.87, bottom=0.25)
fig.savefig('opulent-voice-station-processor-load.png', dpi=200, facecolor='white')

# figures quoted in the write-up
def mean(values, a, b):
    chosen = [v for v, x in zip(values, times) if a < x <= b]
    return sum(chosen) / len(chosen)
steady = (t['down1'] + 2.0, t['up1'] - 0.3)
print('steady transmission (%.1f to %.1f s): modem %.2f, receiver %.2f, transfer %.2f, python %.2f, browser %.2f, audio %.2f cores' % (
    *steady, *(mean(v, *steady) for v in (modem, demod, iio, python, browser, audio))))
print('at rest (30 to 44 s): modem %.2f, receiver %.2f, transfer %.2f, python %.2f cores' % tuple(mean(v, 30, 44) for v in (modem, demod, iio, python)))
print('peak total: %.2f cores' % max(sum(col) for col in zip(*stack)))
idle = [float(r[2]) for r in rows]
print('idle: lowest %.1f%%, steady transmission %.1f%%, at rest %.1f%%' % (min(idle), mean(idle, *steady), mean(idle, 30, 44)))
