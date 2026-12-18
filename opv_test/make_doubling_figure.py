"""Figure: what four stations decoded in a cue sheet run without doubling and one with.

Input: rows_long1.txt and rows_dbl1.txt, the run-length rows printed after each
run (a letter for a frame whose callsign decoded, X for a damaged frame), and
the reception counts from the score printed by score_run.py.
"""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from parse import load, classify

GOOD = '#257de0'        # blue
DAMAGED = '#f47230'     # orange
NOT_HEARD = '#666666'   # dark grey
INK = '#191919'
INK_SOFT = '#666666'
MIN_WIDTH = 12          # frames; narrower damaged runs are drawn this wide so they show

RUNS = [('long1', 'No doubling: 51 cues, one station at a time'),
        ('dbl1', 'Doubling: the same 51 cues, 18 of them cutting in on the cue before')]
# From the printed scores: receptions equal to what was sent, different, not heard.
RECEPTIONS = {'long1': (153, 0, 0), 'dbl1': (81, 54, 18)}
VOICE = {'long1': (15321, 15321), 'dbl1': (11853, 15315)}   # heard, sent

plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10,
                     'text.color': INK, 'axes.labelcolor': INK,
                     'xtick.color': INK_SOFT, 'ytick.color': INK})

fig = plt.figure(figsize=(11, 7.6))
grid = fig.add_gridspec(3, 1, height_ratios=[4, 4, 2.2], hspace=0.55,
                        left=0.105, right=0.80, top=0.86, bottom=0.085)
longest = 0
strips = {}
for run, _ in RUNS:
    stations = load('rows_%s.txt' % run)
    for s in 'abcd':
        frames = [f for row in stations[s] for f in classify(row, s) if f[1] != 'tail']
        strips[run, s] = frames
        longest = max(longest, sum(n for n, _, _ in frames))

for panel, (run, title) in enumerate(RUNS):
    ax = fig.add_subplot(grid[panel])
    for line, s in enumerate('abcd'):
        x, good, damaged, worst = 0, 0, [], 0
        for n, kind, _ in strips[run, s]:
            if kind == 'good':
                ax.broken_barh([(x, n)], (line + 0.2, 0.6), color=GOOD, linewidth=0)
                good += n
            else:
                damaged.append((x, n))
                worst = max(worst, n)
            x += n
        for start, n in damaged:                      # drawn last so they sit on top
            width = max(n, MIN_WIDTH)
            ax.broken_barh([(start + n / 2 - width / 2, width)], (line + 0.2, 0.6),
                           color=DAMAGED, linewidth=0)
        lost = sum(n for _, n in damaged)
        note = '%s good, %d damaged' % (format(good, ','), lost)
        if worst >= 20:
            note += '\nlongest run %d (%.1f s)' % (worst, worst * 0.04)
        ax.text(1.015, line + 0.5, note, transform=ax.get_yaxis_transform(),
                va='center', ha='left', fontsize=9, color=INK_SOFT)
    ax.set_xlim(0, longest)
    ax.set_ylim(4, 0)
    ax.set_yticks([i + 0.5 for i in range(4)])
    ax.set_yticklabels(['opv-%s' % s for s in 'abcd'])
    ax.tick_params(length=0)
    for side in ('top', 'right', 'left', 'bottom'):
        ax.spines[side].set_visible(False)
    ax.set_title(title, loc='left', fontsize=11, fontweight='bold', pad=6)
    if panel == 1:
        ax.set_xlabel('frames from the other three stations, in the order decoded (40 ms each; '
                      'silences between transmissions not shown)', color=INK_SOFT, fontsize=9)
    else:
        ax.set_xticklabels([])

ax = fig.add_subplot(grid[2])
for line, (run, label) in enumerate((('long1', 'No doubling'), ('dbl1', 'Doubling'))):
    x = 0
    for count, colour, name in zip(RECEPTIONS[run], (GOOD, DAMAGED, NOT_HEARD),
                                   ('heard as sent', 'heard in part', 'not heard')):
        if count:
            ax.barh(line, count - 0.6, left=x + 0.3, height=0.55, color=colour, linewidth=0)
            ax.text(x + count / 2, line, '%d %s' % (count, name) if count > 30 else '%d not\nheard' % count,
                    ha='center', va='center', color='white', fontsize=9 if count > 30 else 8,
                    fontweight='bold', linespacing=0.95)
        x += count
    heard, sent = VOICE[run]
    ax.text(1.015, line, 'voice frames heard:\n%s of %s (%.1f%%)' % (
        format(heard, ','), format(sent, ','), 100.0 * heard / sent),
        transform=ax.get_yaxis_transform(), va='center', ha='left', fontsize=9, color=INK_SOFT)
ax.set_xlim(0, 153)
ax.set_ylim(1.5, -0.5)
ax.set_yticks([0, 1])
ax.set_yticklabels(['No doubling', 'Doubling'])
ax.set_xticks([])
ax.tick_params(length=0)
for side in ('top', 'right', 'left', 'bottom'):
    ax.spines[side].set_visible(False)
ax.set_title('Receptions (51 cues, each listened for by three stations)', loc='left',
             fontsize=11, fontweight='bold', pad=6)

fig.suptitle('Alone on the channel, every frame arrives. When stations double, nearly a quarter is lost.',
             x=0.105, y=0.965, ha='left', fontsize=13, fontweight='bold')
fig.text(0.105, 0.915, 'Four Raspberry Pi 4 and PlutoSDR stations sharing one channel, 17 December 2026.   ',
         fontsize=9.5, color=INK_SOFT)
fig.patches.extend([plt.Rectangle((0.65, 0.912), 0.012, 0.014, transform=fig.transFigure, color=GOOD),
                    plt.Rectangle((0.73, 0.912), 0.012, 0.014, transform=fig.transFigure, color=DAMAGED)])
fig.text(0.666, 0.915, 'decoded', fontsize=9.5, color=INK)
fig.text(0.746, 0.915, 'damaged', fontsize=9.5, color=INK)
fig.text(0.105, 0.012,
         'A shorter bar means fewer frames arrived at all. A damaged run shorter than %d frames is drawn %d frames wide so it '
         'can be seen.\nEach station\'s own transmissions, and damaged frames after a transmission has ended, are left out.'
         % (MIN_WIDTH, MIN_WIDTH), fontsize=8, color=INK_SOFT, linespacing=1.4)
fig.savefig('opulent-voice-doubling-vs-no-doubling.png', dpi=160, facecolor='white')
