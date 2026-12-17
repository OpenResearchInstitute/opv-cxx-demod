"""Figures for the 17 December 2026 before/after test of the Opulent Voice modem fixes.

Input: results_before.txt and results_after.txt, as written by opv_test.sh.
Each ROWS line is one reception: a letter (a, b, c, d) for a frame whose callsign
decoded correctly, X for any other frame.
"""
import collections
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle, Patch

GOOD = '#257de0'        # blue
DAMAGED = '#f47230'     # orange
BEFORE = '#9c9c9c'      # neutral grey
AFTER = '#257de0'
INK = '#191919'
INK_SOFT = '#666666'
STATIONS = {'a': 'opv-a', 'b': 'opv-b', 'c': 'opv-c', 'd': 'opv-d'}
FRAMES_SHORT = 27       # 1 real frame + 25 dummy frames + postamble
FRAMES_LONG = 226       # 200 real frames + 25 dummy frames + postamble
FRAMES_PER_PATH = 5 * FRAMES_SHORT + FRAMES_LONG

plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10,
                     'text.color': INK, 'axes.labelcolor': INK,
                     'xtick.color': INK_SOFT, 'ytick.color': INK})


def load(label):
    rows = []
    for line in open('results_%s.txt' % label):
        if line.startswith('ROWS'):
            _, _, receiver, row = line.split()
            rows.append((receiver[-1], row))
    return rows


def sender_of(row):
    letters = [c for c in row if c != 'X']
    return collections.Counter(letters).most_common(1)[0][0] if letters else None


# ---------------------------------------------------------------- figure 1: frame map
def draw_strip(ax, top, row, sender, first_frame=0):
    """One transmission as a strip of cells, one per frame."""
    for i, c in enumerate(row):
        damaged = c != sender
        ax.add_patch(Rectangle((first_frame + i + 0.08, top + 0.12), 0.84, 0.76,
                               color=DAMAGED if damaged else GOOD, linewidth=0))


def frame_map(receiver='a'):
    fig, axes = plt.subplots(1, 2, figsize=(11, 8.0), sharey=True)
    for ax, label, title in zip(axes, ('before', 'after'),
                                ('Before: transmitter always on, no lead silence',
                                 'After: transmitter keyed, 100 ms lead silence')):
        rows = [(sender_of(r), r) for rx, r in load(label) if rx == receiver]
        y = 0
        ticks, names = [], []
        for sender in 'bcd':
            mine = [r for s, r in rows if s == sender]
            short = [r[:FRAMES_SHORT] for r in mine if len(r.rstrip('X')) <= FRAMES_SHORT + 5][:5]
            long_ = [r[:FRAMES_LONG] for r in mine if len(r) > 100][0]
            for n, r in enumerate(short):
                draw_strip(ax, y, r, sender)
                ticks.append(y + 0.5); names.append('1-frame message %d' % (n + 1))
                y += 1
            tail = long_[FRAMES_LONG - 40:]
            draw_strip(ax, y, tail, sender)
            ticks.append(y + 0.5); names.append('8 seconds (last 40 frames)')
            ax.text(-0.5, y - 5.2, 'from %s' % STATIONS[sender], ha='left', va='bottom',
                    fontsize=10, fontweight='bold')
            y += 2.9
        ax.set_xlim(-0.5, 40.5); ax.set_ylim(y - 1.7, -1.2)
        ax.set_yticks(ticks); ax.set_yticklabels(names, fontsize=8.5)
        ax.set_xticks([0.5, 9.5, 19.5, 26.5, 39.5]); ax.set_xticklabels(['1', '10', '20', '27', '40'])
        ax.set_xlabel('frame, in the order sent')
        ax.set_title(title, fontsize=11, loc='left', pad=10)
        for side in ('top', 'right', 'left', 'bottom'):
            ax.spines[side].set_visible(False)
        ax.tick_params(length=0)
    fig.suptitle('Every frame of 18 transmissions, as received by opv-a over the air',
                 fontsize=14, fontweight='bold', x=0.02, ha='left', y=0.985)
    fig.text(0.02, 0.935, 'A single-frame transmission is 1 real frame, 25 dummy frames and a postamble. '
             'Before the fix, the first two dummy frames were damaged every time.',
             fontsize=9.5, color=INK_SOFT, ha='left')
    fig.legend(handles=[Patch(color=GOOD, label='frame received intact'),
                        Patch(color=DAMAGED, label='frame damaged')],
               loc='lower left', bbox_to_anchor=(0.02, 0.03), ncol=2, frameon=False)
    fig.text(0.02, 0.012, 'Open Research Institute Remote Labs, 17 December 2026. Four Raspberry Pi 4 and '
             'PlutoSDR stations, 431.350 MHz.', fontsize=8, color=INK_SOFT, ha='left')
    fig.subplots_adjust(left=0.17, right=0.98, top=0.87, bottom=0.14, wspace=0.06)
    fig.savefig('opulent-voice-frame-map-before-after.png', dpi=200, facecolor='white')


# ---------------------------------------------------------------- figure 2: summary
def summary():
    good = {}
    after_end = {}
    for label in ('before', 'after'):
        counts = collections.Counter()
        tails = collections.Counter()
        for receiver, row in load(label):
            for c in row:
                if c != 'X':
                    counts[(c, receiver)] += 1
            if sender_of(row):
                tails[receiver] += len(row) - len(row.rstrip('X'))
        good[label], after_end[label] = counts, tails

    paths = [(tx, rx) for tx in 'abcd' for rx in 'abcd' if tx != rx]
    fig, (left, right) = plt.subplots(1, 2, figsize=(11, 6.0), gridspec_kw={'width_ratios': [1.45, 1]})

    for i, (tx, rx) in enumerate(paths):
        before = 100 * good['before'][(tx, rx)] / FRAMES_PER_PATH
        after = 100 * good['after'][(tx, rx)] / FRAMES_PER_PATH
        left.plot([before, after], [i, i], color='#d0d0d0', linewidth=2, zorder=1)
        left.scatter(before, i, s=70, color=BEFORE, zorder=2)
        left.scatter(after, i, s=70, color=AFTER, zorder=3)
        left.text(before - 0.45, i, '%.0f%%' % before, ha='right', va='center', fontsize=8.5, color=INK_SOFT)
        left.text(after + 0.45, i, '%.1f%%' % after if after < 100 else '100%', ha='left', va='center', fontsize=8.5)
    left.set_yticks(range(len(paths)))
    left.set_yticklabels(['%s to %s' % (STATIONS[tx], STATIONS[rx]) for tx, rx in paths])
    left.set_ylim(len(paths) - 0.4, -0.6); left.set_xlim(84, 102.5)
    left.set_xticks([85, 90, 95, 100]); left.set_xticklabels(['85%', '90%', '95%', '100%'])
    left.set_xlabel('frames received intact, of 361 sent on each path')
    left.set_title('Frames delivered, all twelve paths', fontsize=11, loc='left', pad=10)
    left.grid(axis='x', color='#ececec', linewidth=1); left.set_axisbelow(True)

    x = range(4)
    width = 0.38
    b = [after_end['before'][s] for s in 'abcd']
    a = [after_end['after'][s] for s in 'abcd']
    right.bar([i - width / 2 - 0.01 for i in x], b, width, color=BEFORE)
    right.bar([i + width / 2 + 0.01 for i in x], a, width, color=AFTER)
    for i in x:
        right.text(i - width / 2 - 0.01, b[i] + 4, str(b[i]), ha='center', fontsize=9, color=INK_SOFT)
        right.text(i + width / 2 + 0.01, a[i] + 4, str(a[i]), ha='center', fontsize=9)
    right.set_xticks(list(x)); right.set_xticklabels([STATIONS[s] for s in 'abcd'])
    right.set_ylim(0, 350); right.set_ylabel('frames')
    right.set_xlabel('receiving station')
    right.set_title('False frames produced after\ntransmissions had ended', fontsize=11, loc='left', pad=10)
    right.grid(axis='y', color='#ececec', linewidth=1); right.set_axisbelow(True)

    for ax in (left, right):
        for side in ('top', 'right'):
            ax.spines[side].set_visible(False)
        ax.spines['left'].set_color('#cccccc'); ax.spines['bottom'].set_color('#cccccc')
        ax.tick_params(length=0)

    total_before = sum(good['before'][p] for p in paths)
    total_after = sum(good['after'][p] for p in paths)
    fig.suptitle('Frames delivered rose from %.1f%% to %.1f%%' % (
        100 * total_before / (12 * FRAMES_PER_PATH), 100 * total_after / (12 * FRAMES_PER_PATH)),
        fontsize=14, fontweight='bold', x=0.02, ha='left', y=0.985)
    fig.text(0.02, 0.915, 'Same test traffic sent twice over the air: %d of %d frames intact before the two fixes, '
             '%d of %d after.' % (total_before, 12 * FRAMES_PER_PATH, total_after, 12 * FRAMES_PER_PATH),
             fontsize=9.5, color=INK_SOFT, ha='left')
    fig.legend(handles=[Patch(color=BEFORE, label='before: transmitter always on, no lead silence'),
                        Patch(color=AFTER, label='after: transmitter keyed, 100 ms lead silence')],
               loc='lower left', bbox_to_anchor=(0.02, 0.04), ncol=2, frameon=False)
    fig.text(0.02, 0.015, 'Open Research Institute Remote Labs, 17 December 2026. Four Raspberry Pi 4 and '
             'PlutoSDR stations, 431.350 MHz.', fontsize=8, color=INK_SOFT, ha='left')
    fig.subplots_adjust(left=0.12, right=0.98, top=0.80, bottom=0.22, wspace=0.28)
    fig.savefig('opulent-voice-before-after-summary.png', dpi=200, facecolor='white')
    return total_before, total_after


frame_map()
print(summary())
