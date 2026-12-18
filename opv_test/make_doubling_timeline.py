"""Figure: the doubling cue sheet as planned, and what each listener heard of each cue.

Input: dbl1.csv (the cue sheet) and results_dbl1.csv (written by score_run.py).
"""
import csv
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

HEARD = '#257de0'       # blue
LOST = '#f47230'        # orange
OVERLAP = '#e9e9e9'     # light grey band: more than one voice planned
INK = '#191919'
INK_SOFT = '#666666'
STATIONS = ['KK6OOZ-CC', 'W6ORI-CDR', 'KB5MU-CMP', 'W5NYV-LMP']      # rotation order
NAMES = {'KK6OOZ-CC': 'opv-d', 'W6ORI-CDR': 'opv-a', 'KB5MU-CMP': 'opv-c', 'W5NYV-LMP': 'opv-b'}

plt.rcParams.update({'font.family': 'DejaVu Sans', 'font.size': 10,
                     'text.color': INK, 'axes.labelcolor': INK,
                     'xtick.color': INK_SOFT, 'ytick.color': INK})

sheet = list(csv.DictReader(open('dbl1.csv')))
results = list(csv.DictReader(open('results_dbl1.csv')))
cues = {}
for row in sheet:
    start = float(row['offset_seconds'])
    cues[row['cue']] = (row['station'], start, start + float(row['length_seconds']))

# Moments when more than one voice was planned, from the sheet.
edges = sorted([(s, 1) for _, s, _ in cues.values()] + [(e, -1) for _, _, e in cues.values()])
overlaps, voices, since = [], 0, None
for moment, change in edges:
    voices += change
    if voices >= 2 and since is None:
        since = moment
    if voices < 2 and since is not None:
        overlaps.append((since, moment - since))
        since = None
overlap_seconds = sum(length for _, length in overlaps)
voice_seconds = sum(e - s for _, s, e in cues.values())
cut_ins = sum(1 for row in sheet if row['doubles_cue'])

# Three groups of reception, by what else was happening.
groups = {'clear': [0, 0], 'other': [0, 0], 'self': [0, 0]}      # frames sent, heard
for r in results:
    key = 'self' if r['listener_was_transmitting'] == 'yes' else ('other' if r['others_transmitting'] else 'clear')
    groups[key][0] += int(r['frames_sent'])
    groups[key][1] += int(r['frames_heard'])
sent = sum(g[0] for g in groups.values())
heard = sum(g[1] for g in groups.values())

fig = plt.figure(figsize=(11, 7.2))
grid = fig.add_gridspec(2, 1, height_ratios=[5, 1.6], hspace=0.42,
                        left=0.085, right=0.975, top=0.795, bottom=0.09)
ax = fig.add_subplot(grid[0])
end = max(e for _, _, e in cues.values())
for start, length in overlaps:
    ax.broken_barh([(start, length)], (-0.1, 4.2), color=OVERLAP, linewidth=0, zorder=0)
for r in results:
    sender, start, stop = cues[r['cue']]
    lane = STATIONS.index(sender)
    listeners = [s for s in STATIONS if s != sender]
    top = lane + 0.14 + 0.25 * listeners.index(r['listener'])
    share = int(r['frames_heard']) / int(r['frames_sent'])
    length = stop - start
    ax.broken_barh([(start, length)], (top, 0.2), color=LOST, linewidth=0)
    if share > 0:
        ax.broken_barh([(start, length * share)], (top, 0.2), color=HEARD, linewidth=0)
ax.set_xlim(-2, end + 2)
ax.set_ylim(4.05, -0.1)
ax.set_yticks([i + 0.5 for i in range(4)])
ax.set_yticklabels(['%s\nsending' % NAMES[s] for s in STATIONS])
ax.tick_params(length=0)
ax.set_xlabel('seconds from the start of the cue sheet', color=INK_SOFT, fontsize=9)
for side in ('top', 'right', 'left'):
    ax.spines[side].set_visible(False)
ax.spines['bottom'].set_color('#c8c8c8')
ax.set_title('Each cue as planned, with three thin bars for the three stations listening to it',
             loc='left', fontsize=11, fontweight='bold', pad=6)

ax = fig.add_subplot(grid[1])
labels = [('clear', 'Nobody else on the air'),
          ('other', 'Another station on the air'),
          ('self', 'The listener was itself transmitting')]
for line, (key, label) in enumerate(labels):
    frames_sent, frames_heard = groups[key]
    share = frames_heard / frames_sent
    ax.barh(line, 1 - 0.002, left=0.001, height=0.58, color=LOST, linewidth=0)
    ax.barh(line, share, height=0.58, color=HEARD, linewidth=0)
    ax.text(0.012, line, '%.1f%% heard  (%s of %s voice frames)' % (
        100 * share, format(frames_heard, ','), format(frames_sent, ',')),
        va='center', ha='left', color='white', fontsize=9, fontweight='bold')
ax.set_xlim(0, 1)
ax.set_ylim(2.5, -0.5)
ax.set_yticks(range(3))
ax.set_yticklabels([label for _, label in labels])
ax.set_xticks([])
ax.tick_params(length=0)
for side in ('top', 'right', 'left', 'bottom'):
    ax.spines[side].set_visible(False)
ax.set_title('Voice frames heard, by what else was happening during the cue', loc='left',
             fontsize=11, fontweight='bold', pad=6)
fig.subplots_adjust()
box = ax.get_position()
ax.set_position([0.30, box.y0, 0.675, box.height])

fig.suptitle('%d of 51 cues cut in on the one before. The losses sit where the voices overlap.'
             % cut_ins, x=0.03, y=0.965, ha='left', fontsize=13, fontweight='bold')
fig.text(0.03, 0.905, 'Planned: %.0f seconds with more than one voice, out of %.0f seconds of voice. '
         'Heard overall: %s of %s voice frames (%.1f%%).'
         % (overlap_seconds, voice_seconds, format(heard, ','), format(sent, ','), 100.0 * heard / sent),
         fontsize=9.5, color=INK_SOFT)
y = 0.868
for x, colour, text in ((0.03, HEARD, 'share of the cue heard'), (0.215, LOST, 'share not heard'),
                        (0.36, OVERLAP, 'more than one voice planned')):
    fig.patches.append(plt.Rectangle((x, y - 0.003), 0.012, 0.014, transform=fig.transFigure,
                                     color=colour, ec='#bdbdbd' if colour == OVERLAP else 'none', lw=0.5))
    fig.text(x + 0.017, y, text, fontsize=9.5, color=INK)
fig.text(0.03, 0.012, 'Blue length is the share of the cue\'s frames a listener heard, drawn from the left; it does not '
         'show which part was lost.\nFour Raspberry Pi 4 and PlutoSDR stations on one channel, 17 December 2026.',
         fontsize=8, color=INK_SOFT, linespacing=1.4)
fig.savefig('opulent-voice-doubling-timeline.png', dpi=160, facecolor='white')
print(cut_ins, round(overlap_seconds, 1), round(voice_seconds, 1), sent, heard)
