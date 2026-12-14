#!/usr/bin/env python3
"""Plot measured output from compare_ekf_2hz.py; never infer missing estimates."""
import argparse
import csv
import math
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


LABELS = {'direct': 'EKF directo', 'previous': 'Protección anterior', 'corrected': 'Protección corregida'}
COLORS = {'direct': '#4169a1', 'previous': '#c2533b', 'corrected': '#18856b'}


def load(path):
    with path.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    groups = {}
    for kind in LABELS:
        groups[kind] = [row for row in rows if row['mode'] == kind and row['estimated_x']]
    return groups


def draw(groups, output):
    output.mkdir(parents=True, exist_ok=True)
    plt.rcParams.update({'font.size': 10, 'figure.figsize': (9, 5), 'axes.grid': True})
    for kind, rows in groups.items():
        plt.plot([float(r['estimated_x']) for r in rows], [float(r['estimated_y']) for r in rows],
                 label=LABELS[kind], color=COLORS[kind])
    ref = groups['direct']
    plt.plot([float(r['gps_x']) for r in ref], [0.]*len(ref), '--', color='black', label='GNSS sintético')
    plt.xlabel('Este [m]'); plt.ylabel('Norte [m]'); plt.axis('equal'); plt.legend(); plt.tight_layout()
    plt.savefig(output/'01_trayectorias.png', dpi=160); plt.close()

    for kind, rows in groups.items():
        plt.plot([float(r['t']) for r in rows], [float(r['yaw_deg']) for r in rows],
                 label=LABELS[kind], color=COLORS[kind])
    plt.axhline(0, color='black', linestyle='--', label='Rumbo sintético')
    plt.xlabel('Tiempo [s]'); plt.ylabel('Rumbo [°]'); plt.legend(); plt.tight_layout()
    plt.savefig(output/'02_rumbo.png', dpi=160); plt.close()

    for kind, rows in groups.items():
        plt.plot([float(r['t']) for r in rows],
                 [math.hypot(float(r['gps_x'])-float(r['estimated_x']), float(r['estimated_y'])) for r in rows],
                 label=LABELS[kind], color=COLORS[kind])
    plt.axhline(.5, color='black', linestyle='--', linewidth=.8, label='0,5 m')
    plt.xlabel('Tiempo [s]'); plt.ylabel('Error de posición [m]'); plt.legend(); plt.tight_layout()
    plt.savefig(output/'03_error_posicion.png', dpi=160); plt.close()

    for kind, rows in groups.items():
        plt.plot([float(r['t']) for r in rows],
                 [abs(math.degrees(math.atan2(math.sin(math.radians(float(r['yaw_deg']))),
                                              math.cos(math.radians(float(r['yaw_deg'])))))) for r in rows],
                 label=LABELS[kind], color=COLORS[kind])
    plt.axhline(5, color='black', linestyle='--', linewidth=.8, label='5°')
    plt.xlabel('Tiempo [s]'); plt.ylabel('Error absoluto de rumbo [°]'); plt.legend(); plt.tight_layout()
    plt.savefig(output/'04_error_rumbo.png', dpi=160); plt.close()

    fig, (ax, ax2) = plt.subplots(2, 1, sharex=True, figsize=(9, 6))
    states = ['WAIT_POSITION', 'WAIT_HEADING', 'ALIGNING', 'TRACKING', 'DEGRADED', 'RECOVERING', 'FAULT']
    rows = groups['corrected']
    ax.step([float(r['t']) for r in rows], [states.index(r['state']) for r in rows], where='post', color=COLORS['corrected'])
    ax.set_yticks(range(len(states)), states); ax.set_ylabel('Estado'); ax.grid(True)
    for index, (kind, rows) in enumerate(groups.items()):
        rejects = [float(r['t']) for r in rows if r['position_accepted'] == 'False']
        ax2.scatter(rejects, [index]*len(rejects), s=16, color=COLORS[kind], label=LABELS[kind])
    ax2.set_yticks(range(3), list(LABELS.values())); ax2.set_xlabel('Tiempo [s]'); ax2.set_title('Posiciones no emitidas'); ax2.grid(True)
    fig.tight_layout(); fig.savefig(output/'05_estados_y_rechazos.png', dpi=160); plt.close(fig)

    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(9, 6))
    for kind, rows in groups.items():
        t = [float(r['t']) for r in rows]
        axes[0].plot(t, [math.hypot(float(r['gps_x'])-float(r['estimated_x']), float(r['estimated_y'])) for r in rows], color=COLORS[kind], label=LABELS[kind])
        axes[1].plot(t, [abs(float(r['yaw_deg'])) for r in rows], color=COLORS[kind])
    axes[0].set_ylabel('Error posición [m]'); axes[0].legend(); axes[0].grid(True)
    axes[1].set_ylabel('Error rumbo [°]'); axes[1].set_xlabel('Tiempo [s]'); axes[1].grid(True)
    fig.suptitle('Comparación de arranque: 180°'); fig.tight_layout()
    fig.savefig(output/'06_arranque_180.png', dpi=160); plt.close(fig)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('input', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    draw(load(args.input), args.output)


if __name__ == '__main__':
    main()
