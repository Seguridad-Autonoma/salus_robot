#!/usr/bin/env python3
"""Plot the synthetic RTK-outage and offset experiment."""
import argparse
import csv
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('input', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    with args.input.open(newline='') as stream:
        rows = list(csv.DictReader(stream))
    labels = {'direct': ('Directo', '#4169a1'), 'corrected': ('Inicialización corregida', '#18856b'),
              'uncertainty': ('Variante de incertidumbre', '#a15bb4')}
    fig, axes = plt.subplots(2, 1, sharex=True, figsize=(9, 6))
    for kind, (label, color) in labels.items():
        samples = [r for r in rows if r['mode'] == kind and r['estimated_x']]
        t = [float(r['t']) for r in samples]
        residual = [float(r['estimated_x'])-float(r['truth_x']) for r in samples]
        axes[0].plot(t, residual, color=color, label=label)
        axes[1].step(t, [int(r['position_accepted'] == 'True') for r in samples], where='post', color=color, label=label)
    for ax in axes:
        ax.axvspan(15, 18, color='#e6b75a', alpha=.25, label='RTK degradado')
        ax.axvspan(18, 20, color='#d76d60', alpha=.12, label='Desplazamiento GPS sintético')
        ax.grid(True)
    axes[0].set_ylabel('Estimación − posición real [m]'); axes[0].legend(loc='upper left', fontsize=8)
    axes[1].set_ylabel('GPS admitido'); axes[1].set_yticks([0, 1]); axes[1].set_xlabel('Tiempo [s]')
    fig.suptitle('Recuperación RTK: experimento sintético'); fig.tight_layout()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(args.output, dpi=160)


if __name__ == '__main__':
    main()
