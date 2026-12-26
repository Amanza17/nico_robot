"""Shared look of the figures. Data: ../../resultados. Run: python3 figuras.py"""
import os
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import ScalarFormatter

BLUE, ORANGE, AQUA, INK, SOFT, GRID = '#257de0', '#f47230', '#00b894', '#191919', '#666666', '#e4e4e4'
CRITICAL, GOOD = '#dc3c3d', '#0aac23'
RAMP = ['#84b9f3', '#257de0', '#0e3d7e']  # ordered categories, one hue
HERE = Path(__file__).parent
OUT, DATA = HERE.parent/'figuras', HERE.parents[1]/'resultados'
plt.rcParams.update({
    'font.family': 'serif', 'font.serif': ['TeX Gyre Termes', 'Liberation Serif', 'DejaVu Serif'],
    'font.size': 10, 'text.color': INK, 'axes.labelcolor': SOFT, 'xtick.color': SOFT,
    'ytick.color': SOFT, 'axes.edgecolor': GRID, 'axes.grid': True, 'grid.color': GRID,
    'grid.linewidth': 0.7, 'axes.axisbelow': True, 'axes.spines.top': False,
    'axes.spines.right': False, 'xtick.major.size': 0, 'ytick.major.size': 0,
    'lines.linewidth': 1.8, 'lines.solid_capstyle': 'round', 'legend.frameon': False,
    'figure.dpi': 110, 'savefig.bbox': 'tight', 'savefig.pad_inches': 0.04, 'pdf.fonttype': 42})


class Comma(ScalarFormatter):
    """Spanish decimal comma on every numeric axis."""

    def __call__(self, value, position=None):
        return super().__call__(value, position).replace('.', ',')


def save(figure, name):
    for axes in figure.axes:
        for axis in (axes.xaxis, axes.yaxis):
            if type(axis.get_major_formatter()) is ScalarFormatter:
                axis.set_major_formatter(Comma())
    figure.savefig(OUT/f'{name}.pdf')
    if os.environ.get('PREVIEW'):
        figure.savefig(f'{os.environ["PREVIEW"]}/prev_{name}.png', dpi=80)
    plt.close(figure)
