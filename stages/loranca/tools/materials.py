"""Tabla unica de materiales para USD y SDF."""
from lib import ROOT
PLAIN = dict(
    horizon=dict(color=(.30, .26, .17), rough=.95), corten=dict(color=(.17, .055, .03), rough=.8, metal=.2),
    glass=dict(color=(.035, .05, .06), rough=.06, metal=.55, nocollide=1), frame=dict(color=(.33, .35, .37), rough=.45, metal=.6, nocollide=1), shutter=dict(color=(.74, .72, .67), rough=.6, nocollide=1),
    trim=dict(color=(.55, .54, .52), rough=.8, nocollide=1), metal_box=dict(color=(.62, .64, .65), rough=.45, metal=.5, nocollide=1), dark_metal=dict(color=(.045, .05, .055), rough=.45, metal=.5),
    galva=dict(color=(.5, .52, .53), rough=.42, metal=.8), lamp_glass=dict(color=(.85, .84, .78), rough=.3), wood=dict(color=(.28, .16, .08), rough=.65), glass_clear=dict(color=(.55, .65, .66), rough=.05, opacity=.25),
    red_paint=dict(color=(.62, .02, .04), rough=.45), white_paint=dict(color=(.86, .86, .85), rough=.5), black_plastic=dict(color=(.012, .012, .013), rough=.5), signal_post=dict(color=(.02, .05, .30), rough=.5, metal=.3),
    signal_yellow=dict(color=(.8, .5, .02), rough=.5), door=dict(color=(.13, .06, .035), rough=.5, nocollide=1), signal_box=dict(color=(.86, .56, .02), rough=.4), blue_paint=dict(color=(.02, .05, .30), rough=.4), green_bin=dict(color=(.04, .16, .06), rough=.5),
    jet=dict(color=(.85, .92, .96), rough=.2, opacity=.45, nocollide=1), water=dict(color=(.03, .30, .38), rough=.04), car_glass=dict(color=(.02, .025, .03), rough=.05, metal=.4))
TILED = {'asphalt', 'asphalt_light', 'lawn', 'dry', 'soil', 'concrete', 'plaster', 'roof_tile', 'roof_gravel', 'track', 'turf', 'blue', 'court_green', 'cycle', 'sand', 'bark', 'mark', 'paving', 'paving_red', 'sidewalk', 'kerb',
         'panel_grey', 'panel_pink', 'panel_granite', 'panel_ochre', 'panel_white', 'brick_red', 'brick_ochre', 'brick_brown', 'metal_wall', 'lake', 'brick_orange', 'roof_brown', 'far_brick', 'far_white', 'far_shed'}
MATERIALS = dict(PLAIN)


def material_for(m):
    if m in PLAIN:
        return PLAIN[m]
    if m == 'street_paving':
        m = 'sidewalk'
    if m == 'window':
        return dict(map='window_color.jpg', rmap='window_rough.jpg', nocollide=1)
    if m == 'fence':
        return dict(map='fence.png', cut=1, rough=.5)
    if m in TILED:
        d = dict(map=f'{m}_color.jpg', normal=f'{m}_normal.jpg', rmap=f'{m}_rough.jpg')
        if m.startswith('far_') or m == 'mark':
            d.pop('normal')
        return d
    if m.startswith('ortho'):
        return dict(map=f'{m}_color.jpg', rough=.95)
    if m.startswith('leaf'):
        return dict(map=f'{m}.png', cut=1, rough=.75)
    if m.startswith(('lens_', 'ped_')):
        return dict(map=f'{m}.png', rough=.25, **({} if m.endswith('_off') else dict(glow=9.)))
    if m.startswith('sign_'):
        return dict(map=f'{m}.png', rough=.5)
    if m.startswith('car_'):
        return dict(map=f'{m}_color.jpg', rough=.28 if 'hatch' in m or 'prius' in m or 'pickup' in m else .6)
    if m.endswith('_opacity'):
        return dict(map=f'{m}.png', cut=1, rough=.7)
    if m.endswith(('_body', '_head')):
        return dict(map=f'{m}_color.jpg', rough=.75)
    raise KeyError(m)
