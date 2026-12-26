"""Texturas: las propias se dibujan aqui (paneles, ladrillo visto, adoquin, ventanas lejanas); el resto son CC0 de ambientCG."""
import json, sys
from multiprocessing import Pool
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from scipy.ndimage import gaussian_filter
from lib import *
SRC, OUT = Path(sys.argv[1]), ROOT/'textures'
OUT.mkdir(exist_ok=True)
N = 1024


def noise(rng, s, n=N):
    a = gaussian_filter(rng.standard_normal((n, n)), s, mode='wrap')
    return a/a.std()


def save(name, rgb, height, rough, k=2.0):
    Image.fromarray(np.uint8(np.clip(rgb, 0, 255))).save(OUT/f'{name}_color.jpg', quality=92)
    gx = (np.roll(height, -1, 1)-np.roll(height, 1, 1))*k
    gy = (np.roll(height, -1, 0)-np.roll(height, 1, 0))*k
    n = np.stack([-gx, gy, np.ones_like(gx)], -1)
    n /= np.linalg.norm(n, axis=-1, keepdims=True)
    Image.fromarray(np.uint8(n*127.5+127.5)).save(OUT/f'{name}_normal.jpg', quality=92)
    Image.fromarray(np.uint8(np.clip(rough, 0, 1)*255)).save(OUT/f'{name}_rough.jpg', quality=90)


def blocks(a):
    """Piezas rectangulares con junta: filas x columnas, a matajunta o no."""
    name, seed, rows, cols, shift, joint, colours, jc, grain, var, rough = a
    rng = np.random.default_rng(seed)
    y, x = np.mgrid[0:N, 0:N]
    r = y*rows//N
    xs = (x+(r % 2)*shift*N/cols) % N
    c = (xs*cols/N).astype(int) % cols
    fy, fx = (y*rows/N) % 1, (xs*cols/N) % 1
    dy, dx = np.minimum(fy, 1-fy)*N/rows, np.minimum(fx, 1-fx)*N/cols
    edge = np.clip((np.minimum(dx, dy)-joint/2)/1.5, 0, 1)
    pick = rng.integers(0, len(colours), (rows, cols))
    base = np.array(colours, float)[pick][r, c]*(1+var*rng.standard_normal((rows, cols))[r, c])[..., None]
    g = noise(rng, 1.0)*grain+noise(rng, 7)*grain*.6+noise(rng, 60)*grain*.8
    rgb = base+g[..., None]
    rgb = rgb*edge[..., None]+(np.array(jc, float)+noise(rng, 1.2)[..., None]*4)*(1-edge[..., None])
    save(name, rgb, gaussian_filter(edge, .8)*1.2+noise(rng, 1.2)*.03*grain/4, rough+.04*noise(rng, 3)*.5+(1-edge)*.1)


def copy(a):
    name, src, tint, size = a
    f = SRC/src
    im = Image.open(f/f'{src}_1K-JPG_Color.jpg').convert('RGB').resize((size, size), Image.LANCZOS)
    v = np.asarray(im, float)
    if tint is not None:
        v = v.mean(-1, keepdims=True)/v.mean()*np.array(tint, float)*.75+v*.25*np.mean(tint)/v.mean()
    Image.fromarray(np.uint8(np.clip(v, 0, 255))).save(OUT/f'{name}_color.jpg', quality=92)
    for a_, b in (('NormalGL', 'normal'), ('Roughness', 'rough')):
        Image.open(f/f'{src}_1K-JPG_{a_}.jpg').convert('RGB' if b == 'normal' else 'L').resize((size, size), Image.LANCZOS).save(OUT/f'{name}_{b}.jpg', quality=92)


def far(a):
    """Fachada lejana: 4 x 4 vanos con ventana, sombra y persiana."""
    name, wall, glass, seed = a
    rng = np.random.default_rng(seed)
    rgb = np.ones((N, N, 3))*np.array(wall, float)+noise(rng, 1.5)[..., None]*4+noise(rng, 50)[..., None]*4
    h, ro = np.ones((N, N)), np.full((N, N), .85)
    c = N//4
    for i in range(4):
        for j in range(4):
            x0, y0, x1, y1 = i*c+int(.28*c), j*c+int(.27*c), i*c+int(.74*c), j*c+int(.68*c)
            if name == 'far_shed':
                x0, x1, y0, y1 = i*c+int(.15*c), i*c+int(.85*c), j*c+int(.2*c), j*c+int(.34*c)
            rgb[y0:y1, x0:x1] = np.array(glass)+rng.normal(0, 9)
            ro[y0:y1, x0:x1] = .15
            h[y0:y1, x0:x1] = 0
            rgb[y0:y0+7, x0:x1] *= .5
            if rng.random() < .55 and name != 'far_shed':
                yy = y0+int((y1-y0)*rng.choice([.3, .5, .8, 1]))
                rgb[y0:yy, x0:x1] = np.array([205, 200, 190])-((np.arange(yy-y0) % 9 < 2)*30)[:, None, None]
                ro[y0:yy, x0:x1] = .7
            for w in (slice(x0, x0+4), slice(x1-4, x1), slice((x0+x1)//2-2, (x0+x1)//2+2)):
                rgb[y0:y1, w] = 185
            rgb[y1:y1+5, x0-5:x1+5] = 200
    save(name, rgb, gaussian_filter(h, 1), ro, 1.5)


def ped(kind):
    """Pictograma peatonal espanol, rojo parado o verde andando, sobre lente con reticula."""
    s = 512
    col = dict(red=(255, 45, 25), green=(25, 255, 125))[kind]
    im = Image.new('RGB', (s, s), (6, 6, 6)); d = ImageDraw.Draw(im)
    k = s/256
    B = lambda *v: tuple(x*k for x in v)
    d.ellipse(B(108, 26, 148, 66), fill=col)
    if kind == 'red':
        d.rounded_rectangle(B(100, 72, 156, 150), 14*k, fill=col)
        for x in (84, 160):
            d.rounded_rectangle(B(x, 78, x+12, 146), 6*k, fill=col)
        for x in (104, 132):
            d.rounded_rectangle(B(x, 140, x+20, 234), 8*k, fill=col)
    else:
        for q, w in (((130, 78, 122, 150), 38), ((124, 146, 88, 228), 20), ((126, 146, 160, 184), 20), ((160, 184, 164, 230), 18), ((132, 86, 92, 134), 14), ((134, 86, 172, 126), 14)):
            d.line(B(*q), fill=col, width=int(w*k))
            for x, y in (q[:2], q[2:]):
                d.ellipse(B(x-w/2.2, y-w/2.2, x+w/2.2, y+w/2.2), fill=col)
    a = np.asarray(im, float)
    yy, xx = np.mgrid[0:s, 0:s]
    a *= (.75+.25*((xx % 12 > 2) & (yy % 12 > 2)))[..., None]
    Image.fromarray(np.uint8(a)).save(OUT/f'ped_{kind}.png')
    Image.fromarray(np.uint8(a*.10+8)).save(OUT/f'ped_{kind}_off.png')


def lens(a):
    n, col = a
    s = 256
    yy, xx = np.mgrid[0:s, 0:s]
    r = np.hypot(xx-127.5, yy-127.5)/127
    led = (np.hypot(xx % 16-8, yy % 16-8) < 5.5)
    v = np.where(r < 1, .55+.45*led, 0)*np.clip((1-r)*12, 0, 1)
    v = np.clip(v*1.05-.15*r**2, 0, 1)
    Image.fromarray(np.uint8(v[..., None]*np.array(col))).save(OUT/f'lens_{n}.png')
    Image.fromarray(np.uint8(v[..., None]*np.array(col)*.16+4)).save(OUT/f'lens_{n}_off.png')


def leaf(a):
    """Rama con muchas hojas sobre fondo transparente, compuesta con hojas escaneadas."""
    name, seed, tint, kind = a
    rng = np.random.default_rng(seed)
    S = 512
    out = Image.new('RGBA', (S, S), (*[int(t*.55) for t in tint], 0))
    src = 'LeafSet024' if kind != 'needle' else 'LeafSet019'
    c = Image.open(SRC/src/f'{src}_1K-JPG_Color.jpg').convert('RGB'); o = Image.open(SRC/src/f'{src}_1K-JPG_Opacity.jpg').convert('L')
    c.putalpha(o)
    n = 1024//3
    pieces = [c.crop((i*n, j*n, (i+1)*n, (j+1)*n)) for i in range(3) for j in range(3)] if kind != 'needle' else [c.crop((0, int(k*341), 1024, int((k+1)*341))) for k in range(3)]
    d = ImageDraw.Draw(out)
    if kind != 'needle':
        for k in range(7):
            q = rng.uniform(.1, .9, 2)*S
            d.line((S/2, S, q[0], q[1]), fill=(70, 55, 38, 255), width=4)
    count = dict(broad=70, small=230, needle=34)[kind]
    for _ in range(count):
        p = pieces[rng.integers(len(pieces))]
        s = rng.uniform(*dict(broad=(80, 125), small=(34, 56), needle=(190, 300))[kind])
        p = p.resize((max(4, int(s)), max(4, int(s*p.height/p.width))), Image.LANCZOS)
        v = np.asarray(p, float).copy()
        g = v[..., :3].mean(-1, keepdims=True)
        v[..., :3] = np.clip(g/max(1, g[v[..., 3] > 128].mean())*np.array(tint)*rng.uniform(.6, 1.2), 0, 255)
        p = Image.fromarray(np.uint8(v)).rotate(rng.uniform(0, 360), expand=True)
        r = S*.42*np.sqrt(rng.random()); t = rng.uniform(0, 2*np.pi)
        q = (int(S/2+r*np.cos(t)-p.width/2), int(S/2+r*np.sin(t)-p.height/2))
        q = (min(max(q[0], 0), S-p.width), min(max(q[1], 0), S-p.height))
        out.alpha_composite(p, q) if min(q) >= 0 else None
    v = np.asarray(out).copy()
    v[..., 3] = np.where(v[..., 3] > 110, 255, 0)
    Image.fromarray(v).save(OUT/f'{name}.png')


def sign(a):
    k, text = a
    f = lambda s, b='': ImageFont.truetype(f'/usr/share/fonts/truetype/dejavu/DejaVuSans{b}.ttf', s)
    im = Image.new('RGB', (512, 256), (244, 244, 242)); d = ImageDraw.Draw(im)
    d.text((40, 30), 'URJC', fill=(200, 16, 38), font=f(38, '-Bold'))
    size = 50
    while d.textlength(text, font=f(size)) > 440:
        size -= 2
    d.text((40, 120), text, fill=(35, 35, 38), font=f(size))
    im.save(OUT/f'sign_{k}.png')


def ortho(k):
    i, j = k
    Image.MAX_IMAGE_PIXELS = None
    im = Image.open(DATA/'ortho.jpg').crop((i*4000, (1-j)*4000, (i+1)*4000, (2-j)*4000)).resize((2048, 2048), Image.LANCZOS)
    im.save(OUT/f'ortho_{i}{j}_color.jpg', quality=90)


SIGNS = ['Biblioteca', 'Aulario I', 'Aulario II', 'Aulario III', 'Laboratorio I', 'Laboratorio II', 'Laboratorio III', 'Departamental I', 'Departamental III',
         'Gestión de Campus', 'Restauración', 'Salón de Actos', 'Estadio']
if __name__ == '__main__':
    J = (90, 88, 84)
    B = [('panel_grey', 1, 6, 3, .5, 4, [(176, 174, 166), (170, 168, 160), (182, 179, 171)], (112, 110, 105), 5, .02, .75),
         ('panel_pink', 2, 9, 3, .5, 3, [(190, 166, 148), (182, 158, 141), (197, 174, 156)], (128, 112, 100), 5, .025, .75),
         ('panel_granite', 3, 6, 3, .5, 3, [(160, 157, 148), (150, 147, 139), (168, 165, 156)], (108, 105, 99), 11, .03, .7),
         ('panel_ochre', 4, 16, 3, .4, 2, [(196, 148, 84), (182, 134, 74), (206, 160, 97), (172, 122, 66)], (120, 88, 50), 7, .04, .75),
         ('panel_white', 5, 5, 2, 0, 4, [(222, 222, 217), (218, 218, 213)], (150, 150, 146), 3, .008, .55),
         ('brick_red', 6, 32, 8, .5, 7, [(150, 76, 54), (160, 84, 60), (138, 66, 48), (168, 92, 66)], (170, 158, 142), 8, .05, .85),
         ('brick_ochre', 7, 32, 8, .5, 7, [(196, 152, 104), (186, 140, 94), (204, 162, 116)], (184, 172, 152), 8, .04, .85),
         ('brick_brown', 8, 32, 8, .5, 7, [(118, 70, 54), (106, 60, 46), (128, 78, 60)], (150, 140, 128), 8, .05, .85),
         ('paving', 9, 16, 8, .5, 6, [(196, 184, 152), (188, 176, 144), (204, 193, 163)], J, 8, .03, .85),
         ('paving_red', 10, 16, 8, .5, 6, [(140, 88, 84), (130, 80, 78), (148, 96, 91)], J, 8, .04, .85),
         ('sidewalk', 11, 12, 12, 0, 5, [(168, 163, 154), (160, 155, 147), (175, 170, 160)], (105, 102, 97), 9, .03, .88),
         ('kerb', 12, 2, 2, 0, 6, [(172, 170, 163), (164, 162, 156)], (110, 108, 103), 9, .02, .85),
         ('metal_wall', 13, 1, 16, 0, 10, [(186, 190, 193)], (128, 132, 136), 3, .0, .45)]
    C = [('asphalt', 'Asphalt031', (72, 72, 74), 1024), ('asphalt_light', 'Asphalt031', (122, 120, 116), 1024), ('lawn', 'Grass001', (78, 104, 44), 1024), ('dry', 'Ground003', (150, 134, 92), 1024),
         ('soil', 'Ground048', (178, 158, 126), 1024), ('concrete', 'Concrete034', (170, 167, 160), 512), ('plaster', 'Plaster001', (222, 212, 194), 512), ('roof_tile', 'RoofingTiles012A', (172, 98, 66), 1024),
         ('roof_gravel', 'Gravel023', (168, 162, 152), 512), ('track', 'Asphalt031', (164, 84, 66), 512), ('turf', 'Grass001', (52, 92, 46), 512), ('blue', 'Asphalt031', (48, 92, 156), 512),
         ('court_green', 'Asphalt031', (76, 118, 92), 512), ('cycle', 'Asphalt031', (138, 76, 62), 512), ('sand', 'Asphalt031', (190, 168, 132), 512), ('bark', 'Bark012', (112, 98, 80), 512), ('mark', 'Asphalt031', (222, 222, 216), 512)]
    F = [('far_brick', (158, 98, 74), (52, 62, 72), 1), ('far_white', (212, 204, 190), (56, 66, 76), 2), ('far_shed', (184, 188, 190), (70, 80, 88), 3)]
    L = [('leaf_plane', 1, (96, 122, 52), 'broad'), ('leaf_olive', 2, (112, 122, 92), 'small'), ('leaf_pine', 3, (58, 86, 48), 'needle'), ('leaf_cypress', 4, (46, 70, 40), 'needle'), ('leaf_hedge', 5, (74, 98, 44), 'small')]
    with Pool(8) as P:
        r = [P.map_async(blocks, B, 1), P.map_async(copy, C, 1), P.map_async(far, F, 1), P.map_async(leaf, L, 1), P.map_async(ped, ['red', 'green']),
             P.map_async(lens, [('red', (255, 30, 18)), ('amber', (255, 165, 10)), ('green', (20, 255, 130))]), P.map_async(sign, list(enumerate(SIGNS))), P.map_async(ortho, [(i, j) for i in (0, 1) for j in (0, 1)], 1)]
        [x.get() for x in r]
    print(len(list(OUT.iterdir())), 'texturas')
