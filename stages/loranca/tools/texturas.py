"""Texturas propias de Loranca, sin descargas: ladrillo naranja, teja parda, ventanas, valla, carteles y ortofoto. Las de base (CC0 de ambientCG) ya estan en textures/."""
from multiprocessing import Pool
import numpy as np
from PIL import Image, ImageDraw, ImageFont
from lib import *
OUT = ROOT/'textures'
Image.MAX_IMAGE_PIXELS = None
SIGNS = json.loads((ROOT/'config/carteles.json').read_text())


def tint(a):
    src, name, mean = a
    im = np.asarray(Image.open(OUT/f'{src}_color.jpg').convert('RGB'), float); g = im.mean(-1, keepdims=True)
    base = im*.45+g*.55; Image.fromarray(np.uint8(np.clip(base*(np.array(mean)/base.reshape(-1, 3).mean(0)), 0, 255))).save(OUT/f'{name}_color.jpg', quality=92)
    for k in ('normal', 'rough'):
        (OUT/f'{name}_{k}.jpg').write_bytes((OUT/f'{src}_{k}.jpg').read_bytes())


def window(_):
    """Cuatro ventanas de aluminio en fila: persiana subida, a un cuarto, a medias y bajada."""
    S = 256; im = Image.new('RGB', (4*S, S)); ro = Image.new('L', (4*S, S), 120); d, r = ImageDraw.Draw(im), ImageDraw.Draw(ro)
    for k, low in enumerate((0, .28, .6, 1)):
        x = k*S
        for y in range(S):   # cristal: refleja el cielo arriba
            t = y/S; d.line([(x, y), (x+S, y)], fill=tuple(int(a*(1-t)+b*t) for a, b in zip((66, 82, 96), (20, 25, 30))))
        r.rectangle([x, 0, x+S, S], fill=22)
        if k < 3:            # cortinas
            d.rectangle([x+14, 14, x+40+k*22, S-14], fill=(128, 124, 116)); r.rectangle([x+14, 14, x+40+k*22, S-14], fill=70)
        h = int(low*S)
        for y in range(0, h, 9):
            d.rectangle([x, y, x+S, y+8], fill=(203, 198, 186)); d.line([(x, y+8), (x+S, y+8)], fill=(150, 146, 136))
        if h: r.rectangle([x, 0, x+S, h], fill=150)
        w = 11; f = (222, 222, 218)
        for q in ([x, h, x+w, S], [x+S-w, h, x+S, S], [x, S-w, x+S, S], [x, h, x+S, h+w], [x+S//2-7, h, x+S//2+7, S]):
            if q[1] < q[3]: d.rectangle(q, fill=f); r.rectangle(q, fill=110)
    im.save(OUT/'window_color.jpg', quality=93); ro.save(OUT/'window_rough.jpg', quality=93)
    fe = np.zeros((256, 256, 4), np.uint8); fe[..., :3] = (38, 52, 44); xx, yy = np.meshgrid(np.arange(256), np.arange(256))
    fe[..., 3] = np.where((xx % 16 < 3) | (abs(yy-22) < 4) | (abs(yy-234) < 4), 255, 0); Image.fromarray(fe).save(OUT/'fence.png')


def lake(_):
    """Agua verde del lago con rizado de viento (ondas sinusoidales periodicas)."""
    n = 512; rng = np.random.default_rng(5); y, x = np.mgrid[0:n, 0:n]*2*np.pi/n; h = np.zeros((n, n)); gx, gy = h.copy(), h.copy()
    for _ in range(60):
        k = rng.integers(3, 26); a = rng.normal(.5, .5); i, j = int(round(k*np.cos(a))), int(round(k*np.sin(a))); p = rng.uniform(0, 6.3); w = 1/max(3, np.hypot(i, j))**1.1
        h += w*np.sin(i*x+j*y+p); gx += w*i*np.cos(i*x+j*y+p); gy += w*j*np.cos(i*x+j*y+p)
    s = .10/np.std(gx); v = np.stack([-gx*s, gy*s, np.ones_like(h)], -1); v /= np.linalg.norm(v, axis=-1, keepdims=True)
    Image.fromarray(np.uint8(v*127.5+127.5)).save(OUT/'lake_normal.jpg', quality=95); h /= h.std()
    Image.fromarray(np.uint8(np.clip(np.array([34, 62, 38])*(1+.10*h[..., None]), 0, 255))).save(OUT/'lake_color.jpg', quality=93); Image.fromarray(np.uint8(np.full((n, n), 18))).save(OUT/'lake_rough.jpg')


def sign(a):
    k, (head, text, *_) = a
    f = lambda s, b='': ImageFont.truetype(f'/usr/share/fonts/truetype/dejavu/DejaVuSans{b}.ttf', s)
    im = Image.new('RGB', (512, 256), (246, 246, 243)); d = ImageDraw.Draw(im); d.rectangle([0, 0, 512, 62], fill=(24, 62, 128)); d.text((28, 12), head, fill=(255, 255, 255), font=f(30, '-Bold'))
    size = 46
    while d.textlength(text, font=f(size)) > 456: size -= 2
    d.text((28, 128), text, fill=(30, 32, 40), font=f(size)); im.save(OUT/f'sign_{k}.png')


def ortho(k):
    i, j = k
    Image.open(DATA/'ortho.jpg').crop((i*4000, (1-j)*4000, (i+1)*4000, (2-j)*4000)).resize((2048, 2048), Image.LANCZOS).save(OUT/f'ortho_{i}{j}_color.jpg', quality=90)


if __name__ == '__main__':
    with Pool(6) as P:
        r = [P.map_async(tint, [('brick_red', 'brick_orange', (170, 102, 76)), ('roof_tile', 'roof_brown', (112, 90, 76))]), P.map_async(window, [0]), P.map_async(lake, [0]), P.map_async(sign, list(enumerate(SIGNS))), P.map_async(ortho, [(i, j) for i in (0, 1) for j in (0, 1)], 1)]
        [x.get() for x in r]
    print(len(list(OUT.iterdir())), 'texturas')
