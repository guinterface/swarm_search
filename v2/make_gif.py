"""Record the replay page (replay/index.html) as an animated GIF for the README: python3 make_gif.py [--out media/replay.gif]"""
import argparse, asyncio, io, os
from PIL import Image
from playwright.async_api import async_playwright
HERE = os.path.dirname(os.path.abspath(__file__))
PAGE = 'index.html'

async def grab(out, t_end, step, width):
    frames = []
    async with async_playwright() as p:
        b = await p.chromium.launch(args=['--use-gl=swiftshader', '--enable-unsafe-swiftshader'])
        pg = await b.new_page(viewport=dict(width=1400, height=900))
        await pg.goto('file://' + os.path.join(HERE, 'replay', PAGE)); await pg.wait_for_timeout(4000)
        await pg.evaluate("document.getElementById('caption').style.display='none'"); await pg.wait_for_timeout(500)
        t = 0.0
        while t <= t_end:
            await pg.evaluate(f"(()=>{{const s=document.getElementById('seek');s.value={t};s.dispatchEvent(new Event('input'))}})()")
            await pg.wait_for_timeout(120)
            png = await pg.screenshot(clip=dict(x=20, y=20, width=1360, height=800))
            im = Image.open(io.BytesIO(png)).convert('RGB'); im = im.resize((width, int(im.height * width / im.width)), Image.LANCZOS)
            frames.append(im.quantize(colors=255, method=Image.FASTOCTREE, dither=Image.Dither.NONE)); t += step
        await b.close()
    frames[0].save(out, save_all=True, append_images=frames[1:] + [frames[-1]] * 15, duration=100, loop=0, optimize=True)
    print('wrote', out, len(frames), 'frames', os.path.getsize(out) // 1024, 'KB')

if __name__ == '__main__':
    ap = argparse.ArgumentParser(); ap.add_argument('--out', default=os.path.join(HERE, 'media', 'replay.gif'))
    ap.add_argument('--end', type=float, default=145); ap.add_argument('--step', type=float, default=1.0); ap.add_argument('--width', type=int, default=900)
    ap.add_argument('--page', default='index.html')
    a = ap.parse_args(); PAGE = a.page; asyncio.run(grab(a.out, a.end, a.step, a.width))
