"""Inline the UI, worker and compiled generators into one offline page."""
from base64 import b64encode
from gzip import compress
from pathlib import Path


def read(path):
    return Path(path).read_text(encoding="utf-8")


licenses = [
    "LICENSE.txt",
    "msdf-atlas-gen/LICENSE.txt",
    "msdf-atlas-gen/msdfgen/LICENSE.txt",
    "msdf-atlas-gen/artery-font-format/LICENSE.txt",
    "skia-license.txt",
    "freetype-license.txt",
    "OpenSans-OFL.txt",
]
notices = [
    "DropXML © 2024 Viktor Chlumsky (MIT)",
    "Portions of this software are copyright © 2024 The FreeType Project "
    "(www.freetype.org). All rights reserved.",
    "Built with Emscripten, libpng and zlib.",
]
notices.extend(name + "\n" + read(name) for name in licenses)
engine = read("build/engine.js") + "\n" + read("worker.js")
wasm = b64encode(compress(Path("build/engine.wasm").read_bytes(), compresslevel=9, mtime=0)).decode()
engine = engine.replace("WASM_BASE64", wasm)
scripts = ["settings.js", "command.js", "preview.js", "presets.js", "app.js"]
app = "\n;\n".join(read(name) for name in scripts)
app = app.replace("/*sample*/", read("sample.svg"))
app = app.replace("FONT_BASE64", b64encode(Path("OpenSans.ttf").read_bytes()).decode())
html = read("body.html").replace("/*style*/", read("style.css"))
html = html.replace("LOGO_BASE64", b64encode(Path("logo.webp").read_bytes()).decode())
# Drop in a finished PNG to override the placeholder artwork and tagline.
if Path("cardgine-banner.png").is_file():
    png = b64encode(Path("cardgine-banner.png").read_bytes()).decode()
    banner = f'<img src="data:image/png;base64,{png}" alt="Cardgine">'
else:
    artwork = "data:image/webp;base64," + b64encode(Path("promotion-header.webp").read_bytes()).decode()
    banner = read("cardgine-banner.svg").replace("promotion-header.webp", artwork)
html = html.replace("<!--BANNER-->", banner)
html = html.replace("/*app*/", app)
html = html.replace("/*engine*/", engine.replace("</script", r"<\/script"))
html = html.replace("/*licenses*/", "\n\n".join(notices))
Path("index.html").write_text(html, encoding="utf-8", newline="\n")
