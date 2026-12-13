# MSDFgen Web UI

A single-file web interface for [MSDFgen](https://github.com/Chlumsky/msdfgen) and [MSDF-Atlas-Gen](https://github.com/Chlumsky/msdf-atlas-gen). Both generators run locally in a WebAssembly worker, even offline.

Try it at **https://chlumsky.github.io/msdfgen-web-ui** !

## Generating distance fields

**Font atlas** packs glyphs from one or more fonts. The text preview uses the same layout as the [Shadron](https://www.arteryengine.com/shadron/) export. Typing in the preview won't change the character set. Missing characters are listed and skipped.

**Single shape** accepts an SVG, a font glyph or an MSDFgen shape description. Convert SVG text and strokes to outlines first. For a glyph, enter a character, a code point such as `U+0041`, or a glyph index such as `g36`.

Drop a file onto the page or try the included fox and Open Sans samples. Changes regenerate the output automatically unless you uncheck **Auto-regenerate**. Click a file in **Output** to download it. To reproduce the result locally, copy the command and run it alongside the input files. For single-shape auto-fit with a miter limit, the command uses the calculated scale and translation.

## Building

Activate the Emscripten SDK and install CMake 3.20+, Ninja and Python 3.10+. The first build downloads the FreeType, libpng and zlib ports.

```sh
git submodule update --init --recursive
emcmake cmake -G Ninja -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build
python compose.py
```

On Windows, `wasm-build.bat` runs the last three steps. For UI changes, just rerun `python compose.py`. It overwrites `index.html`.

Run `node test.cjs` with Node.js 22+ to test the bundled worker. The browser tests (`node test-ui.cjs`) also require Chrome and `playwright-core`.

<details>
<summary>Rebuilding the sample font and artwork</summary>

The build uses the bundled font and WebP files. To recreate them, use the [Open Sans variable font](https://github.com/google/fonts/tree/main/ofl/opensans) and the original PNG artwork (not included).

```sh
python -m fontTools.subset OpenSans-full.ttf --unicodes=U+0020-007E,U+00A0-00FF,U+0152-0153,U+0178,U+2013-2014,U+2018-201A,U+201C-201E,U+2022,U+2026,U+20AC,U+2122 --no-hinting --layout-features=kern --output-file=OpenSans.ttf
cwebp -z 9 -exact -crop 0 128 1920 366 promotion-header.png -o promotion-header.webp
cwebp -z 9 -exact logo.png -o logo.webp
```

</details>

## Licence

[MIT](LICENSE.txt). Open Sans is distributed under the [SIL Open Font License](OpenSans-OFL.txt). The HTML includes third-party notices under **CLI help → Licenses**.
