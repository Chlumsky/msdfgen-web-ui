#pragma once
#include <emscripten.h>
#include "msdf-atlas-gen.h"

namespace web {
using namespace msdf_atlas;
// Each worker run gets a new Wasm instance. Keep the packed geometry for
// subsequent text edits so the upstream layout function can run independently.
static std::vector<GlyphGeometry> glyphs;
static std::vector<FontGeometry> fonts;
static ImageType type;
static int width, height;
static msdfgen::Range range(1);
static bool floating;

static std::string read(const char *path) {
    std::string result;
    if (FILE *f = fopen(path, "rb")) {
        int c;
        while ((c = fgetc(f)) != EOF) result.push_back(char(c));
        fclose(f);
    }
    return result;
}

extern "C" EMSCRIPTEN_KEEPALIVE int layoutText() {
    std::vector<unicode_t> text;
    utf8Decode(text, read("/text").c_str());
    text.push_back(0);
    FILE *missing = fopen("/missing", "w");
    for (unicode_t c : text) {
        if (!c || c == '\n' || c == '\r') continue;
        bool found = false;
        for (const auto &font : fonts)
            if (font.getGlyph(c)) { found = true; break; }
        if (!found) fprintf(missing, "%u ", c);
    }
    fclose(missing);
    const auto name = read("/image");
    return generateShadronPreview(fonts.data(), fonts.size(), type, width, height, range,
        text.data(), name.empty() ? nullptr : name.c_str(), floating, "layout.shadron");
}
}
