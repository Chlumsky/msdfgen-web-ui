#pragma once
#include <msdfgen.h>
#include <cstdio>

static void fitMiters(const msdfgen::Shape &shape, int w, int h, double outer, bool pixels,
                      msdfgen::Vector2 &scale, msdfgen::Vector2 &translation, double &avgScale) {
    FILE *file = fopen("/miter", "r");
    if (!file) return;
    double limit = 0;
    int parsed = fscanf(file, "%lf", &limit);
    fclose(file);
    if (!parsed || limit <= 1 || outer <= 0 || scale.x <= 0) return;
    // The pixel border in shape units depends on the fitted scale. Search
    // between zero and the ordinary fit for the largest non-clipping scale.
    double lo = 0, hi = scale.x;
    for (int i = 0; i < 40; ++i) {
        const double s = .5*(lo+hi);
        auto box = shape.getBounds(pixels ? outer/s : outer, limit);
        if ((box.r-box.l)*s <= w && (box.t-box.b)*s <= h) lo = s;
        else hi = s;
    }
    if (!lo) return;
    auto box = shape.getBounds(pixels ? outer/lo : outer, limit);
    scale = avgScale = lo;
    translation.set(.5*(w/lo-box.l-box.r), .5*(h/lo-box.b-box.t));
    if (FILE *out = fopen("/frame", "w")) {
        fprintf(out, "%.17g %.17g %.17g", lo, translation.x, translation.y);
        fclose(out);
    }
}
