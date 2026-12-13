#pragma once
#include <cstdio>
#include <msdfgen.h>
#include <type_traits>
static msdfgen::Range webRange(1);
template<typename T, int N>
static void capture(msdfgen::BitmapConstSection<T,N> image, msdfgen::Range range) {
    image.reorient(msdfgen::Y_DOWNWARD);
    float header[] = {float(image.width), float(image.height), N, float(range.lower), float(range.upper), std::is_same<T,float>::value ? 4.f : 1.f};
    if (FILE *f = fopen("/preview", "wb")) {
        fwrite(header, sizeof header, 1, f);
        for (int y = 0; y < image.height; ++y)
            fwrite(image(0,y), sizeof(T)*N, image.width, f);
        fclose(f);
    }
}
