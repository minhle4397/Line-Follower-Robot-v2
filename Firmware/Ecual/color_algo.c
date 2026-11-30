/**
 * @file color_algo.c
 */
#include "color_algo.h"

Color_t ColorAlgo_Classify(const ColorRaw_t *c) {
    if ((c == 0) || (c->c < COLOR_MIN_CLEAR)) {
        return COLOR_NONE;
    }
    /* Normalize by the clear channel: independent of distance and light level. */
    const uint32_t r = ((uint32_t)c->r * 1000U) / c->c;
    const uint32_t g = ((uint32_t)c->g * 1000U) / c->c;
    const uint32_t b = ((uint32_t)c->b * 1000U) / c->c;

    if ((r > (g + COLOR_MARGIN_PERMILLE)) && (r > (b + COLOR_MARGIN_PERMILLE))) {
        return COLOR_RED;
    }
    if ((g > (r + COLOR_MARGIN_PERMILLE)) && (g > (b + COLOR_MARGIN_PERMILLE))) {
        return COLOR_GREEN;
    }
    if ((b > (r + COLOR_MARGIN_PERMILLE)) && (b > (g + COLOR_MARGIN_PERMILLE))) {
        return COLOR_BLUE;
    }
    return COLOR_NONE;
}

bool ColorAlgo_IsPresent(uint16_t clear, uint16_t empty_clear) {
    const uint32_t diff =
        (clear > empty_clear) ? (uint32_t)(clear - empty_clear) : (uint32_t)(empty_clear - clear);
    uint32_t threshold = ((uint32_t)empty_clear * COLOR_PRESENT_PERCENT) / 100U;
    if (threshold < COLOR_PRESENT_MIN_COUNTS) {
        threshold = COLOR_PRESENT_MIN_COUNTS;
    }
    return diff >= threshold;
}

const char *ColorAlgo_Name(Color_t color) {
    switch (color) {
    case COLOR_RED:
        return "red";
    case COLOR_GREEN:
        return "green";
    case COLOR_BLUE:
        return "blue";
    case COLOR_NONE:
    default:
        return "none";
    }
}
