/**
 * @file color_algo.h
 * @brief Hardware-independent package detection and color classification.
 *

 */
#ifndef COLOR_ALGO_H
#define COLOR_ALGO_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    uint16_t c; /* clear */
    uint16_t r;
    uint16_t g;
    uint16_t b;
} ColorRaw_t;

typedef enum { COLOR_NONE = 0, COLOR_RED, COLOR_GREEN, COLOR_BLUE } Color_t;

/* ---- Tuning (measure on the real package) ------------------------------ */
#define COLOR_MIN_CLEAR 50U          /* below: too dark to classify          */
#define COLOR_MARGIN_PERMILLE 80U    /* dominant channel must win by this    */
#define COLOR_PRESENT_PERCENT 40U    /* clear must change by 40 % of empty   */
#define COLOR_PRESENT_MIN_COUNTS 80U /* ... and by at least this many counts */

/** Dominant color, using r/g/b normalized by the clear channel. */
Color_t ColorAlgo_Classify(const ColorRaw_t *c);

/**
 * @brief Is something on the cargo bay?
 * @param clear       current clear value
 * @param empty_clear clear value measured at boot, with the bay empty
 */
bool ColorAlgo_IsPresent(uint16_t clear, uint16_t empty_clear);

const char *ColorAlgo_Name(Color_t color);

#endif /* COLOR_ALGO_H */
