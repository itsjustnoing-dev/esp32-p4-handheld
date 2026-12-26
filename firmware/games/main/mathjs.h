// A small JavaScript for Math Music: bytebeat / floatbeat formulas and "funcbeat" code (like Bytebeat Studio makes:
// MIDI songs with var, arrays, arrow functions, for loops, and sound files as one long "...".charCodeAt(t) text).
//
// Everything of one mj_t runs in ONE task (it is not thread safe): Math Music's sound helper task.
// The task needs a big stack (the formula is worked out by calling itself): 96 KB.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

enum { MJ_BYTE = 0, MJ_SIGNED, MJ_FLOAT, MJ_FUNC, MJ_AUTO };

typedef struct mj mj_t;

// Reads the code and gets it ready. mode: MJ_AUTO = funcbeat when the code has "return", else bytebeat.
// rate = t's per second (funcbeat: given to the function as its 2nd argument). The text is not needed afterwards.
// NULL = a mistake: the reason is in err.
mj_t *mj_load(const char *src, size_t len, int mode, int rate, char *err, int errlen);
void mj_free(mj_t *m);

// One sample. Bytebeat: t = 0, 1, 2...  Funcbeat: t = the time in seconds. The answer as JavaScript gives it (NaN can be).
double mj_sample(mj_t *m, double t);

int mj_mode(const mj_t *m);                  // what it turned out to be (MJ_AUTO decided)
bool mj_uses_xy(const mj_t *m);              // x / y (the joystick) are in it
const char *mj_info(const mj_t *m);          // "MIDI song: 6 instruments, 2300 notes" or ""
double mj_length(const mj_t *m);             // seconds (MIDI songs), 0 = no end
bool mj_native(const mj_t *m);               // the fast way (a Bytebeat Studio MIDI song)
const char *mj_runtime_error(mj_t *m);       // the last mistake while playing ("" = none); reading it clears it
uint32_t mj_biggest_text(const mj_t *m);     // the longest "..." in the code (sound data), in letters

extern volatile double mj_x, mj_y;           // the joystick, 0..255

int mj_selftest(void);                       // number of failed tests (prints every test)
