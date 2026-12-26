// Removing an app in the App Store packs it into a .zip on the SD card: /sd/apps/<App name>.zip
//   app.txt           what it is (name, about, which program, when it was packed)
//   <program>.bin     the program itself, squeezed (only when the app has a flash slot of its own, e.g. DOOM);
//                     then that flash slot is wiped. Installing unpacks it back into the flash.
// A normal zip: Windows can open it too.
#pragma once
#include <stdbool.h>

typedef void (*appzip_progress_t)(int percent, const char *what);

// part_label NULL = only the description (the app is part of a bigger program, e.g. a game in Games)
bool appzip_pack(const char *name, const char *about, const char *part_label, appzip_progress_t cb);
// 1 = the program is back in the flash, 0 = the zip has no program inside (nothing to do), -1 = failed / no zip
int appzip_unpack(const char *name, const char *part_label, appzip_progress_t cb);
bool appzip_have(const char *name);
void appzip_path(const char *name, char *out, int size);
