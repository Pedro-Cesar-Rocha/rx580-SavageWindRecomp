// Gameplay > Sharper text (runtime/nvn/text_upscale.c): the game's bitmap font sheets, enlarged.
#pragma once
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// A font sheet of the game, as stored in its archive: its texture will hold these bytes (fs.c, when the RomFS opens)
void text_sheet_add(const uint8_t *sheet, size_t bytes);
int text_sheet_count(void);
// The texture memory at texels is one of those sheets
bool text_sheet_known(const uint8_t *texels, size_t bytes);

// Gameplay > Sharper menus: the same for the menus' one-channel textures in the game's layout archives
void menu_tex_add(const uint8_t *texels, size_t bytes);
int menu_tex_count(void);
bool menu_tex_known(const uint8_t *texels, size_t bytes);

// What a sheet's texels are, so how they are enlarged
enum {
    TEXT_UP_SMOOTH,    // shapes and glows: only interpolated
    TEXT_UP_EDGES,     // a coverage: its edges are drawn again
    TEXT_UP_OUTLINED,  // letters over their outlines (NormalS_00: 0 nothing, 128 the outline, 255 the letter): both edges
};
// src: w x h texels, tightly packed. dst: room for (w * scale) x (h * scale) texels. scale: 2 to 4. mode: TEXT_UP_*.
bool text_upscale(const uint8_t *src, uint32_t w, uint32_t h, uint32_t scale, int mode, uint8_t *dst);
