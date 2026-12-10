#pragma once

#include <stdbool.h>
#include <stdint.h>

#define RUBIK_MAX_SIZE 6

typedef struct
{
   uint8_t size;
   uint8_t stickers[6][RUBIK_MAX_SIZE][RUBIK_MAX_SIZE];
} rubik_cube_t;

bool rubik_cube_reset(rubik_cube_t *cube, uint8_t size);
bool rubik_cube_rotate(rubik_cube_t *cube, uint8_t axis, int layer, int direction);
uint8_t rubik_cube_pixel_piece(uint8_t size, uint8_t pixel);
