#include "rubik_cube.h"

#include <string.h>

bool rubik_cube_reset(rubik_cube_t *cube, uint8_t size)
{
   if (cube == NULL || size < 2 || size > RUBIK_MAX_SIZE) return false;
   memset(cube, 0, sizeof(*cube));
   cube->size = size;
   for (int face = 0; face < 6; face++)
      for (int u = 0; u < size; u++)
         for (int v = 0; v < size; v++)
            cube->stickers[face][u][v] = (uint8_t)face;
   return true;
}

/* A layer of -1 rotates the entire cube. Directions are right-hand rotations. */
bool rubik_cube_rotate(rubik_cube_t *cube, uint8_t axis, int layer, int direction)
{
   if (cube == NULL || cube->size < 2 || cube->size > RUBIK_MAX_SIZE ||
      axis > 2 || layer < -1 || layer >= cube->size ||
      (direction != 1 && direction != -1)) return false;

   rubik_cube_t next = *cube;
   int last = cube->size - 1;
   int a = (axis + 1) % 3;
   int b = (axis + 2) % 3;

   for (int face = 0; face < 6; face++)
   {
      int normal_axis = face / 2;
      int u_axis = (normal_axis + 1) % 3;
      int v_axis = (normal_axis + 2) % 3;
      for (int u = 0; u <= last; u++)
      {
         for (int v = 0; v <= last; v++)
         {
            int p[3] = {0, 0, 0};
            int normal[3] = {0, 0, 0};
            p[normal_axis] = (face % 2) ? last : 0;
            p[u_axis] = u;
            p[v_axis] = v;
            normal[normal_axis] = (face % 2) ? 1 : -1;
            if (layer >= 0 && p[axis] != layer) continue;

            int old_a = p[a];
            int old_normal_a = normal[a];
            if (direction == 1)
            {
               p[a] = last - p[b];
               p[b] = old_a;
               normal[a] = -normal[b];
               normal[b] = old_normal_a;
            }
            else
            {
               p[a] = p[b];
               p[b] = last - old_a;
               normal[a] = normal[b];
               normal[b] = -old_normal_a;
            }

            int new_axis = normal[0] ? 0 : (normal[1] ? 1 : 2);
            int new_face = 2 * new_axis + (normal[new_axis] > 0);
            int new_u = (new_axis + 1) % 3;
            int new_v = (new_axis + 2) % 3;
            next.stickers[new_face][p[new_u]][p[new_v]] = cube->stickers[face][u][v];
         }
      }
   }
   *cube = next;
   return true;
}

uint8_t rubik_cube_pixel_piece(uint8_t size, uint8_t pixel)
{
   static const uint8_t widths[5][6] = {
      {3, 3}, {2, 2, 2}, {1, 2, 2, 1}, {1, 1, 2, 1, 1}, {1, 1, 1, 1, 1, 1}
   };
   if (size < 2 || size > 6 || pixel >= 6) return UINT8_MAX;
   for (uint8_t piece = 0; piece < size; piece++)
   {
      if (pixel < widths[size - 2][piece]) return piece;
      pixel -= widths[size - 2][piece];
   }
   return UINT8_MAX;
}
