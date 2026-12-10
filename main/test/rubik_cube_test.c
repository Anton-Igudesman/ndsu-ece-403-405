#include <assert.h>
#include <stdio.h>
#include <string.h>

#include "../led/effects/rubik_cube.h"

int main(void)
{
   const uint8_t expected[5][6] = {
      {0, 0, 0, 1, 1, 1}, {0, 0, 1, 1, 2, 2},
      {0, 1, 1, 2, 2, 3}, {0, 1, 2, 2, 3, 4},
      {0, 1, 2, 3, 4, 5}
   };
   for (uint8_t size = 2; size <= 6; size++)
   {
      rubik_cube_t solved;
      assert(rubik_cube_reset(&solved, size));
      for (uint8_t p = 0; p < 6; p++)
         assert(rubik_cube_pixel_piece(size, p) == expected[size - 2][p]);

      /* Give every sticker a distinct value to detect orientation mistakes. */
      for (int face = 0; face < 6; face++)
         for (int u = 0; u < size; u++)
            for (int v = 0; v < size; v++)
               solved.stickers[face][u][v] = (uint8_t)(face * 36 + u * 6 + v);

      for (int axis = 0; axis < 3; axis++)
      {
         for (int layer = -1; layer < size; layer++)
         {
            rubik_cube_t cube = solved;
            assert(rubik_cube_rotate(&cube, axis, layer, 1));
            assert(rubik_cube_rotate(&cube, axis, layer, -1));
            assert(memcmp(&cube, &solved, sizeof(cube)) == 0);
            for (int turn = 0; turn < 4; turn++)
               assert(rubik_cube_rotate(&cube, axis, layer, 1));
            assert(memcmp(&cube, &solved, sizeof(cube)) == 0);
         }
      }

      rubik_cube_t cube;
      assert(rubik_cube_reset(&cube, size));
      /* Positive X moves the front of the right layer to the bottom. */
      assert(rubik_cube_rotate(&cube, 0, size - 1, 1));
      for (int u = 0; u < size; u++)
      {
         assert(cube.stickers[4][size - 1][u] == 2);
         assert(cube.stickers[2][u][size - 1] == 5);
      }

      const struct { int axis, direction, source, target; } flips[] = {
         {0, -1, 2, 5}, {0, 1, 2, 4},
         {1, -1, 5, 0}, {1, 1, 5, 1},
         {2, -1, 2, 0}, {2, 1, 2, 1}
      };
      for (size_t i = 0; i < sizeof(flips) / sizeof(flips[0]); i++)
      {
         assert(rubik_cube_reset(&cube, size));
         assert(rubik_cube_rotate(&cube, flips[i].axis, -1, flips[i].direction));
         for (int u = 0; u < size; u++)
            for (int v = 0; v < size; v++)
               assert(cube.stickers[flips[i].target][u][v] == flips[i].source);
      }

      rubik_cube_t original = solved;
      for (int i = 0; i < 80; i++)
         assert(rubik_cube_rotate(&solved, i % 3, (i * 7) % size, i % 2 ? 1 : -1));
      for (int i = 79; i >= 0; i--)
         assert(rubik_cube_rotate(&solved, i % 3, (i * 7) % size, i % 2 ? -1 : 1));
      assert(memcmp(&solved, &original, sizeof(solved)) == 0);
      assert(!rubik_cube_rotate(&cube, 0, size, 1));
      assert(!rubik_cube_rotate(&cube, 3, 0, 1));
      assert(!rubik_cube_rotate(&cube, 0, 0, 0));
   }
   assert(rubik_cube_pixel_piece(7, 0) == UINT8_MAX);
   assert(rubik_cube_pixel_piece(3, 6) == UINT8_MAX);
   puts("Rubik cube tests passed");
   return 0;
}
