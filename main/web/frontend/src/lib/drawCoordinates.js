/**
 * Map a grid cell viewed from the right, front, or top into a cube voxel.
 * @param {number} axis
 * @param {number} layer
 * @param {number} index
 */
export function drawCoordinates(axis, layer, index) {
  const row = Math.floor(index / 8);
  const column = index % 8;
  return {
    x: axis === 0 ? layer : column,
    y: axis === 0 ? column : axis === 1 ? layer : 7 - row,
    z: axis === 2 ? layer : 7 - row
  };
}
