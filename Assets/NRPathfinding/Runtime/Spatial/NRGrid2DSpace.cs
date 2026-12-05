
using System;
using UnityEngine;

namespace NRPathfinding
{
    /// <summary>
    /// 二维导航网格的世界空间映射。
    /// Origin 为网格左下角边界。
    /// </summary>
    [Serializable]
    public struct NRGrid2DSpace
    {
        [SerializeField]
        private Vector2 origin;

        [SerializeField]
        private Vector2 cellSize;

        public Vector2 Origin => origin;
        public Vector2 CellSize => cellSize;

        public NRGrid2DSpace(
            Vector2 origin,
            Vector2 cellSize)
        {
            if (cellSize.x <= 0f ||
                cellSize.y <= 0f ||
                float.IsNaN(cellSize.x) ||
                float.IsNaN(cellSize.y) ||
                float.IsInfinity(cellSize.x) ||
                float.IsInfinity(cellSize.y))
            {
                throw new ArgumentOutOfRangeException(
                    nameof(cellSize),
                    "格子尺寸必须是有限的正数。");
            }

            this.origin = origin;
            this.cellSize = cellSize;
        }

        public Vector2 GridToWorld(int x, int y)
        {
            return new Vector2(
                origin.x + (x + 0.5f) * cellSize.x,
                origin.y + (y + 0.5f) * cellSize.y
            );
        }

        public Vector2Int WorldToGrid(Vector2 world)
        {
            Vector2 local = world - origin;

            return new Vector2Int(
                Mathf.FloorToInt(local.x / cellSize.x),
                Mathf.FloorToInt(local.y / cellSize.y)
            );
        }

        public bool Contains(
            Vector2 world,
            int width,
            int height)
        {
            if (width <= 0 || height <= 0)
                return false;

            Vector2Int grid = WorldToGrid(world);

            return grid.x >= 0 &&
                   grid.x < width &&
                   grid.y >= 0 &&
                   grid.y < height;
        }


        public Vector2Int CalculateGridSize(
            NRNavigationBounds2D bounds)
        {
            Vector2 size = bounds.Size;

            int width = Mathf.CeilToInt(
                size.x / cellSize.x
            );

            int height = Mathf.CeilToInt(
                size.y / cellSize.y
            );

            return new Vector2Int(width, height);
        }

    }
}
