
using System;

namespace NRPathfinding
{
    /// <summary>
    /// 二维导航网格的可通行数据。
    /// true 表示可通行，false 表示不可通行。
    /// </summary>
    public sealed class NRWalkabilityData2D : INRGrid2DSource
    {
        private readonly bool[] walkable;

        public int Width { get; }
        public int Height { get; }

        public int CellCount => walkable.Length;

        public NRWalkabilityData2D(
            int width,
            int height,
            bool defaultWalkable = false)
        {
            if (width <= 0 || height <= 0)
            {
                throw new ArgumentOutOfRangeException(
                    nameof(width),
                    "地图宽度和高度必须大于 0。");
            }

            Width = width;
            Height = height;

            walkable = new bool[checked(width * height)];

            if (defaultWalkable)
            {
                Array.Fill(walkable, true);
            }
        }

        public bool IsInside(int x, int y)
        {
            return x >= 0 && x < Width &&
                   y >= 0 && y < Height;
        }

        private int GetIndex(int x, int y)
        {
            if (!IsInside(x, y))
            {
                throw new ArgumentOutOfRangeException(
                    nameof(x),
                    $"格子坐标 ({x},{y}) 超出地图范围。");
            }

            return y * Width + x;
        }

        public bool IsWalkable(int x, int y)
        {
            return walkable[GetIndex(x, y)];
        }

        public void SetWalkable(
            int x,
            int y,
            bool value)
        {
            walkable[GetIndex(x, y)] = value;
        }

        public void Fill(bool value)
        {
            Array.Fill(walkable, value);
        }
    }
}
