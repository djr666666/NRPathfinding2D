using System;
using UnityEngine;

namespace NRPathfinding
{
    /// <summary>
    /// 尖顶六边形（Pointy Top），Odd-R 奇数行右移半格。
    /// 单元宽高是六边形外接矩形的像素宽高，不是世界坐标。
    /// 图形、点击定位、烘焙采样必须使用本类相同的坐标规则。
    /// </summary>
    public static class NRHexGrid2DGeometry
    {
        public static Vector2 Center(int col, int row, float pixelWidth, float pixelHeight)
        {
            return new Vector2((col + 0.5f + ((row & 1) == 1 ? 0.5f : 0f)) * pixelWidth,
                (0.5f + 0.75f * row) * pixelHeight);
        }

        public static Vector2[] Corners(Vector2 center, float width, float height)
        {
            return new[] {
                center + new Vector2(0f, -height * 0.5f),
                center + new Vector2(width * 0.5f, -height * 0.25f),
                center + new Vector2(width * 0.5f, height * 0.25f),
                center + new Vector2(0f, height * 0.5f),
                center + new Vector2(-width * 0.5f, height * 0.25f),
                center + new Vector2(-width * 0.5f, -height * 0.25f)
            };
        }

        public static bool Contains(Vector2 pixel, Vector2 center, float width, float height)
        {
            float dx = Mathf.Abs(pixel.x - center.x);
            float dy = Mathf.Abs(pixel.y - center.y);
            return dx <= width * 0.5f && dy <= height * 0.5f - dx * height / (2f * width);
        }

        public static Vector2Int PixelToCell(Vector2 pixel, int cols, int rows, float width, float height)
        {
            // 检查最近的行及左右候选格；不要直接四舍五入 XY。
            int rowApprox = Mathf.RoundToInt((pixel.y / height - 0.5f) / 0.75f);
            float best = float.PositiveInfinity;
            Vector2Int result = new Vector2Int(-1, -1);
            for (int row = Mathf.Max(0, rowApprox - 2); row <= Mathf.Min(rows - 1, rowApprox + 2); row++)
            {
                float shift = ((row & 1) == 1 ? 0.5f : 0f);
                int colApprox = Mathf.RoundToInt(pixel.x / width - 0.5f - shift);
                for (int col = Mathf.Max(0, colApprox - 2); col <= Mathf.Min(cols - 1, colApprox + 2); col++)
                {
                    Vector2 c = Center(col, row, width, height);
                    if (!Contains(pixel, c, width, height)) continue;
                    float dist = (pixel - c).sqrMagnitude;
                    if (dist < best) { best = dist; result = new Vector2Int(col, row); }
                }
            }
            return result;
        }

        public static int CalculateRows(int imageHeight, int hexHeight)
        {
            return Mathf.Max(1, Mathf.CeilToInt((imageHeight / (float)hexHeight - 0.5f) / 0.75f) + 1);
        }
    }
}
