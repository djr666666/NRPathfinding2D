
#if UNITY_EDITOR
using System;
using UnityEngine;

namespace NRPathfinding.Editor
{
    /// <summary>
    /// 根据图片颜色生成初始导航数据。
    /// 第一版：颜色相似度分类。
    /// </summary>
    public static class NRImageNavigationAnalyzer
    {
        public static NRWalkabilityData2D Analyze(
       Texture2D texture,
       NRGrid2DSpace space,
       int width,
       int height,
       Rect imageWorldRect,
       Color blockedColor,
       float tolerance)
        {
            if (texture == null)
                throw new ArgumentNullException(
                    nameof(texture));

            if (!texture.isReadable)
                throw new InvalidOperationException(
                    "图片必须开启 Read/Write Enabled。");

            if (width <= 0 || height <= 0)
                throw new ArgumentOutOfRangeException(
                    nameof(width));

            if (imageWorldRect.width <= 0f ||
                imageWorldRect.height <= 0f)
                throw new ArgumentException(
                    "图片世界范围无效。");

            if (tolerance < 0f || tolerance > 1f)
                throw new ArgumentOutOfRangeException(
                    nameof(tolerance));

            NRWalkabilityData2D result =
                new NRWalkabilityData2D(
                    width, height, false);

            for (int y = 0; y < height; y++)
            {
                for (int x = 0; x < width; x++)
                {
                    Vector2 world =
                        space.GridToWorld(x, y);

                    // 导航格子中心转换为图片 UV
                    float u =
                        (world.x - imageWorldRect.xMin) /
                        imageWorldRect.width;

                    float v =
                        (world.y - imageWorldRect.yMin) /
                        imageWorldRect.height;

                    // 图片外部默认不可通行
                    if (u < 0f || u >= 1f ||
                        v < 0f || v >= 1f)
                    {
                        result.SetWalkable(
                            x, y, false);
                        continue;
                    }

                    Color pixel =
                        texture.GetPixelBilinear(u, v);

                    // 只比较 RGB，不比较透明度
                    float distance =
                        Vector3.Distance(
                            new Vector3(
                                pixel.r,
                                pixel.g,
                                pixel.b),
                            new Vector3(
                                blockedColor.r,
                                blockedColor.g,
                                blockedColor.b));

                    bool isBlocked =
                        distance <= tolerance;

                    result.SetWalkable(
                        x, y, !isBlocked);
                }
            }

            return result;
        }
    }
}
#endif
