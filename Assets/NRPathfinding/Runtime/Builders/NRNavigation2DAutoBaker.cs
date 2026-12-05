
using System;
using UnityEngine;

namespace NRPathfinding
{
    /// <summary>
    /// 根据 Collider2D 障碍自动生成基础通行网格。
    /// 仅生成内存数据，不修改人工覆盖。
    /// </summary>
    public static class NRNavigation2DAutoBaker
    {
        public static NRWalkabilityData2D Bake(
            NRGrid2DSpace space,
            int width,
            int height,
            LayerMask obstacleLayers,
            float obstaclePadding = 0f)
        {
            if (width <= 0 || height <= 0)
                throw new ArgumentOutOfRangeException(
                    nameof(width),
                    "网格宽高必须大于 0。");

            if (obstaclePadding < 0f ||
                float.IsNaN(obstaclePadding) ||
                float.IsInfinity(obstaclePadding))
                throw new ArgumentOutOfRangeException(
                    nameof(obstaclePadding));

            if (space.CellSize.x <= 0f ||
                space.CellSize.y <= 0f)
                throw new ArgumentException(
                    "网格空间的 CellSize 必须大于 0。");

            NRWalkabilityData2D result =
                new NRWalkabilityData2D(
                    width, height, false);

            // 同步当前场景中的 Collider2D Transform。
            // 编辑器修改障碍位置后，也能读取到最新位置。
            Physics2D.SyncTransforms();

            Vector2 checkSize = new Vector2(
                space.CellSize.x + obstaclePadding * 2f,
                space.CellSize.y + obstaclePadding * 2f);

            for (int y = 0; y < height; y++)
            {
                for (int x = 0; x < width; x++)
                {
                    Vector2 center =
                        space.GridToWorld(x, y);

                    Collider2D obstacle =
                        Physics2D.OverlapBox(
                            center,
                            checkSize,
                            0f,
                            obstacleLayers.value);

                    result.SetWalkable(
                        x, y, obstacle == null);
                }
            }

            return result;
        }
    }
}
