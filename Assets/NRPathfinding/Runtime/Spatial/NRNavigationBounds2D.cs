
using System;
using UnityEngine;

namespace NRPathfinding
{
    /// <summary>
    /// 二维导航地图的世界空间范围。
    /// 使用 XY 平面。
    /// </summary>
    [Serializable]
    public struct NRNavigationBounds2D
    {
        [SerializeField]
        private Vector2 min;

        [SerializeField]
        private Vector2 max;

        public Vector2 Min => min;
        public Vector2 Max => max;

        public Vector2 Size => max - min;

        public NRNavigationBounds2D(
            Vector2 min,
            Vector2 max)
        {
            if (float.IsNaN(min.x) ||
                float.IsNaN(min.y) ||
                float.IsNaN(max.x) ||
                float.IsNaN(max.y) ||
                float.IsInfinity(min.x) ||
                float.IsInfinity(min.y) ||
                float.IsInfinity(max.x) ||
                float.IsInfinity(max.y) ||
                max.x <= min.x ||
                max.y <= min.y)
            {
                throw new ArgumentException(
                    "导航范围必须是有限且宽高大于 0 的区域。");
            }

            this.min = min;
            this.max = max;
        }

        public bool Contains(Vector2 position)
        {
            return position.x >= min.x &&
                   position.x < max.x &&
                   position.y >= min.y &&
                   position.y < max.y;
        }
    }
}
