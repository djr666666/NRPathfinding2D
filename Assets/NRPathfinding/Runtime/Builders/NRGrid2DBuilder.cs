
using System;

namespace NRPathfinding
{
    /// <summary>
    /// 二维导航图构建器。
    /// 根据地图数据来源生成 NRGrid2DGraph。
    /// </summary>
    public static class NRGrid2DBuilder
    {
        public static NRGrid2DGraph Build(INRGrid2DSource source)
        {
            if (source == null)
            {
                throw new ArgumentNullException(
                    nameof(source));
            }

            int width = source.Width;
            int height = source.Height;

            if (width <= 0 || height <= 0)
            {
                throw new ArgumentException("地图宽度和高度必须大于 0");
            }

            NRGrid2DGraph graph = new NRGrid2DGraph(width, height);

            for (int y = 0; y < height; y++)
            {
                for (int x = 0; x < width; x++)
                {
                    bool walkable = source.IsWalkable(x, y);

                    graph.SetWalkable(x, y, walkable);
                }
            }

            return graph;
        }
    }
}
