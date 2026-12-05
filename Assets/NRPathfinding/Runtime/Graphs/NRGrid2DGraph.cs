
using System;
using System.Collections.Generic;
using UnityEngine;

namespace NRPathfinding
{
    /// <summary>
    /// 二维规则网格导航图。
    /// 自动生成节点和四方向邻居。
    /// </summary>
    public class NRGrid2DGraph : INRGraph
    {
        private readonly int width;
        private readonly int height;

        // 每个格子是否允许通行
        private readonly bool[] walkable;

        // 四方向偏移
        private static readonly Vector2Int[] Directions =
        {
            new Vector2Int(0, 1),
            new Vector2Int(0, -1),
            new Vector2Int(-1, 0),
            new Vector2Int(1, 0)
        };

        public NRGrid2DGraph(int width, int height)
        {
            if (width <= 0 || height <= 0)
                throw new ArgumentOutOfRangeException(
                    nameof(width),
                    "地图宽高必须大于 0"
                );

            if ((long)width * height > int.MaxValue)
                throw new ArgumentException(
                    "地图节点数量超过 int 索引范围"
                );

            this.width = width;
            this.height = height;

            walkable = new bool[width * height];

            // 默认所有格子都可以走
            for (int i = 0; i < walkable.Length; i++)
            {
                walkable[i] = true;
            }
        }

        // 二维格子坐标转换为节点 ID
        public int GetNodeId(int x, int y)
        {
            if (!IsInside(x, y))
                throw new ArgumentOutOfRangeException(
                    nameof(x),
                    "格子坐标超出地图范围"
                );

            return y * width + x;
        }

        // 节点 ID 转换为二维格子坐标
        public Vector2Int GetGridPosition(int nodeId)
        {
            ValidateNodeId(nodeId);

            int x = nodeId % width;
            int y = nodeId / width;

            return new Vector2Int(x, y);
        }

        // 设置格子是否可以走
        public void SetWalkable(int x, int y, bool value)
        {
            int id = GetNodeId(x, y);
            walkable[id] = value;
        }


        /// <summary>
        /// 查询指定节点是否允许通行。
        /// </summary>
        public bool IsWalkable(int nodeId)
        {
            ValidateNodeId(nodeId);
            return walkable[nodeId];
        }


        // 检查格子是否在地图范围内
        private bool IsInside(int x, int y)
        {
            return x >= 0 && x < width &&
                   y >= 0 && y < height;
        }

        private void ValidateNodeId(int nodeId)
        {
            if (nodeId < 0 || nodeId >= walkable.Length)
                throw new ArgumentOutOfRangeException(
                    nameof(nodeId)
                );
        }

        // 实现 INRGraph：获取节点
        public NRNode GetNode(int nodeId)
        {
            ValidateNodeId(nodeId);
            return new NRNode(nodeId);
        }

        // 实现 INRGraph：自动查询合法邻居
        public void GetEdges(
            int nodeId,
            List<NREdge> results)
        {
            if (results == null)
                throw new ArgumentNullException(nameof(results));

            results.Clear();
            ValidateNodeId(nodeId);

            // 当前格子不可走，就没有出边
            if (!walkable[nodeId])
                return;

            Vector2Int current = GetGridPosition(nodeId);

            foreach (Vector2Int direction in Directions)
            {
                int nextX = current.x + direction.x;
                int nextY = current.y + direction.y;

                // 超出地图范围
                if (!IsInside(nextX, nextY))
                    continue;

                int nextId = GetNodeId(nextX, nextY);

                // 邻居是障碍
                if (!walkable[nextId])
                    continue;

                // 合法邻居，移动代价为 1
                results.Add(new NREdge(nextId, 1f));
            }
        }

        // 实现 INRGraph：估算剩余代价
        public float Heuristic(
            int fromNodeId,
            int goalNodeId)
        {
            Vector2Int from = GetGridPosition(fromNodeId);
            Vector2Int goal = GetGridPosition(goalNodeId);

            // 四方向网格使用曼哈顿距离
            return Mathf.Abs(from.x - goal.x)
                 + Mathf.Abs(from.y - goal.y);
        }
    }
}
