using System;
using System.Collections.Generic;
using UnityEngine;

namespace NRPathfinding
{
    /// <summary>方格四方向、方格八方向、错行六邻接原型。</summary>
    public enum NRGridTopology2D { Square4 = 0, Square8 = 1, Hex6 = 2 }
    public enum NRDiagonalCostMode2D { Euclidean = 0, EqualToStraight = 1 }
    public enum NRCornerRule2D { Strict = 0, Loose = 1 }

    [Serializable]
    public struct NRMovementRules2D
    {
        public NRGridTopology2D Topology;
        public bool AllowDiagonal;
        public NRCornerRule2D CornerRule;
        public NRDiagonalCostMode2D DiagonalCostMode;
        public static NRMovementRules2D FourWay => new NRMovementRules2D {
            Topology = NRGridTopology2D.Square4, AllowDiagonal = false, CornerRule = NRCornerRule2D.Strict,
            DiagonalCostMode = NRDiagonalCostMode2D.Euclidean
        };
    }

    /// <summary>Configured adjacency graph. No UnityEditor dependency.
    /// Strict corner rule: both orthogonal neighbors must be traversable.
    /// Loose corner rule: at least one must be traversable.
    /// Note: this checks grid occupancy, not an agent's physical radius.
    /// </summary>
    public sealed class NRConfiguredGrid2DGraph : INRGraph
    {
        private readonly NRWalkabilityData2D data;
        private readonly Vector2 cellSize;
        private readonly NRMovementRules2D rules;
        private readonly int width, height;
        private static readonly int[] Dx = { 1, -1, 0, 0, 1, 1, -1, -1 };
        private static readonly int[] Dy = { 0, 0, 1, -1, 1, -1, 1, -1 };

        public NRConfiguredGrid2DGraph(NRWalkabilityData2D data, Vector2 cellSize, NRMovementRules2D rules)
        {
            if (data == null) throw new ArgumentNullException(nameof(data));
            if (cellSize.x <= 0 || cellSize.y <= 0 || float.IsNaN(cellSize.x) || float.IsNaN(cellSize.y))
                throw new ArgumentException("Invalid cell size", nameof(cellSize));
            this.data = data;
            this.cellSize = cellSize;
            this.rules = rules;
            width = data.Width; height = data.Height;
        }

        public NRNode GetNode(int nodeId)
        {
            if (nodeId < 0 || nodeId >= width * height) throw new ArgumentOutOfRangeException(nameof(nodeId));
            return new NRNode(nodeId);
        }

        public void GetEdges(int nodeId, List<NREdge> results)
        {
            if (results == null) throw new ArgumentNullException(nameof(results));
            results.Clear();
            if (nodeId < 0 || nodeId >= width * height) return;
            int x = nodeId % width, y = nodeId / width;
            if (!data.IsWalkable(x, y)) return;
            if (rules.Topology == NRGridTopology2D.Hex6)
            {
                // odd-r offset hex neighbors: even rows shift left, odd rows shift right.
                int shift = (y & 1) == 0 ? -1 : 1;
                int[] hx = { x-1, x+1, x, x+shift, x, x+shift };
                int[] hy = { y, y, y-1, y-1, y+1, y+1 };
                for(int j=0;j<6;j++)
                    if(CanWalk(hx[j],hy[j]))
                        results.Add(new NREdge(hy[j]*width+hx[j], (j < 2 ? cellSize.x : Mathf.Sqrt(cellSize.x * cellSize.x * 0.25f + cellSize.y * cellSize.y * 0.5625f))));
                return;
            }
            for (int i = 0; i < (rules.Topology == NRGridTopology2D.Square8 ? 8 : 4); i++)
            {
                int nx = x + Dx[i], ny = y + Dy[i];
                if (!CanWalk(nx, ny)) continue;
                bool diagonal = i >= 4;
                if (diagonal)
                {
                    bool sideX = CanWalk(nx, y), sideY = CanWalk(x, ny);
                    if (rules.CornerRule == NRCornerRule2D.Strict ? !(sideX && sideY) : !(sideX || sideY))
                        continue;
                }
                float cost = diagonal
                    ? (rules.DiagonalCostMode == NRDiagonalCostMode2D.EqualToStraight
                        ? Mathf.Min(cellSize.x, cellSize.y)
                        : Mathf.Sqrt(cellSize.x * cellSize.x + cellSize.y * cellSize.y))
                    : (Dx[i] != 0 ? cellSize.x : cellSize.y);
                results.Add(new NREdge(ny * width + nx, cost));
            }
        }

        public float Heuristic(int fromNodeId, int goalNodeId)
        {
            int dx = Mathf.Abs(fromNodeId % width - goalNodeId % width);
            int dy = Mathf.Abs(fromNodeId / width - goalNodeId / width);
            float a = cellSize.x, b = cellSize.y;
            if (rules.Topology == NRGridTopology2D.Hex6)
            {
                // Offset coordinates to axial cube-distance lower bound.
                int x1=fromNodeId%width,y1=fromNodeId/width;
                int x2=goalNodeId%width,y2=goalNodeId/width;
                int q1=x1-(y1-(y1&1))/2, q2=x2-(y2-(y2&1))/2;
                int dq=q1-q2, dr=y1-y2;
                return Mathf.Max(Mathf.Abs(dq),Mathf.Max(Mathf.Abs(dr),Mathf.Abs(dq+dr))) * Mathf.Min(a, Mathf.Sqrt(a*a*0.25f+b*b*0.5625f));
            }
            if (rules.Topology != NRGridTopology2D.Square8) return dx * a + dy * b;
            if (rules.DiagonalCostMode == NRDiagonalCostMode2D.EqualToStraight)
                return Mathf.Max(dx, dy) * Mathf.Min(a, b); // admissible even for rectangular cells
            int diagonal = Mathf.Min(dx, dy);
            float d = Mathf.Sqrt(a * a + b * b);
            // Octile-like admissible bound for rectangular cells and custom diagonal cost.
            return diagonal * Mathf.Min(d, a + b) + (dx - diagonal) * a + (dy - diagonal) * b;
        }

        private bool CanWalk(int x, int y) => x >= 0 && y >= 0 && x < width && y < height && data.IsWalkable(x, y);
    }
}
