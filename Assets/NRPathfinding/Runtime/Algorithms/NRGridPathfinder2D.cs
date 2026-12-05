using System;
using System.Collections.Generic;

namespace NRPathfinding
{
    /// <summary>
    /// 方格寻路入口。开关打开走 JPS，关闭走 A*。
    /// 六方向，或八方向的斜向代价不是 Euclidean 时，开关打开也走 A*。
    /// </summary>
    public static class NRGridPathfinder2D
    {
        public static bool SupportsJumpPointSearch(NRMovementRules2D rules)
        {
            if (rules.Topology != NRGridTopology2D.Square4 && rules.Topology != NRGridTopology2D.Square8)
                return false;
            return rules.Topology != NRGridTopology2D.Square8 ||
                rules.DiagonalCostMode == NRDiagonalCostMode2D.Euclidean;
        }

        public static List<int> FindPath(
            INRGraph graph,
            NRWalkabilityData2D data,
            NRPathCorridor2D corridor,
            NRMovementRules2D rules,
            int startId,
            int goalId,
            bool useJumpPointSearch)
        {
            if (graph == null) throw new ArgumentNullException(nameof(graph));
            if (useJumpPointSearch && data != null && SupportsJumpPointSearch(rules))
            {
                List<int> path = NRJumpPointSearch2D.FindPath(
                    data, startId, goalId, corridor, rules.Topology == NRGridTopology2D.Square8, graph);
                return path ?? new List<int>();
            }
            return NRAStar.FindPath(graph, startId, goalId);
        }

        /// <summary>
        /// 把路径写入 destination。A* 使用调用方持有的缓冲区；JPS 仍走原来的搜索。
        /// </summary>
        public static void CopyPath(
            INRGraph graph,
            NRWalkabilityData2D data,
            NRPathCorridor2D corridor,
            NRMovementRules2D rules,
            int startId,
            int goalId,
            bool useJumpPointSearch,
            NRAStar.Buffers astarBuffers,
            List<int> destination)
        {
            if (destination == null) throw new ArgumentNullException(nameof(destination));
            destination.Clear();
            if (useJumpPointSearch && data != null && SupportsJumpPointSearch(rules))
            {
                List<int> path = NRJumpPointSearch2D.FindPath(
                    data, startId, goalId, corridor, rules.Topology == NRGridTopology2D.Square8, graph);
                if (path == null) return;
                for (int i = 0; i < path.Count; i++) destination.Add(path[i]);
                return;
            }
            if (astarBuffers == null) throw new ArgumentNullException(nameof(astarBuffers));
            NRAStar.FindPathInto(graph, startId, goalId, astarBuffers);
            List<int> found = astarBuffers.Path;
            for (int i = 0; i < found.Count; i++) destination.Add(found[i]);
        }
    }
}
