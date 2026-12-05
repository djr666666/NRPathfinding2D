
using System;
using System.Collections.Generic;

namespace NRPathfinding
{
    /// <summary>
    /// 通用 A* 寻路算法。
    /// 不依赖 2D 或 3D 地图类型。
    /// </summary>
    public static class NRAStar
    {
        public static float CalculateG(float currentG,NREdge edge)
        {
            if (edge.Cost < 0f ||
                float.IsNaN(edge.Cost) ||
                float.IsInfinity(edge.Cost))
            {
                throw new ArgumentException(
                    "边代价必须是有限的非负数"
                );
            }

            return currentG + edge.Cost;
        }

        public static float CalculateH(INRGraph graph,int currentNodeId,int goalNodeId)
        {
            if (graph == null)
                throw new ArgumentNullException(nameof(graph));

            float h = graph.Heuristic(
                currentNodeId, goalNodeId);

            if (h < 0f ||
                float.IsNaN(h) ||
                float.IsInfinity(h))
            {
                throw new ArgumentException(
                    "启发式必须是有限的非负数"
                );
            }

            return h;
        }

        public static float CalculateF(float g, float h)
        {
            return g + h;
        }

        /// <summary>
        /// 可反复使用的搜索工作区。Clear 只清内容，容量留下来，避免每次寻路都新建表。
        /// </summary>
        public sealed class Buffers
        {
            internal readonly MinHeap Open = new MinHeap();
            internal readonly HashSet<int> Closed = new HashSet<int>();
            internal readonly Dictionary<int, float> GScore = new Dictionary<int, float>();
            internal readonly Dictionary<int, int> CameFrom = new Dictionary<int, int>();
            internal readonly Dictionary<int, float> HCache = new Dictionary<int, float>();
            internal readonly List<NREdge> Neighbors = new List<NREdge>(8);
            internal readonly List<int> Path = new List<int>();

            public void Reset()
            {
                Open.Clear();
                Closed.Clear();
                GScore.Clear();
                CameFrom.Clear();
                HCache.Clear();
                Neighbors.Clear();
                Path.Clear();
            }
        }

        /// <summary>
        /// 从起点搜索到终点。
        /// 成功返回节点 ID 路径；
        /// 失败返回空列表。
        /// </summary>
        public static List<int> FindPath(INRGraph graph,int startNodeId,int goalNodeId)
        {
            Buffers buffers = new Buffers();
            FindPathInto(graph, startNodeId, goalNodeId, buffers);
            return buffers.Path;
        }

        /// <summary>
        /// 把路径写入 buffers.Path。调用方若要留下这条路径，必须在下一次搜索前自己拷走。
        /// </summary>
        public static void FindPathInto(INRGraph graph, int startNodeId, int goalNodeId, Buffers buffers)
        {
            if (graph == null)
                throw new ArgumentNullException(nameof(graph));
            if (buffers == null)
                throw new ArgumentNullException(nameof(buffers));

            // 当前实现要求起终点 ID 存在于图中。
            graph.GetNode(startNodeId);
            graph.GetNode(goalNodeId);
            buffers.Reset();

            // 二叉最小堆：堆顶是当前最小 F 的候选节点。
            // 使用惰性更新：发现更优 G 时插入新记录，弹出时跳过旧记录。
            // 不依赖节点 ID 连续，也不改变 INRGraph / A* 的公开 API。
            MinHeap openSet = buffers.Open;
            HashSet<int> closedSet = buffers.Closed;
            Dictionary<int, float> gScore = buffers.GScore;
            Dictionary<int, int> cameFrom = buffers.CameFrom;
            Dictionary<int, float> hCache = buffers.HCache;
            List<NREdge> neighbors = buffers.Neighbors;

            float GetH(int id)
            {
                if (!hCache.TryGetValue(id, out float h))
                {
                    h = CalculateH(graph, id, goalNodeId);
                    hCache[id] = h;
                }
                return h;
            }

            gScore[startNodeId] = 0f;
            openSet.Push(startNodeId, 0f, CalculateF(0f, GetH(startNodeId)));

            while (openSet.Count > 0)
            {
                MinHeap.Entry entry = openSet.Pop();
                int current = entry.NodeId;

                // 同一节点可能有多条入堆记录，只有最新的最优 G 有效。
                if (!gScore.TryGetValue(current, out float currentG) ||
                    entry.G != currentG || closedSet.Contains(current))
                    continue;

                if (current == goalNodeId)
                {
                    ReconstructPath(cameFrom, current, buffers.Path);
                    return;
                }

                closedSet.Add(current);
                neighbors.Clear();
                graph.GetEdges(current, neighbors);

                foreach (NREdge edge in neighbors)
                {
                    int next = edge.ToNodeId;
                    float tentativeG = CalculateG(currentG, edge);

                    if (gScore.TryGetValue(next, out float oldG) && tentativeG >= oldG)
                        continue;

                    cameFrom[next] = current;
                    gScore[next] = tentativeG;
                    // 保留原版行为：发现更优路径时允许重新打开 Closed 节点。
                    closedSet.Remove(next);
                    openSet.Push(next, tentativeG, CalculateF(tentativeG, GetH(next)));
                }
            }
        }

        /// <summary>
        /// OpenSet 的二叉最小堆。F 相等时按入堆先后顺序处理，保证结果可重复。
        /// 惰性更新允许同一节点暂时存在多条记录，由 FindPath 过滤过期项。
        /// </summary>
        internal sealed class MinHeap
        {
            internal struct Entry
            {
                public int NodeId;
                public float G;
                public float F;
                public long Sequence;
            }

            private readonly List<Entry> items = new List<Entry>();
            private long nextSequence;
            public int Count => items.Count;

            public void Clear()
            {
                items.Clear();
                nextSequence = 0;
            }

            private static bool Less(Entry a, Entry b)
            {
                return a.F < b.F || (a.F == b.F && a.Sequence < b.Sequence);
            }

            public void Push(int nodeId, float g, float f)
            {
                Entry item = new Entry
                {
                    NodeId = nodeId,
                    G = g,
                    F = f,
                    Sequence = nextSequence++
                };
                int index = items.Count;
                items.Add(item);
                while (index > 0)
                {
                    int parent = (index - 1) / 2;
                    if (!Less(item, items[parent])) break;
                    items[index] = items[parent];
                    index = parent;
                }
                items[index] = item;
            }

            public Entry Pop()
            {
                Entry root = items[0];
                int lastIndex = items.Count - 1;
                Entry tail = items[lastIndex];
                items.RemoveAt(lastIndex);
                if (items.Count == 0) return root;

                int index = 0;
                while (index * 2 + 1 < items.Count)
                {
                    int child = index * 2 + 1;
                    if (child + 1 < items.Count && Less(items[child + 1], items[child]))
                        child++;
                    if (!Less(items[child], tail)) break;
                    items[index] = items[child];
                    index = child;
                }
                items[index] = tail;
                return root;
            }
        }

        /// <summary>
        /// 根据前驱记录，反向还原路径。
        /// </summary>
        private static void ReconstructPath(
            Dictionary<int, int> cameFrom,
            int current,
            List<int> path)
        {
            path.Clear();
            path.Add(current);

            while (cameFrom.TryGetValue(
                current, out int previous))
            {
                current = previous;
                path.Add(current);
            }

            path.Reverse();
        }
    }
}
