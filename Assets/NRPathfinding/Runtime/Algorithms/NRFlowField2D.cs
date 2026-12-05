using System;
using System.Collections.Generic;

namespace NRPathfinding
{
    /// <summary>
    /// 从一个终点铺开的距离场。大量角色追同一个格子时只搜索一次，每个角色再顺着场走到终点。
    /// 格子数组在第一次铺开时分配，之后只改内容。
    /// </summary>
    public sealed class NRFlowField2D
    {
        private float[] cost = Array.Empty<float>();
        private int[] nextStep = Array.Empty<int>();
        private readonly List<HeapItem> heap = new List<HeapItem>(256);
        private readonly List<NREdge> neighbors = new List<NREdge>(8);
        private int goalId = -1;
        private bool ready;

        private struct HeapItem
        {
            public int Id;
            public float Cost;
        }

        public bool IsReady => ready;
        public int GoalId => goalId;

        public bool Matches(int id)
        {
            return ready && id == goalId;
        }

        /// <summary>按地图格子数准备数组。尺寸不变时不重新分配。</summary>
        public void Bind(int nodeCount)
        {
            if (nodeCount <= 0) throw new ArgumentOutOfRangeException(nameof(nodeCount));
            if (cost.Length != nodeCount)
            {
                cost = new float[nodeCount];
                nextStep = new int[nodeCount];
            }
            ready = false;
            goalId = -1;
            heap.Clear();
        }

        /// <summary>从终点沿图的出边做 Dijkstra。nextStep 指向更靠近终点的下一格。</summary>
        public void Build(INRGraph graph, int goal)
        {
            if (graph == null) throw new ArgumentNullException(nameof(graph));
            if (cost.Length == 0) throw new InvalidOperationException("距离场还没有绑定地图。");
            if ((uint)goal >= (uint)cost.Length) throw new ArgumentOutOfRangeException(nameof(goal));

            for (int i = 0; i < cost.Length; i++)
            {
                cost[i] = float.PositiveInfinity;
                nextStep[i] = -1;
            }
            heap.Clear();
            goalId = goal;
            cost[goal] = 0f;
            nextStep[goal] = goal;
            Push(goal, 0f);

            while (heap.Count > 0)
            {
                HeapItem item = Pop();
                int current = item.Id;
                if (item.Cost != cost[current]) continue;

                neighbors.Clear();
                graph.GetEdges(current, neighbors);
                float currentCost = cost[current];
                for (int i = 0; i < neighbors.Count; i++)
                {
                    NREdge edge = neighbors[i];
                    int next = edge.ToNodeId;
                    if ((uint)next >= (uint)cost.Length) continue;
                    if (edge.Cost < 0f || float.IsNaN(edge.Cost) || float.IsInfinity(edge.Cost))
                        throw new ArgumentException("边代价必须是有限的非负数");
                    float tentative = currentCost + edge.Cost;
                    if (tentative >= cost[next]) continue;
                    cost[next] = tentative;
                    // 这一步是从 current 走到 next，所以 next 回终点要先回到 current。
                    nextStep[next] = current;
                    Push(next, tentative);
                }
            }
            ready = true;
        }

        /// <summary>把从起点走到终点的格子 id 写入 path。走不到时清空并返回 false。</summary>
        public bool TryWritePath(int startId, List<int> path)
        {
            if (path == null) throw new ArgumentNullException(nameof(path));
            path.Clear();
            if (!ready || (uint)startId >= (uint)cost.Length || float.IsPositiveInfinity(cost[startId]))
                return false;

            int cursor = startId;
            int guard = 0;
            while (guard++ <= cost.Length)
            {
                path.Add(cursor);
                if (cursor == goalId) return true;
                int step = nextStep[cursor];
                if ((uint)step >= (uint)cost.Length)
                {
                    path.Clear();
                    return false;
                }
                cursor = step;
            }
            path.Clear();
            return false;
        }

        private void Push(int id, float itemCost)
        {
            int index = heap.Count;
            heap.Add(new HeapItem { Id = id, Cost = itemCost });
            while (index > 0)
            {
                int parent = (index - 1) / 2;
                if (heap[parent].Cost <= heap[index].Cost) break;
                HeapItem swap = heap[parent];
                heap[parent] = heap[index];
                heap[index] = swap;
                index = parent;
            }
        }

        private HeapItem Pop()
        {
            HeapItem root = heap[0];
            int last = heap.Count - 1;
            HeapItem tail = heap[last];
            heap.RemoveAt(last);
            if (heap.Count == 0) return root;

            int index = 0;
            heap[0] = tail;
            while (index * 2 + 1 < heap.Count)
            {
                int child = index * 2 + 1;
                int right = child + 1;
                if (right < heap.Count && heap[right].Cost < heap[child].Cost) child = right;
                if (heap[index].Cost <= heap[child].Cost) break;
                HeapItem swap = heap[index];
                heap[index] = heap[child];
                heap[child] = swap;
                index = child;
            }
            return root;
        }
    }
}
