using System;
using System.Collections.Generic;
using UnityEngine;

namespace NRPathfinding
{
    /// <summary>
    /// 方格 JPS，作为 A* 的可选加速。Square4 / Square8 且斜向代价为 Euclidean 时使用。
    /// 每一步和代价都来自同一张导航图，Strict、Loose 和安全半径都沿用这张图。
    /// 六方向或非 Euclidean 斜向代价不要调用。编辑器仍用 A* 核对路径代价。
    /// </summary>
    public static class NRJumpPointSearch2D
    {
        private static readonly int[] DX = { -1, 0, 1, -1, 1, -1, 0, 1 };
        private static readonly int[] DY = { -1,-1,-1,  0, 0,  1, 1, 1 };

        public static List<int> FindPath(NRWalkabilityData2D grid, int startId, int goalId,
            NRPathCorridor2D corridor = null, bool allowDiagonal = true, INRGraph authoritativeGraph = null)
        {
            if (grid == null) throw new ArgumentNullException(nameof(grid));
            int w = grid.Width, h = grid.Height;
            int count = checked(w * h);
            if (startId < 0 || startId >= count || goalId < 0 || goalId >= count)
                throw new ArgumentOutOfRangeException("startId/goalId");
            if (corridor != null && (corridor.Width != w || corridor.Height != h))
                throw new ArgumentException("Corridor dimensions differ from grid.");
            bool Walk(int x, int y) => x >= 0 && y >= 0 && x < w && y < h &&
                (corridor == null ? grid.IsWalkable(x, y) : corridor.CanStand(x, y));
            if (!Walk(startId % w, startId / w) || !Walk(goalId % w, goalId / w)) return null;
            if (startId == goalId) return new List<int> { startId };

            float[] g = new float[count];
            int[] parent = new int[count];
            bool[] closed = new bool[count];
            for (int i = 0; i < count; i++) { g[i] = float.PositiveInfinity; parent[i] = -1; }
            g[startId] = 0;
            var open = new MinHeap();
            open.Push(startId, Heuristic(startId));

            float Heuristic(int id)
            {
                if (authoritativeGraph != null) return authoritativeGraph.Heuristic(id, goalId);
                int dx = Math.Abs(id % w - goalId % w), dy = Math.Abs(id / w - goalId / w);
                return allowDiagonal ? Math.Max(dx, dy) + (1.41421356237f - 1f) * Math.Min(dx, dy) : dx + dy;
            }
            // During experimental validation use the exact same graph edges as A*.
            // This prevents JPS from accepting a step the production graph rejects.
            var stepEdges = new List<NREdge>(8);
            // Price a straight jump with the same edge costs A* uses.
            // A fixed 1 / 1.414 model picks a different route when cells are not square,
            // or when clearance removes a diagonal the fixed model still counts.
            float SegmentCost(int fromId, int toId)
            {
                int x = fromId % w, y = fromId / w;
                int tx = toId % w, ty = toId / w;
                int sdx = Math.Sign(tx - x), sdy = Math.Sign(ty - y);
                if (sdx == 0 && sdy == 0) return 0f;
                int stepsX = Math.Abs(tx - x), stepsY = Math.Abs(ty - y);
                if (sdx != 0 && sdy != 0 && stepsX != stepsY) return float.PositiveInfinity;
                float cost = 0f;
                while (x != tx || y != ty)
                {
                    int nx = x + sdx, ny = y + sdy;
                    if (authoritativeGraph == null)
                    {
                        cost += (sdx != 0 && sdy != 0) ? 1.41421356237f : 1f;
                    }
                    else
                    {
                        stepEdges.Clear();
                        authoritativeGraph.GetEdges(y * w + x, stepEdges);
                        int nextId = ny * w + nx;
                        bool found = false;
                        foreach (var edge in stepEdges)
                        {
                            if (edge.ToNodeId != nextId) continue;
                            cost += edge.Cost;
                            found = true;
                            break;
                        }
                        if (!found) return float.PositiveInfinity;
                    }
                    x = nx;
                    y = ny;
                }
                return cost;
            }
            bool Step(int x, int y, int dx, int dy)
            {
                int nx = x + dx, ny = y + dy;
                if (!Walk(x, y) || !Walk(nx, ny)) return false;
                if (authoritativeGraph != null)
                {
                    stepEdges.Clear();
                    authoritativeGraph.GetEdges(y * w + x, stepEdges);
                    int nextId = ny * w + nx;
                    foreach (var edge in stepEdges)
                        if (edge.ToNodeId == nextId) return true;
                    return false;
                }
                return (dx == 0 || dy == 0) || (allowDiagonal && (Walk(x + dx, y) || Walk(x, y + dy)));
            }
            // A straight scan must stop where the graph offers any step besides
            // forward and back. Clearance and the Loose corner rule delete some
            // diagonals, so a Walk()-based forced-neighbour test jumps past the turn
            // A* actually uses and the path comes out longer.
            bool HasBranch(int x, int y, int dx, int dy)
            {
                for (int d = 0; d < 8; d++)
                {
                    int ax = DX[d], ay = DY[d];
                    if ((ax == dx && ay == dy) || (ax == -dx && ay == -dy)) continue;
                    if (!allowDiagonal && ax != 0 && ay != 0) continue;
                    if (Step(x, y, ax, ay)) return true;
                }
                return false;
            }
            int Jump(int x, int y, int dx, int dy)
            {
                int limit = w + h + 2;
                for (int n = 0; n < limit; n++)
                {
                    if (!Step(x, y, dx, dy)) return -1;
                    x += dx; y += dy;
                    int id = y * w + x;
                    if (id == goalId || HasBranch(x, y, dx, dy)) return id;
                }
                return -1;
            }
            // Direction pruning for permissive 8-way grids.
            void Directions(int id, List<int> dirs)
            {
                dirs.Clear();
                int x = id % w, y = id / w;
                int p = parent[id];
                if (p < 0)
                {
                    for (int d = 0; d < 8; d++)
                        if ((allowDiagonal || DX[d] == 0 || DY[d] == 0) && Step(x, y, DX[d], DY[d])) dirs.Add(d);
                    return;
                }
                int dx = Math.Sign(x - p % w), dy = Math.Sign(y - p / w);
                void Add(int ax, int ay)
                {
                    for (int d = 0; d < 8; d++)
                        if (DX[d] == ax && DY[d] == ay && (allowDiagonal || ax == 0 || ay == 0) &&
                            Step(x, y, ax, ay) && !dirs.Contains(d)) dirs.Add(d);
                }
                if (!allowDiagonal)
                {
                    // Four-way mode: keep the forward direction and possible orthogonal turns.
                    // Conservative pruning: correctness is checked against A* in the editor.
                    Add(dx, dy);
                    if (dx != 0) { Add(0, 1); Add(0, -1); }
                    else { Add(1, 0); Add(-1, 0); }
                }
                else
                {
                    // Experimental completeness-first policy for 8-way mode:
                    // do not prune outgoing directions at a discovered jump point.
                    // The old directional pruning missed turns on some obstacle
                    // layouts with Loose corner rules. This may reduce speed;
                    // correctness remains gated by the A* reference in the editor.
                    for (int d = 0; d < 8; d++) Add(DX[d], DY[d]);
                }
            }
            var directions = new List<int>(8);
            while (open.Count > 0)
            {
                int current = open.Pop();
                if (closed[current]) continue;
                if (current == goalId) return Expand(parent, startId, goalId, w, count);
                closed[current] = true;
                Directions(current, directions);
                int x = current % w, y = current / w;
                foreach (int dir in directions)
                {
                    int next = Jump(x, y, DX[dir], DY[dir]);
                    if (next < 0) continue;
                    float cost = SegmentCost(current, next);
                    if (float.IsPositiveInfinity(cost)) continue;
                    float tentative = g[current] + cost;
                    if (tentative >= g[next]) continue;
                    g[next] = tentative;
                    parent[next] = current;
                    if (closed[next]) closed[next] = false;
                    open.Push(next, tentative + Heuristic(next));
                }
            }
            return null;
        }

        private static List<int> Expand(int[] parent, int start, int goal, int width, int limit)
        {
            var jumps = new List<int>();
            int at = goal;
            for (int i = 0; i <= limit && at >= 0; i++)
            {
                jumps.Add(at);
                if (at == start) break;
                at = parent[at];
            }
            if (jumps[jumps.Count - 1] != start) return null;
            jumps.Reverse();
            var result = new List<int> { start };
            for (int i = 1; i < jumps.Count; i++)
            {
                int a = jumps[i - 1], b = jumps[i];
                int x = a % width, y = a / width;
                int tx = b % width, ty = b / width;
                int dx = Math.Sign(tx - x), dy = Math.Sign(ty - y);
                int stepsX = Math.Abs(tx - x), stepsY = Math.Abs(ty - y);
                if ((dx != 0 && dy != 0 && stepsX != stepsY) || (dx == 0 && dy == 0 && (x != tx || y != ty)))
                    return null;
                while (x != tx || y != ty)
                {
                    x += dx; y += dy;
                    result.Add(y * width + x);
                    if (result.Count > limit + 1) return null;
                }
            }
            return result;
        }

        private sealed class MinHeap
        {
            private struct Item { public int Id; public float Score; public long Sequence; }
            private readonly List<Item> items = new List<Item>();
            private long sequence;
            public int Count => items.Count;
            private static bool Less(Item a, Item b) => a.Score < b.Score || (a.Score == b.Score && a.Sequence < b.Sequence);
            public void Push(int id, float score)
            {
                var value = new Item { Id = id, Score = score, Sequence = sequence++ };
                int i = items.Count; items.Add(value);
                while (i > 0)
                {
                    int p = (i - 1) / 2;
                    if (!Less(value, items[p])) break;
                    items[i] = items[p]; i = p;
                }
                items[i] = value;
            }
            public int Pop()
            {
                int result = items[0].Id;
                int last = items.Count - 1;
                Item value = items[last]; items.RemoveAt(last);
                if (items.Count == 0) return result;
                int i = 0;
                while (i * 2 + 1 < items.Count)
                {
                    int c = i * 2 + 1;
                    if (c + 1 < items.Count && Less(items[c + 1], items[c])) c++;
                    if (!Less(items[c], value)) break;
                    items[i] = items[c]; i = c;
                }
                items[i] = value;
                return result;
            }
        }
    }
}
