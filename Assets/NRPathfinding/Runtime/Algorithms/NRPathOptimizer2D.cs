using System;
using System.Collections.Generic;
using System.Diagnostics;
using UnityEngine;

namespace NRPathfinding
{
    /// <summary>
    /// 在 A* 给出的合法路径上选择连续路点。
    /// 优化目标不只是最短距离，还考虑线段沿途的障碍间距。
    /// 保留 A* 原始路径作为无法安全简化时的回退结果。
    /// 排队寻路可以在候选线段之间暂停，下一段接着算，路点结果不变。
    /// </summary>
    public static class NRPathOptimizer2D
    {
        private const int LookAhead = 80;
        private const float BendPenalty = 0.12f;
        private static Work syncWork;

        /// <param name="edgePreference">贴边惩罚强度。0 为只看长度；建议自由移动使用 1~3。</param>
        public static List<Vector2> Optimize(IReadOnlyList<int> nodeIds, int width,
            NRPathCorridor2D corridor, float edgePreference = 1.5f)
        {
            if (nodeIds == null) throw new ArgumentNullException(nameof(nodeIds));
            if (corridor == null) throw new ArgumentNullException(nameof(corridor));
            if (width != corridor.Width) throw new ArgumentException("路径网格宽度不匹配");
            if (syncWork == null) syncWork = new Work();
            syncWork.Load(nodeIds, width, corridor, edgePreference, null, 0, 0, default(Vector2Int), default(Vector2Int));
            syncWork.Advance(corridor, null, 0f);
            var result = new List<Vector2>(nodeIds.Count);
            syncWork.CopyTo(result);
            syncWork.Cancel();
            return result;
        }

        /// <summary>一条路径的优化进度。数组可重复使用，算完之前可以按帧暂停。</summary>
        internal sealed class Work
        {
            private float[] x = Array.Empty<float>();
            private float[] y = Array.Empty<float>();
            private float[] best = Array.Empty<float>();
            private int[] previous = Array.Empty<int>();
            private int[] chain = Array.Empty<int>();
            private int count;
            private int nodeJ;
            private int cursor;
            private float preference;
            private NRPathFollower2D follower;
            private int ticket;
            private int goalId;

            public bool Active { get; private set; }
            public Vector2Int StartCell { get; private set; }
            public Vector2Int GoalCell { get; private set; }

            public bool Matches(NRPathFollower2D owner, int requestTicket, int requestGoal)
            {
                return Active && follower == owner && ticket == requestTicket && goalId == requestGoal;
            }

            public bool MatchesFollower(NRPathFollower2D owner)
            {
                return Active && follower == owner;
            }

            public void Cancel()
            {
                Active = false;
                follower = null;
            }

            public void Load(IReadOnlyList<int> nodeIds, int width, NRPathCorridor2D corridor, float edgePreference,
                NRPathFollower2D owner, int requestTicket, int requestGoal, Vector2Int startCell, Vector2Int goalCell)
            {
                if (nodeIds == null) throw new ArgumentNullException(nameof(nodeIds));
                if (corridor == null) throw new ArgumentNullException(nameof(corridor));
                if (width != corridor.Width) throw new ArgumentException("路径网格宽度不匹配");
                count = nodeIds.Count;
                Ensure(count);
                int cellCount = corridor.Width * corridor.Height;
                for (int i = 0; i < count; i++)
                {
                    int id = nodeIds[i];
                    if (id < 0 || id >= cellCount) throw new ArgumentOutOfRangeException(nameof(nodeIds));
                    x[i] = id % width + 0.5f;
                    y[i] = id / width + 0.5f;
                    best[i] = float.PositiveInfinity;
                    previous[i] = -1;
                }
                if (count > 0) best[0] = 0f;
                nodeJ = 1;
                cursor = int.MaxValue;
                preference = Mathf.Max(0f, edgePreference);
                follower = owner;
                ticket = requestTicket;
                goalId = requestGoal;
                StartCell = startCell;
                GoalCell = goalCell;
                Active = true;
            }

            /// <summary>接着算下一批候选线段。watch 为空时一次算完。返回 true 表示这条路径已经收完。</summary>
            public bool Advance(NRPathCorridor2D corridor, Stopwatch watch, float budgetMs)
            {
                if (count < 3) return true;
                while (nodeJ < count)
                {
                    int begin = nodeJ - LookAhead;
                    if (begin < 0) begin = 0;
                    if (cursor == int.MaxValue) cursor = nodeJ - 1;
                    while (cursor >= begin)
                    {
                        Relax(cursor, nodeJ, corridor);
                        cursor--;
                        if (cursor >= begin && OverBudget(watch, budgetMs)) return false;
                    }
                    nodeJ++;
                    cursor = int.MaxValue;
                    if (nodeJ < count && OverBudget(watch, budgetMs)) return false;
                }
                return true;
            }

            public void CopyTo(List<Vector2> destination)
            {
                destination.Clear();
                if (count <= 0) return;
                if (count < 3 || previous[count - 1] < 0)
                {
                    AddAll(destination);
                    return;
                }
                int guard = 0;
                int current = count - 1;
                int chainCount = 0;
                while (current >= 0 && guard++ <= count)
                {
                    chain[chainCount++] = current;
                    if (current == 0) break;
                    current = previous[current];
                }
                if (chainCount == 0 || chain[chainCount - 1] != 0)
                {
                    AddAll(destination);
                    return;
                }
                for (int i = chainCount - 1; i >= 0; i--)
                    destination.Add(new Vector2(x[chain[i]], y[chain[i]]));
            }

            private void AddAll(List<Vector2> destination)
            {
                for (int i = 0; i < count; i++) destination.Add(new Vector2(x[i], y[i]));
            }

            private void Relax(int i, int j, NRPathCorridor2D corridor)
            {
                float bestI = best[i];
                if (float.IsPositiveInfinity(bestI)) return;
                float penalty = i == 0 ? 0f : BendPenalty;
                float bestJ = best[j];
                float room = float.IsPositiveInfinity(bestJ) ? float.PositiveInfinity : bestJ - bestI - penalty;
                float segment;
                if (!corridor.TryMeasure(x[i], y[i], x[j], y[j], preference, room, j > i + 1, out segment)) return;
                float score = bestI + segment + penalty;
                if (score < best[j])
                {
                    best[j] = score;
                    previous[j] = i;
                }
            }

            private static bool OverBudget(Stopwatch watch, float budgetMs)
            {
                return watch != null && watch.Elapsed.TotalMilliseconds >= budgetMs;
            }

            private void Ensure(int n)
            {
                if (x.Length >= n) return;
                int size = Mathf.NextPowerOfTwo(Mathf.Max(8, n));
                x = new float[size];
                y = new float[size];
                best = new float[size];
                previous = new int[size];
                chain = new int[size];
            }
        }
    }
}
