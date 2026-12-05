using System;
using System.Collections.Generic;
using UnityEngine;

namespace NRPathfinding
{
    /// <summary>分帧寻路完成后的回调。ticket 用来丢掉已经过期的请求。</summary>
    public interface INRNavigationMoveClient
    {
        void OnMoveResolved(int ticket, bool found);
    }

    /// <summary>上一帧排队寻路的分项耗时。用来看峰值来自哪一种任务。</summary>
    public struct NRNavigationFrameProfile
    {
        public int AStarCount;
        public int JpsCount;
        public int FlowBuildCount;
        public int FlowReadCount;
        public float AStarMilliseconds;
        public float JpsMilliseconds;
        public float FlowBuildMilliseconds;
        public float FlowReadMilliseconds;
        public float OptimizeMilliseconds;
        public float SlowestMilliseconds;
        public string SlowestKind;
        public Vector2Int SlowestStart;
        public Vector2Int SlowestGoal;
    }

    /// <summary>一条失败请求的起点、终点和原因。</summary>
    public struct NRNavigationScheduleFailure
    {
        public Vector2Int Start;
        public Vector2Int Goal;
        public string Reason;
    }

    /// <summary>
    /// 一张导航图的对外入口。地图和连通图只在 Initialize 时建一次，之后给多个角色共用。
    /// 这个组件不读鼠标，也不替换原来的点击演示。找到的路点交给 NRPathFollower2D 移动。
    /// 世界场景用导航文件里的原点；Canvas 必须把完整地图 Image 的 RectTransform 拖到 mapRect。
    /// 单个 MoveTo 当场算完。大量角色走 ScheduleMove：每帧只花有限时间，同一个终点够多人时只铺一次距离场。
    /// </summary>
    [DefaultExecutionOrder(100)]
    public sealed class NRNavigationManager2D : MonoBehaviour
    {
        /// <summary>搜索算法。JPS 只在 Square4 / Square8 且斜向代价为 Euclidean 时生效，其余地图仍走 A*。</summary>
        public enum SearchMode
        {
            [InspectorName("A*")]
            AStar,
            [InspectorName("JPS")]
            JPS
        }

        [Header("导航数据（.bytes）")]
        [SerializeField] private TextAsset navigationBytes;
        [Header("Canvas 地图。世界坐标场景留空")]
        [SerializeField] private RectTransform mapRect;
        [SerializeField] private SearchMode searchMode = SearchMode.AStar;
        [SerializeField, Min(0), Tooltip("只在 Initialize 时生效。改完半径后需要重新 Initialize。")]
        private int safetyRadiusCells = 0;
        [SerializeField, InspectorName("优化连续路径"), Tooltip("勾选后把格子路径收成连续路点，并检查贴边。不勾则沿每个格子中心走。")]
        private bool optimizePath = true;
        [SerializeField, Tooltip("勾选后四方向尝试漏斗。不勾，或漏斗不能用，走原来的优化。")]
        private bool useFunnel = false;
        [SerializeField, Range(0f, 5f)] private float edgePreference = 1.5f;
        [Header("多人寻路")]
        [SerializeField, Min(0.5f), Tooltip("每一帧用来寻路的时间上限。排不上的角色留到后面的帧。")]
        private float frameSearchBudgetMs = 2f;
        [SerializeField, Min(1), Tooltip("每一帧最多给多少个角色装上路点。")]
        private int maxPathsPerFrame = 16;
        [SerializeField, Min(2), Tooltip("同一个终点的排队人数达到这个数时，只铺一次距离场，大家共用。人数不够仍走各自的 A* 或 JPS。")]
        private int sharedGoalThreshold = 4;
        [SerializeField, Min(0), Tooltip("起点和终点的格子距离不超过这个数时，本帧一次算完。远距离仍按时间预算拆开。0 表示全部允许拆开。")]
        private int nearPathCells = 8;

        private struct PendingMove
        {
            public NRPathFollower2D Follower;
            public bool HasStart;
            public int StartId;
            public int GoalId;
            public int Ticket;
            public INRNavigationMoveClient Client;
        }

        private struct HandedMove
        {
            public NRPathFollower2D Follower;
            public INRNavigationMoveClient Client;
            public int Ticket;
        }

        private NRWalkabilityData2D data;
        private NRGrid2DSpace space;
        private NRMovementRules2D rules;
        private INRGraph graph;
        private NRPathCorridor2D corridor;
        private string mapId;
        private NRAStar.Buffers astarBuffers;
        private readonly NRFlowField2D flow = new NRFlowField2D();
        private readonly List<int> pathIds = new List<int>(128);
        private readonly List<Vector2> scheduledPoints = new List<Vector2>(64);
        private readonly List<Vector2> localPoints = new List<Vector2>(64);
        private readonly List<Vector2> gridPoints = new List<Vector2>(64);
        private readonly NRPathOptimizer2D.Work optimizeWork = new NRPathOptimizer2D.Work();
        private readonly List<PendingMove> pending = new List<PendingMove>(128);
        private readonly List<HandedMove> handed = new List<HandedMove>(32);
        private readonly List<PendingMove> reject = new List<PendingMove>(32);
        private readonly System.Diagnostics.Stopwatch frameWatch = new System.Diagnostics.Stopwatch();
        private readonly System.Diagnostics.Stopwatch sliceWatch = new System.Diagnostics.Stopwatch();
        private readonly List<NRNavigationScheduleFailure> scheduleFailures = new List<NRNavigationScheduleFailure>(16);
        private NRNavigationFrameProfile frameProfile;
        private bool rejecting;

        /// <summary>还在排队、这一帧还没算完的移动请求数。</summary>
        public int ScheduledMoveCount => pending.Count;
        /// <summary>上一帧实际花在排队寻路上的毫秒。没有请求时是 0。</summary>
        public float LastDrainMilliseconds { get; private set; }
        /// <summary>上一帧实际装上路点或算完的请求数。</summary>
        public int LastDrainApplied { get; private set; }
        /// <summary>上一帧每种任务的次数和耗时。队列为空时是空记录。</summary>
        public NRNavigationFrameProfile LastFrameProfile { get; private set; }
        public int ScheduleFailureCount => scheduleFailures.Count;

        public NRNavigationScheduleFailure GetScheduleFailure(int index)
        {
            return scheduleFailures[index];
        }

        /// <summary>清掉失败记录。新一轮压力测试开始时调用。</summary>
        public void ClearScheduleLog()
        {
            scheduleFailures.Clear();
        }

        /// <summary>当前这张图是否已经加载成功。</summary>
        public bool IsInitialized => data != null && graph != null;
        public string MapId => mapId;
        public Vector2Int GridSize => data == null ? Vector2Int.zero : new Vector2Int(data.Width, data.Height);
        /// <summary>下次 FindPath / MoveTo 使用的搜索算法。不重建地图。</summary>
        public SearchMode Algorithm { get => searchMode; set => searchMode = value; }
        /// <summary>true 时把格子路径收成连续路点并检查贴边；false 时沿每个格子中心走。</summary>
        public bool OptimizePath
        {
            get => optimizePath;
            set
            {
                if (optimizePath == value) return;
                optimizePath = value;
                if (!value) optimizeWork.Cancel();
            }
        }
        /// <summary>true 时四方向走漏斗；false 时走原来的连续路径优化。</summary>
        public bool UseFunnel { get => useFunnel; set => useFunnel = value; }
        public NRMovementRules2D Rules => rules;
        /// <summary>指定了 Canvas 地图时，坐标按这张 Image 换算，而不是按导航原点。</summary>
        public bool UsesCanvasMap => mapRect != null;

        private void Awake()
        {
            if (navigationBytes != null && !Initialize(navigationBytes))
                Debug.LogError("导航数据初始化失败。", this);
        }

        /// <summary>从 .bytes 资源加载。失败时保留上一张已经加载成功的地图。</summary>
        public bool Initialize(TextAsset bytesAsset)
        {
            if (bytesAsset == null)
            {
                Debug.LogError("没有指定导航 .bytes。", this);
                return false;
            }
            return Initialize(bytesAsset.bytes);
        }

        /// <summary>从二进制加载。失败时不改当前地图，调用方可以继续用旧图。</summary>
        public bool Initialize(byte[] bytes)
        {
            try
            {
                NRGrid2DSpace loadedSpace;
                NRMovementRules2D loadedRules;
                string loadedMapId;
                NRWalkabilityData2D loadedData = NRNavigationBinary2D.Read(bytes, out loadedSpace, out loadedMapId, out loadedRules);
                INRGraph loadedGraph = new NRConfiguredGrid2DGraph(loadedData, loadedSpace.CellSize, loadedRules);
                NRPathCorridor2D loadedCorridor = null;
                if (loadedRules.Topology != NRGridTopology2D.Hex6)
                {
                    loadedCorridor = new NRPathCorridor2D(loadedData, safetyRadiusCells);
                    if (safetyRadiusCells > 0)
                        loadedGraph = new NRClearanceFilteredGraph2D(loadedGraph, loadedCorridor);
                }
                else if (safetyRadiusCells > 0)
                    Debug.LogWarning("六方向还没有安全半径，这次忽略安全半径。", this);

                data = loadedData;
                graph = loadedGraph;
                corridor = loadedCorridor;
                space = loadedSpace;
                rules = loadedRules;
                mapId = loadedMapId;
                if (astarBuffers == null) astarBuffers = new NRAStar.Buffers();
                else astarBuffers.Reset();
                flow.Bind(loadedData.Width * loadedData.Height);
                ReleaseHanded();
                RejectPending();
                return true;
            }
            catch (Exception ex)
            {
                Debug.LogError("导航数据初始化失败：" + ex.Message, this);
                return false;
            }
        }

        /// <summary>
        /// 只计算路点，不移动角色。路点是世界 XY。
        /// 搜索只跑一次：JPS 不可用时直接走 A*，不会再额外核对一遍。
        /// </summary>
        public bool TryFindPath(Vector2 worldStart, Vector2 worldGoal, out List<Vector2> worldWaypoints)
        {
            worldWaypoints = null;
            if (!IsInitialized) return false;
            Vector2Int start = WorldToCell(worldStart);
            Vector2Int goal = WorldToCell(worldGoal);
            if (!CanStand(start) || !CanStand(goal)) return false;

            int width = data.Width;
            if (astarBuffers == null) astarBuffers = new NRAStar.Buffers();
            NRGridPathfinder2D.CopyPath(graph, data, corridor, rules,
                start.y * width + start.x, goal.y * width + goal.x, searchMode == SearchMode.JPS,
                astarBuffers, pathIds);
            if (pathIds.Count == 0) return false;

            worldWaypoints = new List<Vector2>(pathIds.Count);
            AppendWorldPoints(pathIds, worldWaypoints);
            return true;
        }

        /// <summary>
        /// 把移动放进队列，在 LateUpdate 里按时间预算计算。
        /// 终点格子不能站、或角色当前格子不能站时，立刻返回 false，不进队列。
        /// 同一个跟随器只保留最新的一条请求。
        /// </summary>
        public bool ScheduleMove(NRPathFollower2D follower, Vector2 worldDestination, int ticket, INRNavigationMoveClient client)
        {
            if (follower == null || !IsInitialized) return false;
            Vector2Int start = CellOfFollower(follower);
            Vector2Int goal = WorldToCell(worldDestination);
            if (!CanStand(start) || !CanStand(goal)) return false;
            CancelScheduled(follower);
            pending.Add(new PendingMove
            {
                Follower = follower,
                GoalId = goal.y * data.Width + goal.x,
                Ticket = ticket,
                Client = client
            });
            return true;
        }

        /// <summary>
        /// 排队一次寻路，不创建角色，也不移动场景里的人。
        /// 和 ScheduleMove 共用同一套每帧预算、距离场。算完只回调，不保留路径。
        /// </summary>
        public bool SchedulePath(Vector2 worldStart, Vector2 worldGoal, int ticket, INRNavigationMoveClient client)
        {
            if (!IsInitialized) return false;
            Vector2Int start = WorldToCell(worldStart);
            Vector2Int goal = WorldToCell(worldGoal);
            if (!CanStand(start) || !CanStand(goal) || start == goal) return false;
            pending.Add(new PendingMove
            {
                HasStart = true,
                StartId = start.y * data.Width + start.x,
                GoalId = goal.y * data.Width + goal.x,
                Ticket = ticket,
                Client = client
            });
            return true;
        }

        /// <summary>从队列里去掉这个跟随器尚未计算的请求。不改变它已经在走的路。</summary>
        public void CancelScheduled(NRPathFollower2D follower)
        {
            if (follower == null) return;
            for (int i = pending.Count - 1; i >= 0; i--)
            {
                if (pending[i].Follower == follower) pending.RemoveAt(i);
            }
            if (optimizeWork.MatchesFollower(follower)) optimizeWork.Cancel();
        }

        /// <summary>从角色当前位置寻路，并把路点交给跟随器。找不到路时不打断角色正在走的路线。</summary>
        public bool MoveTo(NRPathFollower2D agent, Vector2 worldDestination)
        {
            if (agent == null) return false;
            List<Vector2> waypoints;
            if (!TryFindPath(agent.transform.position, worldDestination, out waypoints)) return false;
            AssignWaypoints(agent, waypoints);
            RememberHanded(agent, null, 0);
            return true;
        }

        /// <summary>清掉这个跟随器的路点，并丢掉它还在排队的请求。不卸载地图。</summary>
        public void Stop(NRPathFollower2D agent)
        {
            if (agent == null) return;
            CancelScheduled(agent);
            ForgetHanded(agent);
            agent.Stop();
        }

        /// <summary>角色销毁或主动停下后，换图时不再处理这条旧路线。</summary>
        internal void ForgetWalking(NRPathFollower2D follower)
        {
            ForgetHanded(follower);
        }

        private void LateUpdate()
        {
            DrainSchedule();
        }

        /// <summary>格子可走，并且角色半径放得下。地图未加载时返回 false。</summary>
        public bool CanStand(Vector2Int cell)
        {
            return IsInitialized && cell.x >= 0 && cell.y >= 0 && cell.x < data.Width && cell.y < data.Height &&
                data.IsWalkable(cell.x, cell.y) && (corridor == null || corridor.CanStand(cell.x, cell.y));
        }

        /// <summary>世界 XY 换格子。Canvas 按 mapRect 的矩形比例换算；没指定 mapRect 时按导航原点换算。</summary>
        public Vector2Int WorldToCell(Vector2 world)
        {
            if (!IsInitialized) return new Vector2Int(-1, -1);
            if (mapRect != null) return CanvasToCell(world);
            if (rules.Topology == NRGridTopology2D.Hex6)
            {
                Vector2 local = world - space.Origin;
                return NRHexGrid2DGeometry.PixelToCell(local, data.Width, data.Height, space.CellSize.x, space.CellSize.y);
            }
            return space.WorldToGrid(world);
        }

        /// <summary>格子坐标（含 0.5 的格子中心）换回世界 XY。</summary>
        public Vector2 GridPointToWorld(Vector2 point)
        {
            if (!IsInitialized) return point;
            if (mapRect != null)
            {
                Rect rect = mapRect.rect;
                Vector3 local = new Vector3(
                    rect.xMin + point.x / data.Width * rect.width,
                    rect.yMin + point.y / data.Height * rect.height, 0f);
                Vector3 world = mapRect.TransformPoint(local);
                return new Vector2(world.x, world.y);
            }
            return space.Origin + Vector2.Scale(point, space.CellSize);
        }

        /// <summary>格子点在地图平面上的世界坐标。Canvas 相机有俯仰时，Z 会随上下变化。</summary>
        public Vector3 GridPointToWorldPosition(Vector2 point)
        {
            if (!IsInitialized || mapRect == null)
            {
                Vector2 flat = GridPointToWorld(point);
                return new Vector3(flat.x, flat.y, 0f);
            }
            Rect rect = mapRect.rect;
            Vector3 local = new Vector3(
                rect.xMin + point.x / data.Width * rect.width,
                rect.yMin + point.y / data.Height * rect.height, 0f);
            return mapRect.TransformPoint(local);
        }

        private void AssignWaypoints(NRPathFollower2D follower, List<Vector2> worldPoints)
        {
            if (mapRect == null || follower.transform.parent == null)
            {
                follower.SetWaypoints(worldPoints);
                return;
            }
            localPoints.Clear();
            Transform parent = follower.transform.parent;
            for (int i = 0; i < worldPoints.Count; i++)
            {
                Vector2 mapLocal = WorldXYToMapLocal(worldPoints[i]);
                Vector3 world = mapRect.TransformPoint(new Vector3(mapLocal.x, mapLocal.y, 0f));
                Vector3 parentLocal = parent.InverseTransformPoint(world);
                localPoints.Add(new Vector2(parentLocal.x, parentLocal.y));
            }
            follower.SetLocalWaypoints(localPoints);
        }

        private Vector2Int CellOfFollower(NRPathFollower2D follower)
        {
            if (mapRect != null && follower.transform.parent != null)
            {
                Vector3 local = follower.transform.localPosition;
                Vector3 world = follower.transform.parent.TransformPoint(new Vector3(local.x, local.y, 0f));
                return WorldToCell(new Vector2(world.x, world.y));
            }
            return WorldToCell(follower.transform.position);
        }

        /// <summary>格子路径收成世界路点。漏斗关闭时只走原来的优化器。</summary>
        private void AppendWorldPoints(List<int> ids, List<Vector2> worldPoints)
        {
            worldPoints.Clear();
            int width = data.Width;
            if (!optimizePath || corridor == null)
            {
                for (int i = 0; i < ids.Count; i++)
                {
                    int x = ids[i] % width, y = ids[i] / width;
                    Vector2 grid = rules.Topology == NRGridTopology2D.Hex6
                        ? NRHexGrid2DGeometry.Center(x, y, 1f, 1f)
                        : new Vector2(x + 0.5f, y + 0.5f);
                    worldPoints.Add(GridPointToWorld(grid));
                }
                return;
            }
            List<Vector2> optimized = useFunnel && rules.Topology == NRGridTopology2D.Square4
                ? NRFunnelOptimizer2D.Optimize(ids, width, corridor, edgePreference)
                : NRPathOptimizer2D.Optimize(ids, width, corridor, edgePreference);
            for (int i = 0; i < optimized.Count; i++)
                worldPoints.Add(GridPointToWorld(optimized[i]));
        }

        private void DrainSchedule()
        {
            LastDrainApplied = 0;
            frameProfile = default(NRNavigationFrameProfile);
            if (!IsInitialized || pending.Count == 0)
            {
                optimizeWork.Cancel();
                LastDrainMilliseconds = 0f;
                LastFrameProfile = default(NRNavigationFrameProfile);
                return;
            }
            if (astarBuffers == null) astarBuffers = new NRAStar.Buffers();
            frameWatch.Restart();
            int applied = 0;
            int limit = Mathf.Max(1, maxPathsPerFrame);
            int threshold = Mathf.Max(2, sharedGoalThreshold);
            float budget = Mathf.Max(0.5f, frameSearchBudgetMs);
            while (pending.Count > 0 && applied < limit)
            {
                int near = FindNearIndex();
                if (near >= 0)
                {
                    if (applied > 0 && OverBudget(budget)) break;
                    FinishAt(near, true, budget, true);
                    applied++;
                    continue;
                }
                int resume = FindOptimizeResume();
                if (resume >= 0)
                {
                    if (applied > 0 && OverBudget(budget)) break;
                    if (FinishAt(resume, false, budget, false) == ApplyStatus.Yield) break;
                    applied++;
                    continue;
                }
                int ready = FindReadyIndex();
                if (ready >= 0)
                {
                    if (applied > 0 && OverBudget(budget)) break;
                    if (FinishAt(ready, true, budget, false) == ApplyStatus.Yield) break;
                    applied++;
                    continue;
                }
                if (applied > 0 && OverBudget(budget)) break;
                int hot = HottestGoal(out int hotCount);
                if (hot >= 0 && hotCount >= threshold && !flow.Matches(hot))
                {
                    TimeFlowBuild(hot);
                    if (OverBudget(budget)) break;
                    continue;
                }
                if (FinishAt(0, false, budget, false) == ApplyStatus.Yield) break;
                applied++;
            }
            LastDrainMilliseconds = (float)frameWatch.Elapsed.TotalMilliseconds;
            LastDrainApplied = applied;
            LastFrameProfile = frameProfile;
            frameWatch.Stop();
        }

        private bool OverBudget(float budget)
        {
            return frameWatch.Elapsed.TotalMilliseconds >= budget;
        }

        private void TimeFlowBuild(int goalId)
        {
            sliceWatch.Restart();
            flow.Build(graph, goalId);
            float ms = (float)sliceWatch.Elapsed.TotalMilliseconds;
            frameProfile.FlowBuildCount++;
            frameProfile.FlowBuildMilliseconds += ms;
            Vector2Int cell = CellOf(goalId);
            NoteSlowest("距离场", ms, cell, cell);
        }

        private enum ApplyStatus { Miss, Hit, Yield }

        private ApplyStatus FinishAt(int index, bool sharedField, float budget, bool completeNow)
        {
            PendingMove req = pending[index];
            pending.RemoveAt(index);
            ApplyStatus status = (req.Follower != null || req.HasStart)
                ? TryApply(req, sharedField, budget, completeNow)
                : ApplyStatus.Miss;
            if (status == ApplyStatus.Yield)
            {
                pending.Insert(0, req);
                return status;
            }
            if (req.Client != null) req.Client.OnMoveResolved(req.Ticket, status == ApplyStatus.Hit);
            return status;
        }

        private ApplyStatus TryApply(PendingMove req, bool sharedField, float budget, bool completeNow)
        {
            bool resume = !completeNow && optimizeWork.Matches(req.Follower, req.Ticket, req.GoalId);
            Vector2Int start;
            Vector2Int goal;
            if (!resume)
            {
                if (optimizeWork.Active && !completeNow) optimizeWork.Cancel();
                int startId;
                if (req.HasStart)
                    startId = req.StartId;
                else
                {
                    Vector2Int startCell = CellOfFollower(req.Follower);
                    if (!CanStand(startCell))
                    {
                        NoteFailure(startCell, CellOf(req.GoalId), "出发时脚下格子不能站");
                        return ApplyStatus.Miss;
                    }
                    startId = startCell.y * data.Width + startCell.x;
                }
                start = CellOf(startId);
                goal = CellOf(req.GoalId);
                bool usedField = sharedField && flow.Matches(req.GoalId);
                if (usedField)
                {
                    sliceWatch.Restart();
                    bool fieldHit = flow.TryWritePath(startId, pathIds);
                    float readMs = (float)sliceWatch.Elapsed.TotalMilliseconds;
                    frameProfile.FlowReadCount++;
                    frameProfile.FlowReadMilliseconds += readMs;
                    NoteSlowest("距离场取路", readMs, start, goal);
                    if (!fieldHit) TimeSearch(startId, req.GoalId, start, goal);
                }
                else
                    TimeSearch(startId, req.GoalId, start, goal);
                if (pathIds.Count == 0)
                {
                    NoteFailure(start, goal, usedField ? "距离场和搜索都没有找到路" : "搜索没有找到路");
                    return ApplyStatus.Miss;
                }
                bool slice = !completeNow && optimizePath && corridor != null
                    && !(useFunnel && rules.Topology == NRGridTopology2D.Square4);
                if (!slice)
                {
                    sliceWatch.Restart();
                    AppendWorldPoints(pathIds, scheduledPoints);
                    NoteOptimize(start, goal);
                    return FinishPoints(req, start, goal);
                }
                optimizeWork.Load(pathIds, data.Width, corridor, edgePreference,
                    req.Follower, req.Ticket, req.GoalId, start, goal);
            }
            else
            {
                start = optimizeWork.StartCell;
                goal = optimizeWork.GoalCell;
            }

            sliceWatch.Restart();
            bool done = optimizeWork.Advance(corridor, frameWatch, budget);
            if (done)
            {
                optimizeWork.CopyTo(gridPoints);
                scheduledPoints.Clear();
                for (int i = 0; i < gridPoints.Count; i++)
                    scheduledPoints.Add(GridPointToWorld(gridPoints[i]));
                optimizeWork.Cancel();
            }
            NoteOptimize(start, goal);
            if (!done) return ApplyStatus.Yield;
            return FinishPoints(req, start, goal);
        }

        private void NoteOptimize(Vector2Int start, Vector2Int goal)
        {
            float optimizeMs = (float)sliceWatch.Elapsed.TotalMilliseconds;
            frameProfile.OptimizeMilliseconds += optimizeMs;
            NoteSlowest("路径优化", optimizeMs, start, goal);
        }

        private ApplyStatus FinishPoints(PendingMove req, Vector2Int start, Vector2Int goal)
        {
            if (scheduledPoints.Count == 0)
            {
                NoteFailure(start, goal, "路点生成失败");
                return ApplyStatus.Miss;
            }
            if (req.Follower != null)
            {
                AssignWaypoints(req.Follower, scheduledPoints);
                RememberHanded(req.Follower, req.Client, req.Ticket);
            }
            return ApplyStatus.Hit;
        }

        private void RememberHanded(NRPathFollower2D follower, INRNavigationMoveClient client, int ticket)
        {
            for (int i = 0; i < handed.Count; i++)
            {
                if (handed[i].Follower == follower)
                {
                    handed[i] = new HandedMove { Follower = follower, Client = client, Ticket = ticket };
                    return;
                }
            }
            handed.Add(new HandedMove { Follower = follower, Client = client, Ticket = ticket });
        }

        private void ForgetHanded(NRPathFollower2D follower)
        {
            if (follower == null) return;
            for (int i = handed.Count - 1; i >= 0; i--)
                if (handed[i].Follower == follower) handed.RemoveAt(i);
        }

        private void ReleaseHanded()
        {
            for (int i = 0; i < handed.Count; i++)
            {
                HandedMove move = handed[i];
                bool moving = move.Follower != null && move.Follower.IsMoving;
                if (move.Follower != null) move.Follower.Stop();
                bool destroyed = move.Client is UnityEngine.Object unityObject && unityObject == null;
                if (moving && move.Client != null && !destroyed)
                    move.Client.OnMoveResolved(move.Ticket, false);
            }
            handed.Clear();
        }

        private void TimeSearch(int startId, int goalId, Vector2Int start, Vector2Int goal)
        {
            bool jps = searchMode == SearchMode.JPS && NRGridPathfinder2D.SupportsJumpPointSearch(rules);
            sliceWatch.Restart();
            NRGridPathfinder2D.CopyPath(graph, data, corridor, rules, startId, goalId, jps, astarBuffers, pathIds);
            float ms = (float)sliceWatch.Elapsed.TotalMilliseconds;
            if (jps)
            {
                frameProfile.JpsCount++;
                frameProfile.JpsMilliseconds += ms;
                NoteSlowest("JPS", ms, start, goal);
            }
            else
            {
                frameProfile.AStarCount++;
                frameProfile.AStarMilliseconds += ms;
                NoteSlowest("A*", ms, start, goal);
            }
        }

        private void NoteSlowest(string kind, float milliseconds, Vector2Int start, Vector2Int goal)
        {
            if (milliseconds < frameProfile.SlowestMilliseconds) return;
            frameProfile.SlowestMilliseconds = milliseconds;
            frameProfile.SlowestKind = kind;
            frameProfile.SlowestStart = start;
            frameProfile.SlowestGoal = goal;
        }

        private void NoteFailure(Vector2Int start, Vector2Int goal, string reason)
        {
            if (scheduleFailures.Count >= 16) return;
            scheduleFailures.Add(new NRNavigationScheduleFailure
            {
                Start = start,
                Goal = goal,
                Reason = reason
            });
        }

        private Vector2Int CellOf(int id)
        {
            int width = data.Width;
            return new Vector2Int(id % width, id / width);
        }

        private int FindNearIndex()
        {
            int limit = nearPathCells;
            if (limit <= 0) return -1;
            for (int i = 0; i < pending.Count; i++)
            {
                if (IsNear(pending[i], limit)) return i;
            }
            return -1;
        }

        private bool IsNear(PendingMove req, int limit)
        {
            Vector2Int goal = CellOf(req.GoalId);
            Vector2Int start;
            if (req.HasStart)
                start = CellOf(req.StartId);
            else if (req.Follower != null)
                start = CellOfFollower(req.Follower);
            else
                return false;
            if (start.x < 0 || goal.x < 0) return false;
            int dx = Mathf.Abs(start.x - goal.x);
            int dy = Mathf.Abs(start.y - goal.y);
            return Mathf.Max(dx, dy) <= limit;
        }

        private int FindOptimizeResume()
        {
            if (!optimizeWork.Active) return -1;
            for (int i = 0; i < pending.Count; i++)
            {
                PendingMove req = pending[i];
                if (optimizeWork.Matches(req.Follower, req.Ticket, req.GoalId)) return i;
            }
            optimizeWork.Cancel();
            return -1;
        }

        private int FindReadyIndex()
        {
            if (!flow.IsReady) return -1;
            int goal = flow.GoalId;
            for (int i = 0; i < pending.Count; i++)
            {
                if (pending[i].GoalId == goal) return i;
            }
            return -1;
        }

        private int HottestGoal(out int count)
        {
            count = 0;
            int best = -1;
            for (int i = 0; i < pending.Count; i++)
            {
                int goal = pending[i].GoalId;
                int n = 0;
                for (int j = 0; j < pending.Count; j++)
                {
                    if (pending[j].GoalId == goal) n++;
                }
                if (n > count)
                {
                    count = n;
                    best = goal;
                }
            }
            return best;
        }

        private void RejectPending()
        {
            optimizeWork.Cancel();
            if (rejecting || pending.Count == 0) return;
            rejecting = true;
            reject.Clear();
            for (int i = 0; i < pending.Count; i++) reject.Add(pending[i]);
            pending.Clear();
            for (int i = 0; i < reject.Count; i++)
            {
                PendingMove req = reject[i];
                if (req.Client != null) req.Client.OnMoveResolved(req.Ticket, false);
            }
            reject.Clear();
            rejecting = false;
        }

        private Vector2Int CanvasToCell(Vector2 world)
        {
            Rect rect = mapRect.rect;
            if (rect.width <= 0f || rect.height <= 0f) return new Vector2Int(-1, -1);
            // 相机有俯仰时，地图上下方向会改变世界 Z。只用中心点的 Z 会把下方格子投出地图。
            Vector2 onPlane = WorldXYToMapLocal(world);
            float u = (onPlane.x - rect.xMin) / rect.width;
            float v = (onPlane.y - rect.yMin) / rect.height;
            if (rules.Topology == NRGridTopology2D.Hex6)
                return NRHexGrid2DGeometry.PixelToCell(
                    new Vector2(u * data.Width, v * data.Height), data.Width, data.Height, 1f, 1f);
            return new Vector2Int(Mathf.FloorToInt(u * data.Width), Mathf.FloorToInt(v * data.Height));
        }

        private Vector2 WorldXYToMapLocal(Vector2 world)
        {
            Vector3 origin = mapRect.TransformPoint(Vector3.zero);
            Vector3 axisX = mapRect.TransformVector(Vector3.right);
            Vector3 axisY = mapRect.TransformVector(Vector3.up);
            float dx = world.x - origin.x;
            float dy = world.y - origin.y;
            float det = axisX.x * axisY.y - axisY.x * axisX.y;
            if (Mathf.Abs(det) < 0.000001f)
            {
                Vector3 fallback = mapRect.InverseTransformPoint(new Vector3(world.x, world.y, mapRect.position.z));
                return new Vector2(fallback.x, fallback.y);
            }
            return new Vector2(
                (dx * axisY.y - dy * axisY.x) / det,
                (axisX.x * dy - axisX.y * dx) / det);
        }
    }
}
