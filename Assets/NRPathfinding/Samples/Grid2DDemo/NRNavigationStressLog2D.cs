using System;
using System.Collections.Generic;
using UnityEngine;
using UnityEngine.UI;

namespace NRPathfinding
{
    /// <summary>
    /// 按 F9 在界面上生成 100 个角色，放到不同起点，再让他们走向不同终点。
    /// 寻路仍走 Manager 的分帧队列。跑完后 Console 打一行结果。再按 F9 会先清掉上一批。
    /// </summary>
    [DefaultExecutionOrder(200)]
    public sealed class NRNavigationStressLog2D : MonoBehaviour
    {
        [SerializeField] private NRNavigationManager2D navigation;
        [SerializeField] private int spawnCount = 100;
        [SerializeField] private int seed = 1;
        [SerializeField, Tooltip("勾选后，进入播放就生成这一批角色并开始走。")]
        private bool runOnStart;

        private struct SpawnedRole
        {
            public NRNavigationAgent2D Agent;
            public Vector2Int Start;
            public Vector2Int Goal;
            public bool Accepted;
        }

        private readonly List<SpawnedRole> spawned = new List<SpawnedRole>(128);
        private List<Vector2Int> standable;
        private System.Random random;
        private bool measuring;
        private bool waitingArrival;
        private float arrivalStartTime;
        private int frames;
        private int queued;
        private float maxDrain;
        private float drainSum;
        private float maxFrameMs;
        private long memoryStart;
        private long memoryPeak;
        private NRNavigationFrameProfile peakProfile;
        private bool havePeak;

        private void Start()
        {
            if (runOnStart) Begin(navigation);
        }

        private void Update()
        {
            if (Input.GetKeyDown(KeyCode.F9)) Begin(navigation);
        }

        [ContextMenu("生成 100 个角色并走路")]
        public void RunFromMenu()
        {
            Begin(navigation);
        }

        public void Begin(NRNavigationManager2D manager)
        {
            if (manager != null) navigation = manager;
            if (measuring)
            {
                Debug.Log("上一批还在走，等到达结果出来再按 F9。", this);
                return;
            }
            if (navigation == null || !navigation.IsInitialized)
            {
                Debug.LogError("压力测试需要一个已经初始化的 NRNavigationManager2D。", this);
                return;
            }
            standable = CollectStandableCells();
            if (standable.Count < 2)
            {
                Debug.LogError("可站格子少于 2 个，无法放角色。", this);
                return;
            }

            NRNavigationAgent2D template = FindTemplate();
            if (template == null)
            {
                Debug.LogError("场景里没有可复制的界面角色。请先放一个带 NRNavigationAgent2D 的方块。", this);
                return;
            }

            random = new System.Random(seed);
            navigation.ClearScheduleLog();
            ClearSpawned();
            queued = SpawnAndWalk(template, Mathf.Max(1, spawnCount));
            frames = 0;
            maxDrain = 0f;
            drainSum = 0f;
            maxFrameMs = 0f;
            havePeak = false;
            peakProfile = default(NRNavigationFrameProfile);
            waitingArrival = false;
            memoryStart = GC.GetTotalMemory(false);
            memoryPeak = memoryStart;
            measuring = true;
            Debug.Log("已在界面生成 " + queued + " 个角色，正在分帧寻路。角色会陆续起步。", this);
        }

        private void LateUpdate()
        {
            if (!measuring || navigation == null) return;
            if (!waitingArrival)
            {
                frames++;
                float drain = navigation.LastDrainMilliseconds;
                drainSum += drain;
                if (drain > maxDrain)
                {
                    maxDrain = drain;
                    peakProfile = navigation.LastFrameProfile;
                    havePeak = true;
                }
                float frameMs = Time.unscaledDeltaTime * 1000f;
                if (frameMs > maxFrameMs) maxFrameMs = frameMs;
                long memory = GC.GetTotalMemory(false);
                if (memory > memoryPeak) memoryPeak = memory;
                if (navigation.ScheduledMoveCount == 0)
                {
                    LogPathPhase();
                    waitingArrival = true;
                    arrivalStartTime = Time.unscaledTime;
                }
                return;
            }
            if (AllSettled() || Time.unscaledTime - arrivalStartTime >= 25f)
                LogArrival();
        }

        private void LogPathPhase()
        {
            int acceptedPath = 0;
            int failed = 0;
            for (int i = 0; i < spawned.Count; i++)
            {
                NRNavigationAgent2D agent = spawned[i].Agent;
                if (agent == null) continue;
                if (agent.State == NRNavigationAgent2D.NavigationState.Failed) failed++;
                else acceptedPath++;
            }
            Debug.Log(
                "寻路阶段：出发 " + queued
                + "，接到路 " + acceptedPath
                + "，寻路失败 " + failed
                + "，帧数 " + frames
                + "，寻路最长 " + maxDrain.ToString("F2") + " ms"
                + "，寻路合计 " + drainSum.ToString("F2") + " ms"
                + "，整帧最长 " + maxFrameMs.ToString("F2") + " ms"
                + "，托管峰值升高 " + FormatBytes(memoryPeak - memoryStart)
                + "（不含生成角色）。平均 "
                + (frames > 0 ? (drainSum / frames).ToString("F2") : "0")
                + " ms 是每帧队列时间，不是单条路。",
                this);
            if (havePeak)
            {
                Debug.Log(
                    "峰值帧：最慢任务 " + peakProfile.SlowestKind
                    + " " + peakProfile.SlowestMilliseconds.ToString("F2") + " ms"
                    + "，格子 " + peakProfile.SlowestStart + " → " + peakProfile.SlowestGoal
                    + "。这一帧 A* " + peakProfile.AStarCount + " 次 " + peakProfile.AStarMilliseconds.ToString("F2") + " ms"
                    + "，JPS " + peakProfile.JpsCount + " 次 " + peakProfile.JpsMilliseconds.ToString("F2") + " ms"
                    + "，铺距离场 " + peakProfile.FlowBuildCount + " 次 " + peakProfile.FlowBuildMilliseconds.ToString("F2") + " ms"
                    + "，取距离场 " + peakProfile.FlowReadCount + " 次 " + peakProfile.FlowReadMilliseconds.ToString("F2") + " ms"
                    + "，路径优化 " + peakProfile.OptimizeMilliseconds.ToString("F2") + " ms。",
                    this);
            }
            for (int i = 0; i < spawned.Count; i++)
            {
                if (spawned[i].Accepted) continue;
                SpawnedRole role = spawned[i];
                Debug.Log("寻路失败：起点 " + role.Start + "，终点 " + role.Goal + "，原因：起点或终点不能站，没有进队列。", role.Agent);
            }
            for (int i = 0; i < navigation.ScheduleFailureCount; i++)
            {
                NRNavigationScheduleFailure failure = navigation.GetScheduleFailure(i);
                Debug.Log("寻路失败：起点 " + failure.Start + "，终点 " + failure.Goal + "，原因：" + failure.Reason + "。", this);
            }
        }

        private void LogArrival()
        {
            measuring = false;
            int arrived = 0;
            int failed = 0;
            int walking = 0;
            for (int i = 0; i < spawned.Count; i++)
            {
                NRNavigationAgent2D agent = spawned[i].Agent;
                if (agent == null) continue;
                if (agent.State == NRNavigationAgent2D.NavigationState.Arrived) arrived++;
                else if (agent.State == NRNavigationAgent2D.NavigationState.Failed) failed++;
                else walking++;
            }
            Debug.Log(
                "到达阶段：到达 " + arrived
                + "，寻路失败 " + failed
                + "，超时仍在走 " + walking
                + "。到达阶段才表示路走完了。",
                this);
        }

        private bool AllSettled()
        {
            for (int i = 0; i < spawned.Count; i++)
            {
                NRNavigationAgent2D agent = spawned[i].Agent;
                if (agent == null) continue;
                if (agent.State != NRNavigationAgent2D.NavigationState.Arrived &&
                    agent.State != NRNavigationAgent2D.NavigationState.Failed)
                    return false;
            }
            return true;
        }

        private int SpawnAndWalk(NRNavigationAgent2D template, int count)
        {
            int placed = 0;
            var usedStarts = new HashSet<int>();
            for (int i = 0; i < count; i++)
            {
                int startIndex = PickIndex(usedStarts);
                if (startIndex < 0) break;
                int goalIndex = startIndex;
                for (int attempt = 0; attempt < 8 && goalIndex == startIndex; attempt++)
                    goalIndex = random.Next(standable.Count);
                if (goalIndex == startIndex) continue;

                NRNavigationAgent2D agent = Instantiate(template, template.transform.parent);
                agent.name = "压测角色 " + (i + 1);
                agent.gameObject.SetActive(true);
                RectTransform rect = agent.GetComponent<RectTransform>();
                if (rect != null)
                {
                    rect.sizeDelta = new Vector2(16f, 16f);
                    rect.SetAsLastSibling();
                }
                Image image = agent.GetComponent<Image>();
                if (image != null)
                {
                    image.raycastTarget = false;
                    image.color = Color.HSVToRGB((i % 12) / 12f, 0.75f, 1f);
                }
                agent.SetNavigation(navigation);
                Vector2Int startCell = standable[startIndex];
                Vector2Int goalCell = standable[goalIndex];
                agent.transform.position = navigation.GridPointToWorldPosition(
                    new Vector2(startCell.x + 0.5f, startCell.y + 0.5f));
                bool accepted = agent.MoveTo(CellCenter(goalCell));
                spawned.Add(new SpawnedRole
                {
                    Agent = agent,
                    Start = startCell,
                    Goal = goalCell,
                    Accepted = accepted
                });
                if (accepted) placed++;
            }
            return placed;
        }

        private bool IsSpawned(NRNavigationAgent2D agent)
        {
            for (int i = 0; i < spawned.Count; i++)
            {
                if (spawned[i].Agent == agent) return true;
            }
            return false;
        }

        private NRNavigationAgent2D FindTemplate()
        {
            NRNavigationAgent2D[] agents = FindObjectsOfType<NRNavigationAgent2D>();
            for (int i = 0; i < agents.Length; i++)
            {
                NRNavigationAgent2D agent = agents[i];
                if (agent == null || IsSpawned(agent)) continue;
                if (agent.GetComponent<RectTransform>() == null) continue;
                if (agent.Navigation != null && agent.Navigation != navigation) continue;
                return agent;
            }
            return null;
        }

        private void ClearSpawned()
        {
            for (int i = 0; i < spawned.Count; i++)
            {
                if (spawned[i].Agent != null) Destroy(spawned[i].Agent.gameObject);
            }
            spawned.Clear();
        }

        private int PickIndex(HashSet<int> used)
        {
            for (int attempt = 0; attempt < 16; attempt++)
            {
                int index = random.Next(standable.Count);
                if (used.Add(index)) return index;
            }
            return -1;
        }

        private List<Vector2Int> CollectStandableCells()
        {
            Vector2Int size = navigation.GridSize;
            var cells = new List<Vector2Int>();
            for (int y = 0; y < size.y; y++)
                for (int x = 0; x < size.x; x++)
                {
                    var cell = new Vector2Int(x, y);
                    if (navigation.CanStand(cell)) cells.Add(cell);
                }
            return cells;
        }

        private Vector2 CellCenter(Vector2Int cell)
        {
            return navigation.GridPointToWorld(new Vector2(cell.x + 0.5f, cell.y + 0.5f));
        }

        private static string FormatBytes(long bytes)
        {
            if (bytes < 0) return "下降 " + FormatBytes(-bytes);
            if (bytes < 1024) return bytes + " B";
            if (bytes < 1024 * 1024) return (bytes / 1024f).ToString("F1") + " KB";
            return (bytes / (1024f * 1024f)).ToString("F2") + " MB";
        }
    }
}
