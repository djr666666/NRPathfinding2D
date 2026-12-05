using UnityEngine;

namespace NRPathfinding
{
    /// <summary>
    /// 左键移动当前选中的角色，数字键 1 到 5 切换。M 让列表里的角色走向各自的随机终点。
    /// F9 在界面上生成 100 个角色，各自寻路走起来。结果在 Console。
    /// </summary>
    public sealed class NRCanvasMultiAgentDemo2D : MonoBehaviour
    {
        [SerializeField] private NRNavigationManager2D navigation;
        [SerializeField] private RectTransform mapRect;
        [SerializeField] private Camera uiCamera;
        [SerializeField] private NRNavigationAgent2D[] agents;
        [SerializeField] private int selectedAgent;
        [SerializeField] private int randomAttemptsPerAgent = 60;

        private void Start()
        {
            if (agents == null) return;
            foreach (var agent in agents)
                if (agent != null && navigation != null) agent.SetNavigation(navigation);
        }

        private void Update()
        {
            if (Input.GetKeyDown(KeyCode.F9) && navigation != null)
            {
                NRNavigationStressLog2D stress = GetComponent<NRNavigationStressLog2D>();
                if (stress == null) stress = gameObject.AddComponent<NRNavigationStressLog2D>();
                stress.Begin(navigation);
            }
            if (agents == null || agents.Length == 0 || navigation == null || !navigation.IsInitialized) return;
            for (int i = 0; i < Mathf.Min(agents.Length, 5); i++)
                if (Input.GetKeyDown((KeyCode)((int)KeyCode.Alpha1 + i))) selectedAgent = i;

            if (Input.GetKeyDown(KeyCode.M)) MoveAllRandomly();
            if (!Input.GetMouseButtonDown(0) || mapRect == null) return;
            Vector2 local;
            if (!RectTransformUtility.ScreenPointToLocalPointInRectangle(mapRect, Input.mousePosition, uiCamera, out local)) return;
            if (!mapRect.rect.Contains(local)) return;
            if (selectedAgent < 0 || selectedAgent >= agents.Length || agents[selectedAgent] == null) return;
            Vector3 p = mapRect.TransformPoint(new Vector3(local.x, local.y, 0f));
            agents[selectedAgent].MoveTo(new Vector2(p.x, p.y));
        }

        public void MoveAllRandomly()
        {
            if (agents == null || navigation == null || !navigation.IsInitialized) return;
            Vector2Int size = navigation.GridSize;
            if (size.x <= 0 || size.y <= 0) return;
            foreach (var agent in agents)
            {
                if (agent == null) continue;
                for (int attempt = 0; attempt < Mathf.Max(1, randomAttemptsPerAgent); attempt++)
                {
                    var cell = new Vector2Int(Random.Range(0, size.x), Random.Range(0, size.y));
                    if (!navigation.CanStand(cell)) continue;
                    Vector2 world = navigation.GridPointToWorld(new Vector2(cell.x + 0.5f, cell.y + 0.5f));
                    if (agent.MoveTo(world)) break;
                }
            }
        }
    }
}
