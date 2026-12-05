#if UNITY_EDITOR
using System;
using System.Collections.Generic;
using System.Diagnostics;
using System.IO;
using System.Text;
using UnityEditor;
using UnityEngine;

namespace NRPathfinding.Editor
{
    /// <summary>
    /// NR Navigation Map Editor V5.3: authoring workspace and runtime grid export.
    /// Red = blocked; White = walkable. No SO, Canvas or Scene dependency.
    /// Unity 2021.3 compatible. Editor-only.
    /// </summary>
    [Serializable]
    internal sealed class NRNavigationMapProject
    {
        public int version = 2;
        public string mapId;
        public string sourceAssetPath;
        public string maskFileName;
        // 旧工程兼容字段：V5.3 不再生成第二张导航 PNG。
        public string finalGridFileName;
        public int imageWidth;
        public int imageHeight;
        public int gridWidth;
        public int gridHeight;
        public int pixelsPerCellX;
        public int pixelsPerCellY;
        public float originX;
        public float originY;
        public float worldWidth;
        public float worldHeight;
        public bool conservativeSampling;
        public int blockedCoverageThreshold = 1;
        public bool allowDiagonal;
        public int cornerRule;
        public int diagonalCostMode;
        public int topology;
        public int radiusCells;
        public float edgePreference;
        public bool optimizePath;
    }


    public sealed class NRNavigationMapEditorWindow : EditorWindow
    {
        private enum Tool { Pan, Brush, Eraser, Wand, Polygon, Rectangle, Ellipse, Eyedropper, PathTest }
        private enum PaintValue { Blocked, Walkable }

        private const float LeftWidth = 150f;
        private const float NavigationWidth = 268f;
        private const float EditingWidth = 236f;
        private const float HeaderHeight = 28f;
        private const float PathDockHeight = 196f;
        private const int HistoryLimit = 12;
        private const int MaxGridLines = 3000;
        private const int MaxPixelCount = 32 * 1024 * 1024;
        private static readonly Color32 Red = new Color32(255, 0, 0, 255);
        private static readonly Color32 White = new Color32(255, 255, 255, 255);

        [SerializeField] private Texture2D source;
        [SerializeField] private float zoom = 1f;
        [SerializeField] private Vector2 pan = new Vector2(20, 20);
        [SerializeField] private Tool tool = Tool.Wand;
        [SerializeField] private PaintValue paint = PaintValue.Blocked;
        [SerializeField] private float brushRadius = 12f;
        [SerializeField] private float opacity = 0.55f;
        [SerializeField] private float tolerance = 0.20f;
        [SerializeField] private bool contiguous = true;
        [SerializeField] private bool showOverlay = true;
        [SerializeField] private bool showSelection = false;
        [SerializeField] private bool showGrid = true;
        [SerializeField] private int gridWidth = 0;
        [SerializeField] private int gridHeight = 0;
        [SerializeField] private int pixelsPerCellX = 8;
        [SerializeField] private int pixelsPerCellY = 8;
        [SerializeField] private bool snapToolsToGrid = false;
        private bool shapeDragging;
        private Vector2 shapeStart;
        private Vector2 shapeEnd;
        private bool strokeChanged;
        private bool strokeStarted;
        [SerializeField] private string mapId = "Beach_01";
        [SerializeField] private Vector2 worldOrigin = Vector2.zero;
        [SerializeField] private Vector2 worldSize = new Vector2(15.36f, 10.24f);
        [SerializeField] private bool conservativeSampling = true;
        [SerializeField] private int blockedCoverageThreshold = 1;
        [SerializeField] private bool showFinalGrid = true;
        [SerializeField] private bool allowDiagonal = false;
        [SerializeField] private NRGridTopology2D topology = NRGridTopology2D.Square4;
        [SerializeField] private int agentRadiusCells = 0;
        [SerializeField] private float edgePreference = 1.5f;
        [SerializeField] private bool optimizePath = true;
        [SerializeField] private bool useFunnelPreview = false;
        [SerializeField] private bool useJpsExperimental = false;
        [SerializeField] private int benchmarkPairs = 40;
        [SerializeField] private int benchmarkSeed = 1;
        [SerializeField] private bool showCorridor = true;
        [SerializeField] private NRCornerRule2D cornerRule = NRCornerRule2D.Strict;
        [SerializeField] private NRDiagonalCostMode2D diagonalCostMode = NRDiagonalCostMode2D.Euclidean;
        [SerializeField] private int whiteHoleThreshold = 64;
        private Texture2D hexPreviewTexture;
        private bool hexPreviewDirty = true;
        private byte[] cachedWalkableBits;
        private bool walkableBitsDirty = true;
        private bool lastHexShowGrid;
        private bool lastHexShowFinalGrid;
        private Texture2D finalGridTexture;
        private bool finalGridDirty = true;
        private string workspacePath;
        [SerializeField] private int morphologyRadius = 3;
        [SerializeField] private int speckThreshold = 24;

        private Texture2D maskTexture;
        private Texture2D selectionTexture;
        private Color32[] mask;
        private Color32[] sourcePixels;
        private bool[] selection;
        private int selectedCount;
        private readonly List<Vector2Int> polygon = new List<Vector2Int>();
        private readonly List<Color32[]> history = new List<Color32[]>();
        private int historyIndex = -1;
        private int savedHistoryIndex = -1;
        private bool dirty;
        private bool dragging;
        private bool panning;
        private Vector2 lastMouse;
        private Vector2 lastBrushPixel;
        private string maskPath;
        private string status = "选择地图开始编辑";
        private Vector2 rightScroll;
        private Vector2 navigationScroll;
        private Vector2 pathDockScroll;
        private List<Vector2> optimizedTestPath;
        private NRPathCorridor2D testCorridor;
        private Rect lastCanvas;
        // Path test is editor-only and is never exported as navigation data.
        private Vector2Int? testStart;
        private Vector2Int? testGoal;
        private List<int> testPath;
        private string pathStatus = "点击地图选择起点，再点击选择终点。";
        private string singleSearchReport = "单次对照：先选起点和终点，再点重新计算路径。";
        private string benchmarkReport = "批量对照：尚未运行。";
        private const int MaxTestNodes = 12000;
        private const int MaxPathLength = 50000;


        [MenuItem("NRPathfinding/Navigation Map Editor 2D")]
        private static void Open() => GetWindow<NRNavigationMapEditorWindow>("NR Navigation 2D");

        private int W => source != null ? source.width : 0;
        private int H => source != null ? source.height : 0;

        private void UpdateGridDimensions()
        {
            if (source == null) { gridWidth = gridHeight = 0; return; }
            pixelsPerCellX = Mathf.Clamp(pixelsPerCellX, 1, 4096);
            pixelsPerCellY = Mathf.Clamp(pixelsPerCellY, 1, 4096);
            gridWidth = Mathf.CeilToInt(W / (float)pixelsPerCellX);
            if (topology == NRGridTopology2D.Hex6) gridWidth += 1; // 奇数行横向偏移后仍覆盖右边界
            gridHeight = topology == NRGridTopology2D.Hex6
                ? NRHexGrid2DGeometry.CalculateRows(H, pixelsPerCellY)
                : Mathf.CeilToInt(H / (float)pixelsPerCellY);
            Repaint();
        }

        private void OnEnable()
        {
            wantsMouseMove = true;
            Undo.undoRedoPerformed += OnUnityUndoRedo;
        }

        private void OnDisable()
        {
            Undo.undoRedoPerformed -= OnUnityUndoRedo;
            DestroyTextures();
        }

        private void OnUnityUndoRedo() => Repaint();

        private void OnGUI()
        {
            DrawHeader();
            float top = HeaderHeight * 2f;
            Rect body = new Rect(0, top, position.width, Mathf.Max(0, position.height - top));
            if (body.width < LeftWidth + NavigationWidth + EditingWidth + 140 || body.height < 180)
            {
                EditorGUI.HelpBox(body, "请将编辑器窗口拉大（建议宽度至少 850、高度至少 500）。", MessageType.Info);
                return;
            }
            float dock = tool == Tool.PathTest && source != null ? PathDockHeight : 0f;
            Rect left = new Rect(0, body.y, LeftWidth, body.height);
            Rect editing = new Rect(body.xMax - EditingWidth, body.y, EditingWidth, body.height);
            Rect navigation = new Rect(editing.xMin - NavigationWidth, body.y, NavigationWidth, body.height);
            Rect center = new Rect(left.xMax, body.y, navigation.xMin - left.xMax, body.height);
            Rect canvas = new Rect(center.x, center.y, center.width, center.height - dock);
            DrawLeft(left);
            DrawCanvas(canvas);
            if (dock > 0f)
                DrawPathDock(new Rect(center.x, canvas.yMax, center.width, dock));
            DrawNavigationPanel(navigation);
            DrawRight(editing);
        }

        private void DrawHeader()
        {
            GUILayout.BeginHorizontal(EditorStyles.toolbar, GUILayout.Height(HeaderHeight));
            GUILayout.Label("NR Navigation Editor 2D", EditorStyles.boldLabel, GUILayout.Width(200));
            GUILayout.FlexibleSpace();
            GUILayout.EndHorizontal();

            GUILayout.BeginHorizontal(EditorStyles.toolbar, GUILayout.Height(HeaderHeight));
            if (GUILayout.Button("打开工程", EditorStyles.toolbarButton, GUILayout.Width(74))) LoadWorkspace();
            if (GUILayout.Button("导出导航数据", EditorStyles.toolbarButton, GUILayout.Width(110))) ExportNavigationPackage();
            if (GUILayout.Button("适应窗口", EditorStyles.toolbarButton, GUILayout.Width(76))) Fit();
            using (new EditorGUI.DisabledScope(historyIndex <= 0))
                if (GUILayout.Button("撤销", EditorStyles.toolbarButton, GUILayout.Width(48))) UndoMask();
            using (new EditorGUI.DisabledScope(historyIndex < 0 || historyIndex >= history.Count - 1))
                if (GUILayout.Button("重做", EditorStyles.toolbarButton, GUILayout.Width(48))) RedoMask();
            if (GUILayout.Button("导入 PNG", EditorStyles.toolbarButton, GUILayout.Width(76))) ImportMask();
            GUILayout.FlexibleSpace();
            GUILayout.EndHorizontal();
        }

        private void DrawLeft(Rect rect)
        {
            EditorGUI.DrawRect(rect, new Color(0.19f, 0.22f, 0.26f));
            GUILayout.BeginArea(new Rect(rect.x + 8, rect.y + 8, rect.width - 16, rect.height - 16));
            GUILayout.Label("编辑工具", EditorStyles.boldLabel);
            GUILayout.Space(8);
            ToolButton("平移 / 选择", Tool.Pan);
            ToolButton("画笔（连续）", Tool.Brush);
            ToolButton("橡皮擦（仅擦红色）", Tool.Eraser);
            ToolButton("魔棒选区", Tool.Wand);
            ToolButton("多边形", Tool.Polygon);
            ToolButton("拖拽矩形", Tool.Rectangle);
            ToolButton("拖拽圆 / 椭圆", Tool.Ellipse);
            ToolButton("吸管取色", Tool.Eyedropper);
            ToolButton("A* 路径测试", Tool.PathTest);
            GUILayout.Space(12);
            GUILayout.Label("绘制结果", EditorStyles.boldLabel);
            paint = (PaintValue)GUILayout.SelectionGrid((int)paint, new[] { "红色禁止", "白色可走" }, 1);
            GUILayout.Space(12);
            EditorGUILayout.HelpBox("滚轮缩放 / 中键平移\n左键画笔连续涂抹\n矩形与椭圆：按住拖动，松开填充\n橡皮擦：只把红色恢复为白色\nCtrl+Z 撤销 / Ctrl+Y 重做\n路径测试：依次点击起点和终点", MessageType.Info);
            GUILayout.EndArea();
        }

        private void ToolButton(string title, Tool value)
        {
            Color old = GUI.backgroundColor;
            if (tool == value) GUI.backgroundColor = new Color(0.36f, 0.83f, 0.74f);
            if (GUILayout.Button(title, GUILayout.Height(32))) { tool = value; dragging = false; Repaint(); }
            GUI.backgroundColor = old;
        }

        // 左侧配置栏：导航拓扑、采样精度、移动规则、路径优化。
        private void DrawNavigationPanel(Rect rect)
        {
            EditorGUI.DrawRect(rect, new Color(0.19f, 0.22f, 0.26f));
            GUILayout.BeginArea(new Rect(rect.x+8,rect.y+8,rect.width-16,rect.height-16));
            float previousLabelWidth = EditorGUIUtility.labelWidth;
            EditorGUIUtility.labelWidth = 96f;
            navigationScroll=EditorGUILayout.BeginScrollView(navigationScroll);
            GUILayout.Label("导航配置 / Navigation", EditorStyles.boldLabel);
            if(source != null)
            {
                EditorGUILayout.LabelField("原图像素", W+" × "+H);
                mapId=EditorGUILayout.TextField("地图 ID",mapId);
                worldOrigin=EditorGUILayout.Vector2Field("世界原点",worldOrigin);
                worldSize=EditorGUILayout.Vector2Field("世界尺寸",worldSize);
                GUILayout.Space(6);
                GUILayout.Label("格子大小（图片像素）",EditorStyles.boldLabel);
                int px=EditorGUILayout.IntField("每格宽",pixelsPerCellX);
                int py=EditorGUILayout.IntField("每格高",pixelsPerCellY);
                if(px!=pixelsPerCellX || py!=pixelsPerCellY)
                {
                    pixelsPerCellX=Mathf.Clamp(px,1,4096);
                    pixelsPerCellY=Mathf.Clamp(py,1,4096);
                    UpdateGridDimensions(); InvalidateFinalGrid();
                }
                EditorGUILayout.BeginHorizontal();
                foreach(int n in new[]{4,6,8,12,24,36})
                    if(GUILayout.Button(n.ToString(),GUILayout.MinWidth(24)))
                    { pixelsPerCellX=n; pixelsPerCellY=n; UpdateGridDimensions(); InvalidateFinalGrid(); }
                EditorGUILayout.EndHorizontal();
                EditorGUILayout.LabelField("导航网格",gridWidth+" × "+gridHeight);
                EditorGUILayout.LabelField("候选节点",((long)gridWidth*gridHeight).ToString("N0"));
                GUILayout.Space(8);
                GUILayout.Label("图连接方向",EditorStyles.boldLabel);
                var nextTopology=(NRGridTopology2D)EditorGUILayout.EnumPopup("邻接模式",topology);
                if(nextTopology!=topology)
                {
                    topology=nextTopology; allowDiagonal=topology==NRGridTopology2D.Square8;
                    // 拓扑切换只改变派生数据，不修改原始红白遮罩。
                    UpdateGridDimensions();
                    InvalidateFinalGrid();
                    ClearTestPath();
                    Repaint();
                }
                if(topology==NRGridTopology2D.Square8)
                {
                    var nextCorner=(NRCornerRule2D)EditorGUILayout.EnumPopup("穿角规则",cornerRule);
                    var nextCost=(NRDiagonalCostMode2D)EditorGUILayout.EnumPopup("斜向代价",diagonalCostMode);
                    if(nextCorner!=cornerRule || nextCost!=diagonalCostMode)
                    {cornerRule=nextCorner; diagonalCostMode=nextCost; InvalidateTestPath();}
                    EditorGUILayout.HelpBox("严格：两侧正交格都可走；宽松：至少一侧可走。真实距离按斜线长度计费。",MessageType.Info);
                }
                else if(topology==NRGridTopology2D.Hex6)
                    EditorGUILayout.HelpBox("六边形：尖顶 Odd-R 错行布局，已启用六边形网格、选格和多边形遮罩采样。格子宽高为外接矩形像素尺寸。",MessageType.Warning);
                else EditorGUILayout.HelpBox("四方向：上下左右，适合方格战棋。",MessageType.Info);
                GUILayout.Space(8);
                GUILayout.Label("最终格子判定",EditorStyles.boldLabel);
                bool nextConservative=EditorGUILayout.ToggleLeft("有红即禁",conservativeSampling);
                if(nextConservative!=conservativeSampling){conservativeSampling=nextConservative;InvalidateFinalGrid();}
                using(new EditorGUI.DisabledScope(conservativeSampling))
                {
                    int t=EditorGUILayout.IntSlider("红色覆盖阈值%",blockedCoverageThreshold,1,100);
                    if(t!=blockedCoverageThreshold){blockedCoverageThreshold=t;InvalidateFinalGrid();}
                }
                showFinalGrid=EditorGUILayout.ToggleLeft("显示整格结果",showFinalGrid);
                showGrid=EditorGUILayout.ToggleLeft("显示格线",showGrid);
                GUILayout.Space(8);
                GUILayout.Label("路径走廊与优化",EditorStyles.boldLabel);
                int r=EditorGUILayout.IntSlider("安全半径(格)",agentRadiusCells,0,5);
                float pref=EditorGUILayout.Slider("贴边惩罚",edgePreference,0f,5f);
                bool opt=EditorGUILayout.ToggleLeft("优化连续路径",optimizePath);
                bool funnel=EditorGUILayout.ToggleLeft("启用漏斗",useFunnelPreview);
                showCorridor=EditorGUILayout.ToggleLeft("显示安全走廊",showCorridor);
                if(r!=agentRadiusCells || !Mathf.Approximately(pref,edgePreference) || opt!=optimizePath || funnel!=useFunnelPreview)
                {agentRadiusCells=r;edgePreference=pref;optimizePath=opt;useFunnelPreview=funnel;InvalidateTestPath();}
                EditorGUILayout.HelpBox("勾选「启用漏斗」后绿线走漏斗；不勾走原来的优化。漏斗目前只处理四方向。",MessageType.Info);
                if (tool == Tool.PathTest)
                    EditorGUILayout.HelpBox("起点、终点、耗时和批量结果在地图下方，不再挤在这条窄栏里。", MessageType.None);
            }
            EditorGUILayout.EndScrollView();
            EditorGUIUtility.labelWidth = previousLabelWidth;
            GUILayout.EndArea();
        }

        private void DrawPathDock(Rect rect)
        {
            EditorGUI.DrawRect(rect, new Color(0.16f, 0.18f, 0.21f));
            EditorGUI.DrawRect(new Rect(rect.x, rect.y, rect.width, 1f), new Color(0.36f, 0.83f, 0.74f, 0.85f));
            GUILayout.BeginArea(new Rect(rect.x + 8f, rect.y + 6f, rect.width - 16f, rect.height - 10f));
            float previousLabelWidth = EditorGUIUtility.labelWidth;
            EditorGUIUtility.labelWidth = 64f;
            pathDockScroll = EditorGUILayout.BeginScrollView(pathDockScroll);
            EditorGUILayout.BeginHorizontal();

            EditorGUILayout.BeginVertical(GUILayout.Width(168f));
            GUILayout.Label("A* / JPS", EditorStyles.boldLabel);
            useJpsExperimental = EditorGUILayout.ToggleLeft("启用 JPS", useJpsExperimental);
            EditorGUILayout.LabelField("起点", testStart.HasValue ? testStart.Value.ToString() : "未选");
            EditorGUILayout.LabelField("终点", testGoal.HasValue ? testGoal.Value.ToString() : "未选");
            if (GUILayout.Button("重新计算路径")) CalculateTestPath();
            if (GUILayout.Button("清除路径测试")) ClearTestPath();
            EditorGUILayout.EndVertical();

            EditorGUILayout.BeginVertical(GUILayout.MinWidth(180f));
            GUILayout.Label("这一条路径", EditorStyles.boldLabel);
            EditorGUILayout.HelpBox(pathStatus, MessageType.None);
            EditorGUILayout.HelpBox(singleSearchReport, MessageType.None);
            EditorGUILayout.EndVertical();

            EditorGUILayout.BeginVertical(GUILayout.MinWidth(220f));
            GUILayout.Label("批量对照", EditorStyles.boldLabel);
            benchmarkPairs = EditorGUILayout.IntSlider("组数", benchmarkPairs, 10, 100);
            benchmarkSeed = EditorGUILayout.IntField("种子", benchmarkSeed);
            if (GUILayout.Button("运行 A* / JPS 批量对照")) RunSearchBenchmark();
            EditorGUILayout.HelpBox(benchmarkReport, MessageType.None);
            EditorGUILayout.EndVertical();

            EditorGUILayout.EndHorizontal();
            EditorGUILayout.EndScrollView();
            EditorGUIUtility.labelWidth = previousLabelWidth;
            GUILayout.EndArea();
        }

        // 右侧配置栏：原图、画笔、魔棒、形状、障碍清理。
        private void DrawRight(Rect rect)
        {
            EditorGUI.DrawRect(rect,new Color(0.19f,0.22f,0.26f));
            GUILayout.BeginArea(new Rect(rect.x+8,rect.y+8,rect.width-16,rect.height-16));
            float previousLabelWidth = EditorGUIUtility.labelWidth;
            EditorGUIUtility.labelWidth = 96f;
            rightScroll=EditorGUILayout.BeginScrollView(rightScroll);
            GUILayout.Label("美术与绘制 / Painting",EditorStyles.boldLabel);
            EditorGUI.BeginChangeCheck();
            Texture2D chosen=(Texture2D)EditorGUILayout.ObjectField("地图图片",source,typeof(Texture2D),false);
            if(EditorGUI.EndChangeCheck())ChangeSource(chosen);
            if(source!=null)EditorGUILayout.LabelField("遮罩 PNG",W+" × "+H);
            showOverlay=EditorGUILayout.ToggleLeft("显示遮罩",showOverlay);
            showSelection=EditorGUILayout.ToggleLeft("显示选区",showSelection);
            snapToolsToGrid=EditorGUILayout.ToggleLeft("画笔吸附格子",snapToolsToGrid);
            float nextOpacity=EditorGUILayout.Slider("遮罩透明度",opacity,0,1);
            if (!Mathf.Approximately(nextOpacity,opacity)) { opacity=nextOpacity; hexPreviewDirty=true; }
            GUILayout.Space(8);
            GUILayout.Label("画笔 / 魔棒",EditorStyles.boldLabel);
            brushRadius=EditorGUILayout.Slider("画笔半径(像素)",brushRadius,1,128);
            tolerance=EditorGUILayout.Slider("颜色容差",tolerance,0.01f,0.9f);
            contiguous=EditorGUILayout.ToggleLeft("仅相连区域",contiguous);
            if(tool==Tool.Polygon)
            {
                EditorGUILayout.LabelField("多边形顶点",polygon.Count.ToString());
                if(GUILayout.Button("闭合填充"))FillPolygon();
                if(GUILayout.Button("取消多边形")){polygon.Clear();Repaint();}
            }
            GUILayout.Space(8);
            GUILayout.Label("障碍后处理",EditorStyles.boldLabel);
            morphologyRadius=EditorGUILayout.IntSlider("处理半径",morphologyRadius,1,12);
            speckThreshold=EditorGUILayout.IntSlider("红色噪点阈值",speckThreshold,1,500);
            whiteHoleThreshold=EditorGUILayout.IntSlider("白洞最大面积",whiteHoleThreshold,1,20000);
            using(new EditorGUI.DisabledScope(mask==null))
            {
                if(GUILayout.Button("扩大红色障碍"))Morphology(true);
                if(GUILayout.Button("收缩红色障碍"))Morphology(false);
                if(GUILayout.Button("清理孤立红点"))RemoveSmallComponents();
                if(GUILayout.Button("填补封闭白洞"))FillSmallWhiteHoles();
                if(GUILayout.Button("全部设为白色") && ConfirmOverwrite())
                {for(int i=0;i<mask.Length;i++)mask[i]=White;Commit();}
            }
            if(dirty)EditorGUILayout.HelpBox("存在尚未导出的修改",MessageType.Warning);
            EditorGUILayout.LabelField("状态",EditorStyles.boldLabel);
            EditorGUILayout.HelpBox(status,MessageType.None);
            EditorGUILayout.EndScrollView();
            EditorGUIUtility.labelWidth = previousLabelWidth;
            GUILayout.EndArea();
        }

        private void DrawCanvas(Rect rect)
        {
            lastCanvas = rect;
            EditorGUI.DrawRect(rect, new Color(0.13f, 0.15f, 0.18f));
            GUI.BeginGroup(rect);
            Rect local = new Rect(0, 0, rect.width, rect.height);
            if (source == null)
            {
                GUI.Label(local, "从右侧选择一张 Texture2D 地图", EditorStyles.centeredGreyMiniLabel);
                GUI.EndGroup();
                return;
            }
            Rect img = new Rect(pan.x, pan.y, W * zoom, H * zoom);
            GUI.DrawTexture(img, source, ScaleMode.StretchToFill);
            if (showOverlay && !showFinalGrid && maskTexture != null)
            {
                Color old = GUI.color;
                GUI.color = new Color(1, 1, 1, opacity);
                GUI.DrawTexture(img, maskTexture, ScaleMode.StretchToFill);
                GUI.color = old;
            }
            if (showSelection && selectionTexture != null)
            {
                Color old = GUI.color;
                GUI.color = new Color(1, 1, 1, 0.65f);
                GUI.DrawTexture(img, selectionTexture, ScaleMode.StretchToFill);
                GUI.color = old;
            }
            if (showFinalGrid && mask != null && topology != NRGridTopology2D.Hex6)
            {
                EnsureFinalGridTexture();
                if (finalGridTexture != null)
                {
                    Color previous = GUI.color;
                    GUI.color = new Color(1f, 1f, 1f, opacity);
                    GUI.DrawTexture(img, finalGridTexture, ScaleMode.StretchToFill);
                    GUI.color = previous;
                }
            }
            if (topology == NRGridTopology2D.Hex6) DrawHexGrid(img);
            else DrawGrid(img);
            DrawTestCorridor();
            DrawTestPath();
            if (shapeDragging && (tool == Tool.Rectangle || tool == Tool.Ellipse)) DrawShapePreview();
            if (polygon.Count > 0)
            {
                Handles.BeginGUI();
                Handles.color = Color.yellow;
                for (int i = 0; i < polygon.Count; i++)
                {
                    Vector2 a = PixelToLocal(polygon[i]);
                    Handles.DrawSolidDisc(a, Vector3.forward, 3.5f);
                    if (i > 0) Handles.DrawLine(PixelToLocal(polygon[i - 1]), a);
                }
                Handles.EndGUI();
            }
            HandleInput(local, img);
            GUI.EndGroup();
        }

        private Vector2 PixelToLocal(Vector2 p) => new Vector2(pan.x + p.x * zoom, pan.y + (H - p.y) * zoom);
        private Vector2 LocalToPixel(Vector2 p) => new Vector2((p.x - pan.x) / zoom, H - (p.y - pan.y) / zoom);
        private bool PixelInside(Vector2 p) => p.x >= 0 && p.y >= 0 && p.x < W && p.y < H;

        private void HandleInput(Rect canvas, Rect img)
        {
            Event e = Event.current;
            Vector2 m = e.mousePosition;
            if (e.type == EventType.KeyDown && e.control)
            {
                if (e.keyCode == KeyCode.Z)
                {
                    if (e.shift) RedoMask();
                    else UndoMask();
                    e.Use(); return;
                }
                if (e.keyCode == KeyCode.Y) { RedoMask(); e.Use(); return; }
            }
            if (e.type == EventType.MouseUp)
            {
                if (e.button == 0 && shapeDragging)
                {
                    shapeEnd = SnapPixel(LocalToPixel(m));
                    shapeDragging = false;
                    FillShape(shapeStart, shapeEnd, tool == Tool.Ellipse);
                    e.Use(); return;
                }
                if (e.button == 0 && dragging)
                {
                    dragging = false;
                    if (strokeChanged) Commit();
                    strokeChanged = false;
                    e.Use(); return;
                }
                if (panning && (e.button == 2 || e.button == 0)) { panning = false; e.Use(); return; }
            }
            if (!canvas.Contains(m)) return;
            if (e.type == EventType.ScrollWheel)
            {
                float before = zoom;
                zoom = Mathf.Clamp(zoom * Mathf.Pow(1.12f, -e.delta.y), 0.025f, 16f);
                pan = m - (m - pan) * (zoom / before);
                e.Use(); Repaint(); return;
            }
            bool panGesture = e.button == 2 || (tool == Tool.Pan && e.button == 0);
            if (e.type == EventType.MouseDown && panGesture)
            {
                panning = true; lastMouse = m; e.Use(); return;
            }
            if (e.type == EventType.MouseDrag && panning)
            {
                pan += m - lastMouse; lastMouse = m; e.Use(); Repaint(); return;
            }
            if (mask == null || e.button != 0) return;
            Vector2 pixel = LocalToPixel(m);
            if (e.type == EventType.MouseDown && !PixelInside(pixel)) return;
            if (e.type == EventType.MouseDown)
            {
                int x = Mathf.Clamp(Mathf.FloorToInt(pixel.x), 0, W - 1);
                int y = Mathf.Clamp(Mathf.FloorToInt(pixel.y), 0, H - 1);
                if (tool == Tool.Brush || tool == Tool.Eraser)
                {
                    dragging = true;
                    lastBrushPixel = pixel;
                    DrawBrushSegment(pixel, pixel);
                }
                else if (tool == Tool.PathTest)
                {
                    HandleTestClick(pixel);
                }
                else if (tool == Tool.Wand)
                {
                    SelectByColor(x, y);
                    FillSelection();
                }
                else if (tool == Tool.Eyedropper)
                {
                    paint = PaintValue.Blocked;
                    SelectByColor(x, y);
                    FillSelection();
                }
                else if (tool == Tool.Rectangle || tool == Tool.Ellipse)
                {
                    shapeDragging = true;
                    shapeStart = SnapPixel(pixel);
                    shapeEnd = shapeStart;
                }
                else if (tool == Tool.Polygon)
                {
                    polygon.Add(new Vector2Int(x, y));
                    if (e.clickCount >= 2 && polygon.Count >= 3) FillPolygon();
                }
                e.Use(); Repaint(); return;
            }
            if (e.type == EventType.MouseDrag && shapeDragging)
            {
                shapeEnd = SnapPixel(pixel);
                e.Use(); Repaint(); return;
            }
            if (e.type == EventType.MouseDrag && dragging && (tool == Tool.Brush || tool == Tool.Eraser))
            {
                DrawBrushSegment(lastBrushPixel, pixel);
                lastBrushPixel = pixel;
                e.Use(); Repaint();
            }
        }

        private void DrawBrushSegment(Vector2 a, Vector2 b)
        {
            float length = Vector2.Distance(a, b);
            int steps = Mathf.Max(1, Mathf.CeilToInt(length / Mathf.Max(1f, brushRadius * 0.35f)));
            for (int i = 0; i <= steps; i++)
            {
                Vector2 p = SnapPixel(Vector2.Lerp(a, b, i / (float)steps));
                PaintCircle(Mathf.RoundToInt(p.x), Mathf.RoundToInt(p.y));
            }
            UpdateMaskTexture();
            InvalidateFinalGrid();
            strokeChanged = true;
            dirty = true;
        }

        private void PaintCircle(int cx, int cy)
        {
            int r = Mathf.CeilToInt(brushRadius);
            Color32 c = paint == PaintValue.Blocked ? Red : White;
            for (int y = Mathf.Max(0, cy - r); y <= Mathf.Min(H - 1, cy + r); y++)
                for (int x = Mathf.Max(0, cx - r); x <= Mathf.Min(W - 1, cx + r); x++)
                {
                    float dx = x - cx, dy = y - cy;
                    if (dx * dx + dy * dy <= brushRadius * brushRadius)
                    {
                        int index = y * W + x;
                        if (tool != Tool.Eraser || IsBlocked(mask[index]))
                            mask[index] = tool == Tool.Eraser ? White : c;
                    }
                }
        }

        private void SelectByColor(int sx, int sy)
        {
            EnsureSourcePixels();
            if (sourcePixels == null) return;
            int seed = sy * W + sx;
            Color32 reference = sourcePixels[seed];
            bool[] next = new bool[mask.Length];
            int count = 0;
            float thresholdSq = tolerance * tolerance * 3f * 255f * 255f;
            if (contiguous)
            {
                // Array queue: no recursion / stack overflow on large maps.
                int[] queue = new int[mask.Length];
                bool[] visited = new bool[mask.Length];
                int head = 0, tail = 0;
                visited[seed] = true;
                next[seed] = true;
                queue[tail++] = seed;
                while (head < tail)
                {
                    int index = queue[head++];
                    count++;
                    int x = index % W, y = index / W;
                    if (x > 0) Visit(index - 1);
                    if (x < W - 1) Visit(index + 1);
                    if (y > 0) Visit(index - W);
                    if (y < H - 1) Visit(index + W);
                }
                void Visit(int index)
                {
                    if (visited[index]) return;
                    visited[index] = true;
                    if (ColorDistanceSq(sourcePixels[index], reference) <= thresholdSq)
                    {
                        next[index] = true;
                        queue[tail++] = index;
                    }
                }
            }
            else
            {
                for (int i = 0; i < sourcePixels.Length; i++)
                {
                    if (ColorDistanceSq(sourcePixels[i], reference) <= thresholdSq)
                    { next[i] = true; count++; }
                }
            }
            selection = next;
            selectedCount = count;
            UpdateSelectionTexture();
            status = "匹配 " + count.ToString("N0") + " 像素。";
            Repaint();
        }

        private static float ColorDistanceSq(Color32 a, Color32 b)
        {
            float r = a.r - b.r, g = a.g - b.g, bl = a.b - b.b;
            return r * r + g * g + bl * bl;
        }

        private void FillSelection()
        {
            if (selection == null || selectedCount == 0) return;
            Color32 c = paint == PaintValue.Blocked ? Red : White;
            for (int i = 0; i < selection.Length; i++) if (selection[i]) mask[i] = c;
            int changed = selectedCount;
            Commit();
            ClearSelection();
            status = "魔棒已填充 " + changed.ToString("N0") + " 像素。Ctrl+Z 撤销。";
        }

        private void ClearSelection()
        {
            selection = null;
            selectedCount = 0;
            if (selectionTexture != null) DestroyImmediate(selectionTexture);
            selectionTexture = null;
            Repaint();
        }

        private void FillPolygon()
        {
            if (polygon.Count < 3 || mask == null) return;
            int minY = H - 1, maxY = 0;
            foreach (Vector2Int p in polygon) { minY = Mathf.Min(minY, p.y); maxY = Mathf.Max(maxY, p.y); }
            Color32 c = paint == PaintValue.Blocked ? Red : White;
            List<float> crossings = new List<float>();
            for (int y = Mathf.Max(0, minY); y <= Mathf.Min(H - 1, maxY); y++)
            {
                crossings.Clear();
                float scan = y + 0.5f;
                for (int i = 0; i < polygon.Count; i++)
                {
                    Vector2Int a = polygon[i], b = polygon[(i + 1) % polygon.Count];
                    if ((a.y <= scan && b.y > scan) || (b.y <= scan && a.y > scan))
                        crossings.Add(a.x + (scan - a.y) * (b.x - a.x) / (float)(b.y - a.y));
                }
                crossings.Sort();
                for (int k = 0; k + 1 < crossings.Count; k += 2)
                {
                    int x0 = Mathf.Max(0, Mathf.CeilToInt(crossings[k]));
                    int x1 = Mathf.Min(W - 1, Mathf.FloorToInt(crossings[k + 1]));
                    for (int x = x0; x <= x1; x++) mask[y * W + x] = c;
                }
            }
            polygon.Clear();
            Commit();
        }

        private void Morphology(bool dilate)
        {
            if (mask == null) return;
            bool[] src = new bool[mask.Length];
            for (int i = 0; i < src.Length; i++) src[i] = IsBlocked(mask[i]);
            bool[] dst = new bool[src.Length];
            int r = morphologyRadius;
            // Separable square morphology; O(width*height*radius), no per-pixel GameObjects.
            bool[] tmp = new bool[src.Length];
            for (int y = 0; y < H; y++)
                for (int x = 0; x < W; x++)
                {
                    bool value = !dilate;
                    for (int dx = -r; dx <= r; dx++)
                    {
                        int xx = x + dx;
                        bool blocked = xx >= 0 && xx < W && src[y * W + xx];
                        if (dilate ? blocked : !blocked) { value = dilate; break; }
                    }
                    tmp[y * W + x] = value;
                }
            for (int y = 0; y < H; y++)
                for (int x = 0; x < W; x++)
                {
                    bool value = !dilate;
                    for (int dy = -r; dy <= r; dy++)
                    {
                        int yy = y + dy;
                        bool blocked = yy >= 0 && yy < H && tmp[yy * W + x];
                        if (dilate ? blocked : !blocked) { value = dilate; break; }
                    }
                    dst[y * W + x] = value;
                }
            for (int i = 0; i < dst.Length; i++) mask[i] = dst[i] ? Red : White;
            Commit();
            status = dilate ? "已扩大障碍" : "已收缩障碍";
        }

        private void RemoveSmallComponents()
        {
            if (mask == null) return;
            bool[] visited = new bool[mask.Length];
            int[] queue = new int[mask.Length];
            int removed = 0;
            for (int i = 0; i < mask.Length; i++)
            {
                if (visited[i] || !IsBlocked(mask[i])) continue;
                int head = 0, tail = 0;
                visited[i] = true; queue[tail++] = i;
                while (head < tail)
                {
                    int n = queue[head++];
                    int x = n % W, y = n / W;
                    if (x > 0) Visit(n - 1);
                    if (x < W - 1) Visit(n + 1);
                    if (y > 0) Visit(n - W);
                    if (y < H - 1) Visit(n + W);
                }
                if (tail < speckThreshold)
                {
                    for (int k = 0; k < tail; k++) mask[queue[k]] = White;
                    removed += tail;
                }
                void Visit(int n)
                {
                    if (visited[n] || !IsBlocked(mask[n])) return;
                    visited[n] = true; queue[tail++] = n;
                }
            }
            Commit();
            status = "已清理 " + removed.ToString("N0") + " 个孤立红色像素";
        }

        private static bool IsBlocked(Color32 c) => c.r > 200 && c.g < 100 && c.b < 100;

        private void ChangeSource(Texture2D next)
        {
            ClearTestPath();
            if (next == source) return;
            if (!ConfirmOverwrite()) return;
            DestroyTextures();
            source = next;
            InvalidateFinalGrid();
            UpdateGridDimensions();
            if (source != null) { worldSize = new Vector2(source.width / 100f, source.height / 100f); mapId = source.name; }
            workspacePath = null;
            sourcePixels = null;
            polygon.Clear();
            ClearSelection();
            history.Clear(); historyIndex = -1; savedHistoryIndex = -1;
            if (source != null)
            {
                if ((long)W * H > MaxPixelCount)
                {
                    EditorUtility.DisplayDialog("图片过大", "当前版本最大支持 3200 万像素的地图。", "确定");
                    source = null; return;
                }
                CreateWhiteMask();
                Fit();
            }
            else status = "选择地图开始编辑";
            Repaint();
        }

        private bool ConfirmOverwrite() => !dirty || EditorUtility.DisplayDialog("未导出的修改", "当前遮罩尚未导出，确定放弃吗？", "放弃", "取消");

        private void CreateWhiteMask()
        {
            if (source == null) return;
            if (maskTexture != null) DestroyImmediate(maskTexture);
            InvalidateFinalGrid();
            mask = new Color32[checked(W * H)];
            for (int i = 0; i < mask.Length; i++) mask[i] = White;
            maskTexture = new Texture2D(W, H, TextureFormat.RGBA32, false, false);
            maskTexture.filterMode = FilterMode.Point;
            maskTexture.wrapMode = TextureWrapMode.Clamp;
            UpdateMaskTexture();
            history.Clear(); historyIndex = -1; savedHistoryIndex = -1;
            PushHistory();
            dirty = true;
            status = "已创建 " + W + "×" + H + " 全白导航遮罩";
        }

        private void DestroyTextures()
        {
            if (maskTexture != null) DestroyImmediate(maskTexture);
            if (selectionTexture != null) DestroyImmediate(selectionTexture);
            if (finalGridTexture != null) DestroyImmediate(finalGridTexture);
            if (hexPreviewTexture != null) DestroyImmediate(hexPreviewTexture);
            hexPreviewTexture = null;
            cachedWalkableBits = null;
            walkableBitsDirty = true;
            hexPreviewDirty = true;
            finalGridTexture = null; finalGridDirty = true;
            maskTexture = null; selectionTexture = null;
            mask = null; selection = null; selectedCount = 0;
        }

        private void UpdateMaskTexture()
        {
            if (maskTexture == null || mask == null) return;
            maskTexture.SetPixels32(mask);
            maskTexture.Apply(false, false);
        }

        private void UpdateSelectionTexture()
        {
            if (selectionTexture != null) DestroyImmediate(selectionTexture);
            if (selection == null) return;
            selectionTexture = new Texture2D(W, H, TextureFormat.RGBA32, false, false);
            selectionTexture.filterMode = FilterMode.Point;
            Color32[] pixels = new Color32[selection.Length];
            Color32 highlight = new Color32(0, 235, 255, 130);
            for (int i = 0; i < pixels.Length; i++) pixels[i] = selection[i] ? highlight : new Color32(0, 0, 0, 0);
            selectionTexture.SetPixels32(pixels);
            selectionTexture.Apply(false, false);
        }

        private void Commit()
        {
            InvalidateFinalGrid();
            UpdateMaskTexture();
            PushHistory();
            dirty = true;
            Repaint();
        }

        private void PushHistory()
        {
            if (mask == null) return;
            if (historyIndex < history.Count - 1) history.RemoveRange(historyIndex + 1, history.Count - historyIndex - 1);
            history.Add((Color32[])mask.Clone());
            if (history.Count > HistoryLimit)
            {
                history.RemoveAt(0);
                if (savedHistoryIndex >= 0) savedHistoryIndex--;
            }
            historyIndex = history.Count - 1;
        }

        private void UndoMask()
        {
            if (historyIndex <= 0) return;
            historyIndex--;
            RestoreHistory();
        }

        private void RedoMask()
        {
            if (historyIndex >= history.Count - 1) return;
            historyIndex++;
            RestoreHistory();
        }

        private void RestoreHistory()
        {
            InvalidateFinalGrid();
            mask = (Color32[])history[historyIndex].Clone();
            UpdateMaskTexture();
            dirty = historyIndex != savedHistoryIndex;
            Repaint();
        }

        private void Fit()
        {
            if (source == null) return;
            float dock = tool == Tool.PathTest ? PathDockHeight : 0f;
            float cw = Mathf.Max(100, position.width - LeftWidth - NavigationWidth - EditingWidth);
            float ch = Mathf.Max(100, position.height - HeaderHeight - dock);
            zoom = Mathf.Clamp(Mathf.Min((cw - 30) / W, (ch - 30) / H), 0.025f, 16f);
            pan = new Vector2((cw - W * zoom) * 0.5f, (ch - H * zoom) * 0.5f);
            Repaint();
        }

        private void ExportMask()
        {
            if (maskTexture == null) return;
            string path = EditorUtility.SaveFilePanel("导出原始绘制遮罩（独立 PNG，不更新导航工程）", Application.dataPath, source.name + "_navmask", "png");
            if (string.IsNullOrEmpty(path)) return;
            try
            {
                File.WriteAllBytes(path, maskTexture.EncodeToPNG());
                maskPath = path;
                savedHistoryIndex = historyIndex;
                dirty = false;
                status = "已导出 " + W + "×" + H + "：" + path;
                AssetDatabase.Refresh();
            }
            catch (Exception ex) { EditorUtility.DisplayDialog("导出失败", ex.Message, "确定"); }
        }

        private void ImportMask()
        {
            if (source == null) { EditorUtility.DisplayDialog("请先选择地图", "必须先选择原始地图。", "确定"); return; }
            if (!ConfirmOverwrite()) return;
            string path = EditorUtility.OpenFilePanel("导入红白遮罩", Application.dataPath, "png");
            if (string.IsNullOrEmpty(path)) return;
            Texture2D tmp = new Texture2D(2, 2, TextureFormat.RGBA32, false);
            try
            {
                if (!tmp.LoadImage(File.ReadAllBytes(path))) throw new InvalidDataException("PNG 解码失败");
                if (tmp.width != W || tmp.height != H) throw new InvalidDataException("遮罩尺寸必须与原图完全一致");
                Color32[] pixels = tmp.GetPixels32();
                for (int i = 0; i < pixels.Length; i++)
                {
                    Color32 c = pixels[i];
                    pixels[i] = c.r > c.g + 50 && c.r > c.b + 50 ? Red : White;
                }
                mask = pixels;
                InvalidateFinalGrid();
                ClearSelection(); polygon.Clear();
                history.Clear(); historyIndex = -1;
                Commit();
                savedHistoryIndex = historyIndex; dirty = false;
                maskPath = path;
                status = "已导入：" + path;
            }
            catch (Exception ex) { EditorUtility.DisplayDialog("导入失败", ex.Message, "确定"); }
            finally { DestroyImmediate(tmp); }
        }

        private void EnsureSourcePixels()
        {
            if (sourcePixels != null || source == null) return;
            string path = AssetDatabase.GetAssetPath(source);
            if (string.IsNullOrEmpty(path)) { status = "图片不是项目内资源"; return; }
            Texture2D tmp = new Texture2D(2, 2, TextureFormat.RGBA32, false);
            try
            {
                if (!tmp.LoadImage(File.ReadAllBytes(Path.GetFullPath(path))))
                    throw new InvalidDataException("图片读取失败，请使用 PNG/JPG 等可解码资源");
                if (tmp.width != W || tmp.height != H)
                    throw new InvalidDataException("图片导入尺寸与源文件尺寸不同，请关闭 Max Size 缩放或使用匹配尺寸的源文件");
                sourcePixels = tmp.GetPixels32();
            }
            catch (Exception ex)
            {
                status = ex.Message;
                EditorUtility.DisplayDialog("读取源图片失败", ex.Message, "确定");
            }
            finally { DestroyImmediate(tmp); }
        }

        // =============================
        // Grid preview and shape tools
        // =============================
        private Vector2 SnapPixel(Vector2 pixel)
        {
            if (!snapToolsToGrid || gridWidth <= 0 || gridHeight <= 0) return pixel;
            if (topology == NRGridTopology2D.Hex6)
            {
                Vector2Int cell = NRHexGrid2DGeometry.PixelToCell(pixel, gridWidth, gridHeight, pixelsPerCellX, pixelsPerCellY);
                return cell.x < 0 ? pixel : NRHexGrid2DGeometry.Center(cell.x, cell.y, pixelsPerCellX, pixelsPerCellY);
            }
            float sx = W / (float)gridWidth;
            float sy = H / (float)gridHeight;
            return new Vector2((Mathf.Floor(pixel.x / sx) + 0.5f) * sx,
                               (Mathf.Floor(pixel.y / sy) + 0.5f) * sy);
        }

        // 六边形预览只在数据变化时重建；OnGUI 每帧仅提交一次纹理绘制。
        // 旧版每次 Repaint 都重新采样全图并逐格调用 Handles，导致严重卡顿。
        private void DrawHexGrid(Rect imageRect)
        {
            if ((!showGrid && !showFinalGrid) || mask == null) return;
            if (lastHexShowGrid != showGrid || lastHexShowFinalGrid != showFinalGrid)
            {
                hexPreviewDirty = true;
                lastHexShowGrid = showGrid;
                lastHexShowFinalGrid = showFinalGrid;
            }
            if (Event.current.type != EventType.Repaint) return;
            EnsureHexPreviewTexture();
            if (hexPreviewTexture != null)
                GUI.DrawTexture(imageRect, hexPreviewTexture, ScaleMode.StretchToFill);
        }

        private void EnsureHexPreviewTexture()
        {
            if (!hexPreviewDirty && hexPreviewTexture != null) return;
            hexPreviewDirty = false;
            if (hexPreviewTexture != null) DestroyImmediate(hexPreviewTexture);
            hexPreviewTexture = null;
            if (mask == null || W <= 0 || H <= 0) return;
            byte[] bits = showFinalGrid ? BuildWalkableBits() : null;
            Color32[] pixels = new Color32[checked(W * H)];
            Color32 blockedColor = new Color32(255, 0, 0, (byte)Mathf.RoundToInt(opacity * 255));
            Color32 outlineColor = new Color32(18, 38, 48, 150);
            for (int row = 0; row < gridHeight; row++)
            for (int col = 0; col < gridWidth; col++)
            {
                Vector2 center = NRHexGrid2DGeometry.Center(col, row, pixelsPerCellX, pixelsPerCellY);
                int id = row * gridWidth + col;
                bool blocked = bits != null && (bits[id >> 3] & (1 << (id & 7))) == 0;
                if (blocked)
                {
                    int x0 = Mathf.Max(0, Mathf.FloorToInt(center.x - pixelsPerCellX * 0.5f));
                    int x1 = Mathf.Min(W - 1, Mathf.CeilToInt(center.x + pixelsPerCellX * 0.5f));
                    int y0 = Mathf.Max(0, Mathf.FloorToInt(center.y - pixelsPerCellY * 0.5f));
                    int y1 = Mathf.Min(H - 1, Mathf.CeilToInt(center.y + pixelsPerCellY * 0.5f));
                    for (int y = y0; y <= y1; y++)
                    for (int x = x0; x <= x1; x++)
                        if (NRHexGrid2DGeometry.Contains(new Vector2(x + 0.5f, y + 0.5f), center,
                            pixelsPerCellX, pixelsPerCellY)) pixels[y * W + x] = blockedColor;
                }
                if (showGrid)
                {
                    Vector2[] corners = NRHexGrid2DGeometry.Corners(center, pixelsPerCellX, pixelsPerCellY);
                    for (int i = 0; i < 6; i++)
                        DrawHexLine(pixels, corners[i], corners[(i + 1) % 6], outlineColor);
                }
            }
            hexPreviewTexture = new Texture2D(W, H, TextureFormat.RGBA32, false);
            hexPreviewTexture.filterMode = FilterMode.Point;
            hexPreviewTexture.wrapMode = TextureWrapMode.Clamp;
            hexPreviewTexture.SetPixels32(pixels);
            hexPreviewTexture.Apply(false, false);
        }

        private void DrawHexLine(Color32[] pixels, Vector2 a, Vector2 b, Color32 color)
        {
            int steps = Mathf.Max(1, Mathf.CeilToInt(Vector2.Distance(a, b) * 1.5f));
            for (int i = 0; i <= steps; i++)
            {
                Vector2 p = Vector2.Lerp(a, b, i / (float)steps);
                int x = Mathf.RoundToInt(p.x), y = Mathf.RoundToInt(p.y);
                if (x >= 0 && x < W && y >= 0 && y < H) pixels[y * W + x] = color;
            }
        }

        private void DrawGrid(Rect imageRect)
        {
            if (!showGrid || gridWidth <= 0 || gridHeight <= 0) return;
            float dx = imageRect.width / gridWidth;
            float dy = imageRect.height / gridHeight;
            // Never draw millions of lines: at low zoom show a coarser subdivision.
            int stepX = Mathf.Max(1, Mathf.CeilToInt(4f / Mathf.Max(dx, 0.00001f)));
            int stepY = Mathf.Max(1, Mathf.CeilToInt(4f / Mathf.Max(dy, 0.00001f)));
            stepX = Mathf.Max(stepX, Mathf.CeilToInt(gridWidth / (float)MaxGridLines));
            stepY = Mathf.Max(stepY, Mathf.CeilToInt(gridHeight / (float)MaxGridLines));
            Handles.BeginGUI();
            Handles.color = new Color(0.08f, 0.16f, 0.22f, 0.38f);
            for (int x = 0; x <= gridWidth; x += stepX)
            {
                float px = imageRect.xMin + x * dx;
                if (px >= 0 && px <= lastCanvas.width)
                    Handles.DrawLine(new Vector3(px, Mathf.Max(0, imageRect.yMin)),
                        new Vector3(px, Mathf.Min(lastCanvas.height, imageRect.yMax)));
            }
            for (int y = 0; y <= gridHeight; y += stepY)
            {
                float py = imageRect.yMin + y * dy;
                if (py >= 0 && py <= lastCanvas.height)
                    Handles.DrawLine(new Vector3(Mathf.Max(0, imageRect.xMin), py),
                        new Vector3(Mathf.Min(lastCanvas.width, imageRect.xMax), py));
            }
            Handles.EndGUI();
        }

        private void DrawShapePreview()
        {
            Vector2 a = PixelToLocal(shapeStart);
            Vector2 b = PixelToLocal(shapeEnd);
            Rect r = Rect.MinMaxRect(Mathf.Min(a.x, b.x), Mathf.Min(a.y, b.y),
                Mathf.Max(a.x, b.x), Mathf.Max(a.y, b.y));
            Handles.BeginGUI();
            Handles.color = paint == PaintValue.Blocked ? Color.red : Color.white;
            if (tool == Tool.Rectangle)
                Handles.DrawSolidRectangleWithOutline(r, paint == PaintValue.Blocked ? new Color(1, 0, 0, 0.2f) : new Color(1, 1, 1, 0.2f), Handles.color);
            else
            {
                Vector3 center = r.center;
                Vector3[] vertices = new Vector3[65];
                for (int i = 0; i < vertices.Length; i++)
                {
                    float t = i * Mathf.PI * 2f / 64f;
                    vertices[i] = center + new Vector3(Mathf.Cos(t) * r.width * 0.5f,
                        Mathf.Sin(t) * r.height * 0.5f);
                }
                Handles.DrawAAPolyLine(2f, vertices);
            }
            Handles.EndGUI();
        }

        private void FillShape(Vector2 start, Vector2 end, bool ellipse)
        {
            if (mask == null) return;
            int x0 = Mathf.Clamp(Mathf.FloorToInt(Mathf.Min(start.x, end.x)), 0, W - 1);
            int x1 = Mathf.Clamp(Mathf.CeilToInt(Mathf.Max(start.x, end.x)), 0, W - 1);
            int y0 = Mathf.Clamp(Mathf.FloorToInt(Mathf.Min(start.y, end.y)), 0, H - 1);
            int y1 = Mathf.Clamp(Mathf.CeilToInt(Mathf.Max(start.y, end.y)), 0, H - 1);
            if (x1 < x0 || y1 < y0) return;
            float cx = (start.x + end.x) * 0.5f;
            float cy = (start.y + end.y) * 0.5f;
            float rx = Mathf.Max(0.5f, Mathf.Abs(start.x - end.x) * 0.5f);
            float ry = Mathf.Max(0.5f, Mathf.Abs(start.y - end.y) * 0.5f);
            Color32 c = paint == PaintValue.Blocked ? Red : White;
            for (int y = y0; y <= y1; y++)
                for (int x = x0; x <= x1; x++)
                {
                    if (ellipse)
                    {
                        float nx = (x - cx) / rx, ny = (y - cy) / ry;
                        if (nx * nx + ny * ny > 1f) continue;
                    }
                    mask[y * W + x] = c;
                }
            Commit();
            status = ellipse ? "已填充圆形/椭圆区域（Ctrl+Z 可撤销）" : "已填充矩形区域（Ctrl+Z 可撤销）";
        }
        // =============================
        // Project JSON / Mask PNG / Runtime grid
        // =============================
        private bool ValidateNavigationSettings()
        {
            if (source == null || mask == null || gridWidth <= 0 || gridHeight <= 0 ||
                string.IsNullOrWhiteSpace(mapId) || worldSize.x <= 0f || worldSize.y <= 0f ||
                float.IsNaN(worldSize.x) || float.IsNaN(worldSize.y) ||
                float.IsInfinity(worldSize.x) || float.IsInfinity(worldSize.y) ||
                float.IsNaN(worldOrigin.x) || float.IsNaN(worldOrigin.y) ||
                float.IsInfinity(worldOrigin.x) || float.IsInfinity(worldOrigin.y) ||
                (long)gridWidth * gridHeight > 20000000L)
            {
                EditorUtility.DisplayDialog("导航配置无效", "检查地图 ID、世界原点、世界尺寸和网格大小（最多 2000 万格）。", "确定");
                return false;
            }
            return true;
        }

        /// <summary>
        /// V5.3 单遮罩工程：JSON 配置 + 一张可再次编辑的最终红白 PNG + NAVBIN。
        /// 编辑器最终格子预览、导出 PNG 和 NAVBIN 使用同一份 BuildWalkableBits()。
        /// 导出前先在临时目录验证，成功后才覆盖正式文件；失败回滚。
        /// </summary>
        private void ExportNavigationPackage()
        {
            if (!ValidateNavigationSettings()) return;
            string directory = EditorUtility.OpenFolderPanel("选择导航数据导出目录", Application.dataPath, "");
            if (string.IsNullOrEmpty(directory)) return;
            string stem = mapId.Trim();
            if (stem == "." || stem == ".." || stem.IndexOfAny(Path.GetInvalidFileNameChars()) >= 0 ||
                stem.Contains("/") || stem.Contains("\\") || stem.EndsWith("."))
            {
                EditorUtility.DisplayDialog("地图 ID 无效", "地图 ID 不能包含非法文件名字符。", "确定");
                return;
            }
            string sourcePath = AssetDatabase.GetAssetPath(source);
            if (string.IsNullOrEmpty(sourcePath))
            {
                EditorUtility.DisplayDialog("源图无效", "源图必须是 Unity Project 内的资源。", "确定");
                return;
            }
            string jsonPath = Path.Combine(directory, stem + ".nrnav.json");
            string maskPngPath = Path.Combine(directory, stem + ".navmask.png");
            string binPath = Path.Combine(directory, stem + ".navbin");
            string bytesPath = Path.Combine(directory, stem + ".bytes");
            string[] paths = { jsonPath, maskPngPath, binPath, bytesPath };
            if (Array.Exists(paths, File.Exists) &&
                !EditorUtility.DisplayDialog("确认覆盖", "将更新同一份红白 PNG、JSON、NAVBIN 和 BYTES。\n" +
                    "注意：当前精细遮罩会按导航格子整格化保存；请先备份旧工程。", "覆盖", "取消")) return;

            string transactionDir = Path.Combine(directory, ".nrnav-export-" + Guid.NewGuid().ToString("N"));
            string[] tempPaths = new string[paths.Length];
            string[] backupPaths = new string[paths.Length];
            bool[] originallyExisted = new bool[paths.Length];
            int commitCount = 0;
            bool preserveBackups = false;
            try
            {
                Directory.CreateDirectory(transactionDir);
                for (int i = 0; i < paths.Length; i++)
                {
                    tempPaths[i] = Path.Combine(transactionDir, i + ".tmp");
                    backupPaths[i] = Path.Combine(transactionDir, i + ".backup");
                }

                byte[] expectedBits = BuildWalkableBits();
                byte[] finalMaskPng = EncodeFinalGridPng(expectedBits);
                NRNavigationMapProject project = new NRNavigationMapProject
                {
                    version = 3, mapId = mapId, sourceAssetPath = sourcePath,
                    maskFileName = Path.GetFileName(maskPngPath),
                    finalGridFileName = "",
                    imageWidth = W, imageHeight = H,
                    gridWidth = gridWidth, gridHeight = gridHeight,
                    pixelsPerCellX = pixelsPerCellX, pixelsPerCellY = pixelsPerCellY,
                    originX = worldOrigin.x, originY = worldOrigin.y,
                    worldWidth = worldSize.x, worldHeight = worldSize.y,
                    conservativeSampling = conservativeSampling,
                    blockedCoverageThreshold = blockedCoverageThreshold,
                    allowDiagonal = allowDiagonal,
                    cornerRule = (int)cornerRule,
                    diagonalCostMode = (int)diagonalCostMode,
                    topology = (int)topology, radiusCells = agentRadiusCells,
                    edgePreference = edgePreference, optimizePath = optimizePath
                };
                File.WriteAllText(tempPaths[0], JsonUtility.ToJson(project, true));
                File.WriteAllBytes(tempPaths[1], finalMaskPng);
                WriteNavigationGrid(tempPaths[2]);
                // BYTES 与 NAVBIN 必须完全一致，供 Unity TextAsset 直接加载。
                File.Copy(tempPaths[2], tempPaths[3], true);
                byte[] navbinBytes = File.ReadAllBytes(tempPaths[2]);
                byte[] unityBytes = File.ReadAllBytes(tempPaths[3]);
                if (navbinBytes.Length != unityBytes.Length)
                    throw new InvalidDataException("NAVBIN 和 BYTES 文件长度不一致。");
                for (int byteIndex = 0; byteIndex < navbinBytes.Length; byteIndex++)
                    if (navbinBytes[byteIndex] != unityBytes[byteIndex])
                        throw new InvalidDataException("NAVBIN 和 BYTES 内容不一致，偏移：" + byteIndex);

                NRNavigationMapProject checkProject = JsonUtility.FromJson<NRNavigationMapProject>(File.ReadAllText(tempPaths[0]));
                if (checkProject == null || checkProject.version != 3 || checkProject.mapId != mapId ||
                    checkProject.maskFileName != Path.GetFileName(maskPngPath) ||
                    checkProject.gridWidth != gridWidth || checkProject.gridHeight != gridHeight ||
                    checkProject.topology != (int)topology)
                    throw new InvalidDataException("工程 JSON 校验失败。");

                Color32[] finalMaskPixels;
                Texture2D decoded = new Texture2D(2, 2, TextureFormat.RGBA32, false);
                try
                {
                    if (!decoded.LoadImage(File.ReadAllBytes(tempPaths[1])) || decoded.width != W || decoded.height != H)
                        throw new InvalidDataException("导航红白 PNG 解码或尺寸校验失败。");
                    finalMaskPixels = decoded.GetPixels32();
                }
                finally { DestroyImmediate(decoded); }

                NRGrid2DSpace verifySpace;
                string verifyMapId;
                NRMovementRules2D verifyRules;
                NRWalkabilityData2D verifyGrid = NRNavigationBinary2D.Read(
                    File.ReadAllBytes(tempPaths[2]), out verifySpace, out verifyMapId, out verifyRules);
                if (verifyGrid.Width != gridWidth || verifyGrid.Height != gridHeight || verifyMapId != mapId ||
                    verifyRules.Topology != topology || verifyRules.CornerRule != cornerRule ||
                    verifyRules.DiagonalCostMode != diagonalCostMode ||
                    verifyRules.AllowDiagonal != (topology == NRGridTopology2D.Square8))
                    throw new InvalidDataException("NAVBIN 配置校验失败。");
                int mismatch = 0;
                for (int y = 0; y < gridHeight; y++)
                for (int x = 0; x < gridWidth; x++)
                {
                    int id = y * gridWidth + x;
                    bool expected = (expectedBits[id >> 3] & (1 << (id & 7))) != 0;
                    if (verifyGrid.IsWalkable(x, y) != expected) mismatch++;
                }
                if (mismatch != 0) throw new InvalidDataException("NAVBIN 通行格差异：" + mismatch);

                // 确保唯一 PNG 重新烘焙后的通行格仍与 NAVBIN 一致。
                // 六边形边缘存在像素覆盖缝隙，因此不能在这里假设所有几何都无损往返。
                Color32[] originalMask = mask;
                try
                {
                    mask = finalMaskPixels;
                    byte[] roundtrip = BuildWalkableBitsUncached();
                    if (roundtrip.Length != expectedBits.Length)
                        throw new InvalidDataException("PNG 回读网格长度不一致。");
                    for (int i = 0; i < gridWidth * gridHeight; i++)
                    {
                        bool before = (expectedBits[i >> 3] & (1 << (i & 7))) != 0;
                        bool after = (roundtrip[i >> 3] & (1 << (i & 7))) != 0;
                        if (before != after)
                            throw new InvalidDataException("PNG 重新采样后第 " + i + " 格发生变化；请调整网格或采样规则后重试。");
                    }
                }
                finally { mask = originalMask; }

                for (int i = 0; i < paths.Length; i++)
                {
                    originallyExisted[i] = File.Exists(paths[i]);
                    if (originallyExisted[i]) File.Copy(paths[i], backupPaths[i]);
                }
                for (int i = 0; i < paths.Length; i++)
                {
                    File.Copy(tempPaths[i], paths[i], true);
                    commitCount++;
                }

                // 导出成功后，当前编辑会话也同步为刚刚保存的整格遮罩。
                mask = finalMaskPixels;
                InvalidateFinalGrid();
                UpdateMaskTexture();
                PushHistory();
                savedHistoryIndex = historyIndex;
                workspacePath = jsonPath;
                maskPath = maskPngPath;
                dirty = false;
                AssetDatabase.Refresh();
                status = "导出成功：一张可编辑红白 PNG + JSON + NAVBIN + BYTES，逐格回读及二进制一致性校验通过 → " + directory;
                UnityEngine.Debug.Log(status);
                Repaint();
            }
            catch (Exception ex)
            {
                bool rollbackOk = true;
                for (int i = commitCount - 1; i >= 0; i--)
                {
                    try
                    {
                        if (originallyExisted[i]) File.Copy(backupPaths[i], paths[i], true);
                        else if (File.Exists(paths[i])) File.Delete(paths[i]);
                    }
                    catch { rollbackOk = false; }
                }
                EditorUtility.DisplayDialog("导出失败", ex.Message +
                    (rollbackOk ? "\n已尝试恢复原文件。" : "\n回滚失败，请从备份目录恢复：" + transactionDir), "确定");
                if (!rollbackOk) preserveBackups = true;
            }
            finally
            {
                if (!preserveBackups && Directory.Exists(transactionDir))
                    try { Directory.Delete(transactionDir, true); } catch { }
            }
        }

        /// <summary>
        /// 将最终逻辑通行位图展开成与美术原图同分辨率的纯红白 PNG。
        /// 此图就是 V5.3 唯一可再次编辑的红白遮罩。
        /// </summary>
        private byte[] EncodeFinalGridPng(byte[] bits)
        {
            Color32[] pixels = new Color32[checked(W * H)];
            for (int i = 0; i < pixels.Length; i++) pixels[i] = White;
            if (topology == NRGridTopology2D.Hex6)
            {
                // 使用和 Hex 采样完全相同的六边形几何来填色。
                for (int row = 0; row < gridHeight; row++)
                for (int col = 0; col < gridWidth; col++)
                {
                    int id = row * gridWidth + col;
                    if ((bits[id >> 3] & (1 << (id & 7))) != 0) continue;
                    Vector2 center = NRHexGrid2DGeometry.Center(col, row, pixelsPerCellX, pixelsPerCellY);
                    int minX = Mathf.Max(0, Mathf.FloorToInt(center.x - pixelsPerCellX * 0.5f));
                    int maxX = Mathf.Min(W - 1, Mathf.CeilToInt(center.x + pixelsPerCellX * 0.5f));
                    int minY = Mathf.Max(0, Mathf.FloorToInt(center.y - pixelsPerCellY * 0.5f));
                    int maxY = Mathf.Min(H - 1, Mathf.CeilToInt(center.y + pixelsPerCellY * 0.5f));
                    for (int y = minY; y <= maxY; y++)
                    for (int x = minX; x <= maxX; x++)
                        if (NRHexGrid2DGeometry.Contains(new Vector2(x + 0.5f, y + 0.5f),
                            center, pixelsPerCellX, pixelsPerCellY)) pixels[y * W + x] = Red;
                }
            }
            else
            {
                for (int y = 0; y < gridHeight; y++)
                for (int x = 0; x < gridWidth; x++)
                {
                    int id = y * gridWidth + x;
                    if ((bits[id >> 3] & (1 << (id & 7))) != 0) continue;
                    int x0 = x * pixelsPerCellX;
                    int y0 = y * pixelsPerCellY;
                    for (int py = y0; py < Mathf.Min(H, y0 + pixelsPerCellY); py++)
                    for (int px = x0; px < Mathf.Min(W, x0 + pixelsPerCellX); px++)
                        pixels[py * W + px] = Red;
                }
            }
            Texture2D texture = new Texture2D(W, H, TextureFormat.RGBA32, false);
            try
            {
                texture.SetPixels32(pixels);
                texture.Apply(false, false);
                return texture.EncodeToPNG();
            }
            finally { DestroyImmediate(texture); }
        }

        private void LoadWorkspace()
        {
            if (!ConfirmOverwrite()) return;
            string path = EditorUtility.OpenFilePanel("打开导航工程", Application.dataPath, "json");
            if (string.IsNullOrEmpty(path)) return;
            try
            {
                NRNavigationMapProject p = JsonUtility.FromJson<NRNavigationMapProject>(File.ReadAllText(path));
                if (p == null || (p.version != 1 && p.version != 2 && p.version != 3) || string.IsNullOrEmpty(p.sourceAssetPath) ||
                    string.IsNullOrEmpty(p.maskFileName) || p.gridWidth <= 0 || p.gridHeight <= 0 ||
                    p.worldWidth <= 0 || p.worldHeight <= 0)
                    throw new InvalidDataException("导航工程格式或版本无效。");
                Texture2D image = AssetDatabase.LoadAssetAtPath<Texture2D>(p.sourceAssetPath);
                if (image == null) throw new FileNotFoundException("找不到源图：" + p.sourceAssetPath);
                string pngPath = Path.Combine(Path.GetDirectoryName(path), Path.GetFileName(p.maskFileName));
                // 兼容 V5.2 的旧四文件导出：如果原始 navmask 被删除，尝试用已存在的
                // navgrid 恢复编辑工程（只保留整格结果，无法还原原来的精细笔画）。
                bool recoveredFromFinalGrid = false;
                if (!File.Exists(pngPath))
                {
                    string fallbackName = !string.IsNullOrEmpty(p.finalGridFileName)
                        ? Path.GetFileName(p.finalGridFileName)
                        : Path.GetFileNameWithoutExtension(p.maskFileName).Replace(".navmask", "") + ".navgrid.png";
                    string fallbackPath = Path.Combine(Path.GetDirectoryName(path), fallbackName);
                    if (!File.Exists(fallbackPath))
                        throw new FileNotFoundException("导航红白图不存在：" + pngPath +
                            "\n旧版 navgrid 备选文件也不存在，请从备份恢复。");
                    if (!EditorUtility.DisplayDialog("恢复旧版工程", "找不到旧的 navmask.png，但找到了 navgrid.png。\n" +
                        "可以用最终整格图恢复导航编辑（原来的精细多边形笔画不可恢复）。是否继续？", "使用整格图恢复", "取消"))
                        return;
                    pngPath = fallbackPath;
                    recoveredFromFinalGrid = true;
                }
                Texture2D tmp = new Texture2D(2, 2, TextureFormat.RGBA32, false);
                Color32[] pixels;
                try
                {
                    if (!tmp.LoadImage(File.ReadAllBytes(pngPath))) throw new InvalidDataException("遮罩 PNG 解码失败。");
                    if (tmp.width != image.width || tmp.height != image.height ||
                        p.imageWidth != image.width || p.imageHeight != image.height)
                        throw new InvalidDataException("图片尺寸与工程记录不匹配。请检查是否重新导入/缩放了图片。");
                    pixels = tmp.GetPixels32();
                }
                finally { DestroyImmediate(tmp); }
                // 先确认旧工程是否允许被替换；防止用户取消后仍覆盖状态。
                ChangeSource(image);
                if (source != image)
                    throw new OperationCanceledException("用户取消切换地图，工程未加载。");
                mapId = p.mapId;
                // V4.2 legacy projects have no pixelsPerCell fields.
                // Recover grid resolution from saved dimensions if needed.
                pixelsPerCellX = p.pixelsPerCellX > 0 ? p.pixelsPerCellX : Mathf.Max(1, Mathf.CeilToInt(image.width / (float)p.gridWidth));
                pixelsPerCellY = p.pixelsPerCellY > 0 ? p.pixelsPerCellY : Mathf.Max(1, Mathf.CeilToInt(image.height / (float)p.gridHeight));
                topology=Enum.IsDefined(typeof(NRGridTopology2D),p.topology)?(NRGridTopology2D)p.topology:(p.allowDiagonal?NRGridTopology2D.Square8:NRGridTopology2D.Square4);
                UpdateGridDimensions();
                if (gridWidth != p.gridWidth || gridHeight != p.gridHeight)
                    status = "旧工程网格已按每格像素重新计算，请检查设置后保存。";
                worldOrigin = new Vector2(p.originX, p.originY);
                worldSize = new Vector2(p.worldWidth, p.worldHeight);
                conservativeSampling = p.conservativeSampling;
                blockedCoverageThreshold = p.blockedCoverageThreshold <= 0 ? 1 : Mathf.Clamp(p.blockedCoverageThreshold, 1, 100);
                allowDiagonal = p.allowDiagonal;
                cornerRule = Enum.IsDefined(typeof(NRCornerRule2D), p.cornerRule) ? (NRCornerRule2D)p.cornerRule : NRCornerRule2D.Strict;
                diagonalCostMode = Enum.IsDefined(typeof(NRDiagonalCostMode2D), p.diagonalCostMode) ? (NRDiagonalCostMode2D)p.diagonalCostMode : NRDiagonalCostMode2D.Euclidean;
                topology=Enum.IsDefined(typeof(NRGridTopology2D),p.topology)?(NRGridTopology2D)p.topology:(allowDiagonal?NRGridTopology2D.Square8:NRGridTopology2D.Square4);
                agentRadiusCells=Mathf.Clamp(p.radiusCells,0,5);
                edgePreference=Mathf.Clamp(p.edgePreference,0f,4f);
                optimizePath=p.version>=2 ? p.optimizePath : true;
                mask = pixels;
                InvalidateFinalGrid();
                UpdateMaskTexture();
                history.Clear(); historyIndex = -1; savedHistoryIndex = -1;
                PushHistory(); savedHistoryIndex = historyIndex; dirty = false;
                workspacePath = path; maskPath = pngPath;
                status = (recoveredFromFinalGrid ? "已从旧 navgrid 恢复整格遮罩：" : "已恢复地图、遮罩和导航空间配置：") + p.mapId;
                Repaint();
            }
            catch (Exception ex) { EditorUtility.DisplayDialog("打开工程失败", ex.Message, "确定"); }
        }

        private void ClearTestPath()
        {
            testStart = null;
            testGoal = null;
            testPath = null; optimizedTestPath = null; testCorridor = null;
            pathStatus = "点击地图选择起点，再点击选择终点。";
            Repaint();
        }

        private void InvalidateTestPath()
        {
            testPath = null;
            optimizedTestPath = null;
            testCorridor = null;
            if (testStart.HasValue && testGoal.HasValue)
                pathStatus = "遮罩或采样参数已变化，请点击重新计算路径。";
            Repaint();
        }

        private void HandleTestClick(Vector2 pixel)
        {
            int gx = Mathf.Clamp(Mathf.FloorToInt(pixel.x * gridWidth / W), 0, gridWidth - 1);
            int gy = Mathf.Clamp(Mathf.FloorToInt(pixel.y * gridHeight / H), 0, gridHeight - 1);
            Vector2Int cell = topology == NRGridTopology2D.Hex6
                ? NRHexGrid2DGeometry.PixelToCell(pixel, gridWidth, gridHeight, pixelsPerCellX, pixelsPerCellY)
                : new Vector2Int(gx, gy);
            if (cell.x < 0) { pathStatus = "点击位置不在有效六边形内。"; return; }
            if (!testStart.HasValue || testGoal.HasValue)
            {
                testStart = cell;
                testGoal = null;
                testPath = null;
                pathStatus = "起点 " + cell + " 已设置，请选择终点。";
            }
            else
            {
                testGoal = cell;
                CalculateTestPath();
            }
            Repaint();
        }

        private void CalculateTestPath()
        {
            testPath = null; optimizedTestPath = null; testCorridor = null;
            if (!testStart.HasValue || !testGoal.HasValue || mask == null)
            {
                pathStatus = "请先设置起点和终点。";
                return;
            }
            long total = (long)gridWidth * gridHeight;
            if (total > MaxTestNodes)
            {
                pathStatus = "当前网格 " + total.ToString("N0") + " 节点。为防止线性 OpenSet A* 卡住编辑器，路径测试限制为 "
                    + MaxTestNodes.ToString("N0") + " 节点；请增大每格像素。";
                return;
            }
            try
            {
                string prepareError;
                SearchContext ctx;
                if (!TryBuildSearchContext(out ctx, out prepareError))
                {
                    pathStatus = prepareError;
                    singleSearchReport = prepareError;
                    return;
                }
                testCorridor = ctx.Corridor;
                Vector2Int a = testStart.Value, b = testGoal.Value;
                if (!ctx.Data.IsWalkable(a.x, a.y) || !ctx.Data.IsWalkable(b.x, b.y))
                {
                    pathStatus = "起点或终点落在不可通行格子，请重新选择。";
                    singleSearchReport = pathStatus;
                    return;
                }
                int startId = a.y * gridWidth + a.x;
                int goalId = b.y * gridWidth + b.x;
                // 开关打开走 JPS，关闭走 A*。只对方格四方向、八方向，且斜向代价为 Euclidean。
                // 编辑器仍用 A* 核对代价；不一致时这条路径显示 A*。
                // 预热一次，不计入耗时。校验在计时之外。
                double aStarMs;
                IReadOnlyList<int> referencePath = TimeSearch(() => NRAStar.FindPath(ctx.Graph, startId, goalId), out aStarMs);
                IReadOnlyList<int> result = referencePath;
                bool jpsAccepted = false;
                string jpsDiagnostic = "";
                double jpsMs = 0;
                IReadOnlyList<int> jps = null;
                bool jpsRan = useJpsExperimental && IsJpsBenchmarkSupported();
                if (jpsRan)
                {
                    jps = TimeSearch(() => NRJumpPointSearch2D.FindPath(ctx.Data, startId, goalId, ctx.Corridor,
                        topology == NRGridTopology2D.Square8, ctx.Graph), out jpsMs);
                    if (jps == null || jps.Count == 0)
                        jpsDiagnostic = "JPS 未找到路径";
                    else if (referencePath == null || referencePath.Count == 0)
                        jpsDiagnostic = "A* 基准无路径";
                    else
                    {
                        string reason;
                        if (ValidateJpsAgainstGraph(jps, ctx.Graph, referencePath, out reason))
                        {
                            result = jps;
                            jpsAccepted = true;
                        }
                        else jpsDiagnostic = reason;
                    }
                }
                if (useJpsExperimental && !jpsAccepted && string.IsNullOrEmpty(jpsDiagnostic))
                    jpsDiagnostic = "当前拓扑或斜向代价不能用 JPS";
                if (result == null || result.Count == 0)
                {
                    pathStatus = "没有找到路径：起点与终点可能不连通。";
                    singleSearchReport = FormatSingleSearch(ctx.PrepareMs, aStarMs, referencePath, jpsRan, jpsMs, jps, ctx.Graph, JpsIdleNote());
                    return;
                }
                if (result.Count > MaxPathLength)
                {
                    pathStatus = "路径超出可视化长度限制。";
                    singleSearchReport = pathStatus;
                    return;
                }
                testPath = new List<int>(result);
                // 安全距离必须作用于搜索本身，否则原始路径可能经过角色站不下的格子。
                // 优化器会拒绝不安全的直线捷径；严格物理碰撞由移动层再验证。
                string smoothNote = "";
                if(optimizePath && topology!=NRGridTopology2D.Hex6)
                {
                    if (useFunnelPreview && topology == NRGridTopology2D.Square4)
                    {
                        optimizedTestPath = NRFunnelOptimizer2D.Optimize(testPath, gridWidth, testCorridor, edgePreference);
                        smoothNote = "，绿线走漏斗";
                    }
                    else
                    {
                        optimizedTestPath = NRPathOptimizer2D.Optimize(testPath, gridWidth, testCorridor, edgePreference);
                        smoothNote = useFunnelPreview ? "，漏斗只支持四方向，绿线走原优化" : "，绿线走原优化";
                    }
                }
                pathStatus = (jpsAccepted ? "JPS：" : useJpsExperimental ? "A* 回退：" : "A*：") + testPath.Count.ToString("N0") + " 个节点，" + (topology==NRGridTopology2D.Hex6?"六方向":topology==NRGridTopology2D.Square8?"八方向":"四方向") + "移动步数 " + (testPath.Count - 1) +
                    (jpsAccepted ? "，校验通过" : useJpsExperimental ? "；原因：" + jpsDiagnostic : "") + smoothNote;
                singleSearchReport = FormatSingleSearch(ctx.PrepareMs, aStarMs, referencePath, jpsRan, jpsMs, jps, ctx.Graph, JpsIdleNote());
            }
            catch (Exception ex)
            {
                pathStatus = "路径测试失败：" + ex.Message;
                singleSearchReport = pathStatus;
                UnityEngine.Debug.LogException(ex);
            }
            Repaint();
        }

        private struct SearchContext
        {
            public NRWalkabilityData2D Data;
            public INRGraph Graph;
            public NRPathCorridor2D Corridor;
            public double PrepareMs;
        }

        private bool IsJpsBenchmarkSupported()
        {
            return diagonalCostMode == NRDiagonalCostMode2D.Euclidean &&
                (topology == NRGridTopology2D.Square4 || topology == NRGridTopology2D.Square8);
        }

        private bool TryBuildSearchContext(out SearchContext ctx, out string error)
        {
            ctx = new SearchContext();
            error = "";
            if (mask == null || gridWidth <= 0 || gridHeight <= 0)
            {
                error = "请先加载地图。";
                return false;
            }
            long total = (long)gridWidth * gridHeight;
            if (total > MaxTestNodes)
            {
                error = "当前网格 " + total.ToString("N0") + " 节点。为防止线性 OpenSet A* 卡住编辑器，路径测试限制为 "
                    + MaxTestNodes.ToString("N0") + " 节点；请增大每格像素。";
                return false;
            }
            var watch = Stopwatch.StartNew();
            byte[] bits = BuildWalkableBits();
            var data = new NRWalkabilityData2D(gridWidth, gridHeight, false);
            for (int i = 0; i < gridWidth * gridHeight; i++)
                if ((bits[i >> 3] & (1 << (i & 7))) != 0)
                    data.SetWalkable(i % gridWidth, i / gridWidth, true);
            NRMovementRules2D rules = CurrentMovementRules();
            INRGraph graph = new NRConfiguredGrid2DGraph(data,
                new Vector2(worldSize.x * pixelsPerCellX / W, worldSize.y * pixelsPerCellY / H), rules);
            NRPathCorridor2D corridor = topology == NRGridTopology2D.Hex6 ? null : new NRPathCorridor2D(data, agentRadiusCells);
            if (agentRadiusCells > 0 && corridor != null)
                graph = new NRClearanceFilteredGraph2D(graph, corridor);
            watch.Stop();
            ctx.Data = data;
            ctx.Graph = graph;
            ctx.Corridor = corridor;
            ctx.PrepareMs = watch.Elapsed.TotalMilliseconds;
            return true;
        }

        private static IReadOnlyList<int> TimeSearch(Func<IReadOnlyList<int>> search, out double milliseconds)
        {
            search();
            var watch = Stopwatch.StartNew();
            IReadOnlyList<int> path = search();
            watch.Stop();
            milliseconds = watch.Elapsed.TotalMilliseconds;
            return path;
        }

        private string JpsIdleNote()
        {
            if (!IsJpsBenchmarkSupported())
                return "当前拓扑或斜向代价不能用 JPS，这条路径走 A*。";
            return "JPS 开关关闭，这条路径走 A*。";
        }

        private string FormatSingleSearch(double prepareMs, double aStarMs, IReadOnlyList<int> aStarPath,
            bool jpsRan, double jpsMs, IReadOnlyList<int> jpsPath, INRGraph graph, string jpsIdleNote)
        {
            float aCost = PathTravelCost(graph, aStarPath);
            var text = new StringBuilder();
            text.Append("地图准备 ").Append(prepareMs.ToString("F2")).AppendLine(" ms（采样、建图、安全距离；不计入搜索）");
            text.Append("纯搜索 A* ").Append(aStarMs.ToString("F3")).Append(" ms");
            text.Append("，代价 ").Append(float.IsInfinity(aCost) ? "无路径" : aCost.ToString("F3"));
            if (!jpsRan)
            {
                text.AppendLine();
                text.Append(jpsIdleNote);
                return text.ToString();
            }
            float jCost = PathTravelCost(graph, jpsPath);
            text.AppendLine();
            text.Append("纯搜索 JPS ").Append(jpsMs.ToString("F3")).Append(" ms");
            text.Append("，代价 ").Append(float.IsInfinity(jCost) ? "无路径" : jCost.ToString("F3"));
            text.AppendLine();
            text.Append("校验不计入 JPS 耗时。预热一次，不计入耗时。");
            return text.ToString();
        }

        private float PathTravelCost(INRGraph graph, IReadOnlyList<int> path)
        {
            if (graph == null || path == null || path.Count == 0) return float.PositiveInfinity;
            var edges = new List<NREdge>(8);
            float cost = 0f;
            for (int i = 1; i < path.Count; i++)
            {
                edges.Clear();
                graph.GetEdges(path[i - 1], edges);
                bool found = false;
                foreach (var edge in edges)
                {
                    if (edge.ToNodeId != path[i]) continue;
                    cost += edge.Cost;
                    found = true;
                    break;
                }
                if (!found) return float.PositiveInfinity;
            }
            return cost;
        }

        private static double Percentile95(List<double> samples)
        {
            if (samples == null || samples.Count == 0) return 0;
            var ordered = new List<double>(samples);
            ordered.Sort();
            int index = Mathf.Clamp(Mathf.CeilToInt(ordered.Count * 0.95f) - 1, 0, ordered.Count - 1);
            return ordered[index];
        }

        private void RunSearchBenchmark()
        {
            Vector2Int? keepStart = testStart;
            Vector2Int? keepGoal = testGoal;
            List<int> keepPath = testPath;
            List<Vector2> keepOptimized = optimizedTestPath;
            NRPathCorridor2D keepCorridor = testCorridor;
            string keepStatus = pathStatus;
            try
            {
                if (!IsJpsBenchmarkSupported())
                {
                    benchmarkReport = "当前拓扑或斜向代价不支持 JPS。请用 Square4 或 Square8，斜向代价选 Euclidean。";
                    return;
                }
                string error;
                SearchContext ctx;
                if (!TryBuildSearchContext(out ctx, out error))
                {
                    benchmarkReport = error;
                    return;
                }
                var walkable = new List<int>();
                int cellCount = gridWidth * gridHeight;
                for (int i = 0; i < cellCount; i++)
                    if (ctx.Data.IsWalkable(i % gridWidth, i / gridWidth)) walkable.Add(i);
                if (walkable.Count < 2)
                {
                    benchmarkReport = "可走格子少于 2 个，无法抽随机起终点。";
                    return;
                }
                int requested = Mathf.Clamp(benchmarkPairs, 10, 100);
                var random = new System.Random(benchmarkSeed);
                var aTimes = new List<double>(requested);
                var jTimes = new List<double>(requested);
                int failures = 0;
                int attempts = 0;
                int maxAttempts = requested * 30;
                var failureLines = new StringBuilder();
                bool eight = topology == NRGridTopology2D.Square8;
                while (aTimes.Count < requested && attempts < maxAttempts)
                {
                    attempts++;
                    int startId = walkable[random.Next(walkable.Count)];
                    int goalId = walkable[random.Next(walkable.Count)];
                    if (startId == goalId) continue;
                    double aMs, jMs;
                    IReadOnlyList<int> aPath = TimeSearch(() => NRAStar.FindPath(ctx.Graph, startId, goalId), out aMs);
                    IReadOnlyList<int> jPath = TimeSearch(() => NRJumpPointSearch2D.FindPath(ctx.Data, startId, goalId, ctx.Corridor, eight, ctx.Graph), out jMs);
                    bool aReached = aPath != null && aPath.Count > 0;
                    bool jReached = jPath != null && jPath.Count > 0;
                    bool mismatch = aReached != jReached;
                    if (aReached && jReached)
                    {
                        string reason;
                        if (!ValidateJpsAgainstGraph(jPath, ctx.Graph, aPath, out reason))
                            mismatch = true;
                    }
                    aTimes.Add(aMs);
                    jTimes.Add(jMs);
                    if (!mismatch) continue;
                    failures++;
                    if (failureLines.Length > 500) continue;
                    int sx = startId % gridWidth, sy = startId / gridWidth;
                    int gx = goalId % gridWidth, gy = goalId / gridWidth;
                    failureLines.Append("失败 (").Append(sx).Append(',').Append(sy).Append(") → (")
                        .Append(gx).Append(',').Append(gy).AppendLine(")");
                }
                double sumA = 0, sumJ = 0;
                for (int i = 0; i < aTimes.Count; i++) { sumA += aTimes[i]; sumJ += jTimes[i]; }
                double avgA = aTimes.Count > 0 ? sumA / aTimes.Count : 0;
                double avgJ = jTimes.Count > 0 ? sumJ / jTimes.Count : 0;
                var report = new StringBuilder();
                report.Append("地图准备 ").Append(ctx.PrepareMs.ToString("F2")).AppendLine(" ms（采样、建图、安全距离；不计入搜索）");
                report.Append("完成 ").Append(aTimes.Count).Append(" / ").Append(requested)
                    .Append(" 组，种子 ").Append(benchmarkSeed).AppendLine();
                report.Append("A* 平均 ").Append(avgA.ToString("F3")).Append(" ms，P95 ")
                    .Append(Percentile95(aTimes).ToString("F3")).Append(" ms，总 ").Append(sumA.ToString("F2")).AppendLine(" ms");
                report.Append("JPS 平均 ").Append(avgJ.ToString("F3")).Append(" ms，P95 ")
                    .Append(Percentile95(jTimes).ToString("F3")).Append(" ms，总 ").Append(sumJ.ToString("F2")).AppendLine(" ms");
                report.Append("加速比 ").Append(sumJ > 0 ? (sumA / sumJ).ToString("F2") : "—").AppendLine("×（A* 总耗时 ÷ JPS 总耗时）");
                report.Append("正确性差异 ").Append(failures).AppendLine("（可达性或路径代价不一致）");
                report.Append("校验不计入 JPS 耗时。每组预热一次，不计入耗时。");
                if (failureLines.Length > 0)
                {
                    report.AppendLine();
                    report.Append(failureLines);
                }
                benchmarkReport = report.ToString();
                UnityEngine.Debug.Log("JPS 性能基准\n" + benchmarkReport);
            }
            finally
            {
                testStart = keepStart;
                testGoal = keepGoal;
                testPath = keepPath;
                optimizedTestPath = keepOptimized;
                testCorridor = keepCorridor;
                pathStatus = keepStatus;
                Repaint();
            }
        }

        private bool ValidateJpsAgainstGraph(IReadOnlyList<int> candidate, INRGraph graph,
            IReadOnlyList<int> reference, out string reason)
        {
            reason = "";
            if (candidate == null || reference == null || candidate.Count == 0 || reference.Count == 0 ||
                candidate[0] != reference[0] || candidate[candidate.Count - 1] != reference[reference.Count - 1])
            {
                reason = "路径起点、终点或节点数量不匹配";
                return false;
            }
            var edges = new List<NREdge>(8);
            string invalidConnection = "";
            float CandidateCost(IReadOnlyList<int> path)
            {
                float cost = 0f;
                for (int i = 1; i < path.Count; i++)
                {
                    edges.Clear();
                    graph.GetEdges(path[i - 1], edges);
                    bool found = false;
                    foreach (var edge in edges)
                        if (edge.ToNodeId == path[i]) { cost += edge.Cost; found = true; break; }
                    if (!found)
                    {
                        int from = path[i - 1], to = path[i];
                        invalidConnection = "(" + (from % gridWidth) + "," + (from / gridWidth) + ") → (" +
                            (to % gridWidth) + "," + (to / gridWidth) + ")";
                        return float.PositiveInfinity;
                    }
                }
                return cost;
            }
            float jpsCost = CandidateCost(candidate);
            float aStarCost = CandidateCost(reference);
            if (float.IsInfinity(jpsCost))
            {
                reason = "JPS 路径包含不合法连接：" + invalidConnection;
                return false;
            }
            if (float.IsInfinity(aStarCost))
            {
                reason = "A* 基准路径连接校验失败";
                return false;
            }
            if (Mathf.Abs(jpsCost - aStarCost) > 0.001f)
            {
                reason = "路径代价不同：JPS=" + jpsCost.ToString("F3") +
                    "，A*=" + aStarCost.ToString("F3");
                return false;
            }
            return true;
        }

        private Vector2 TestCellToLocal(Vector2Int cell)
        {
            return PixelToLocal(topology == NRGridTopology2D.Hex6
                ? NRHexGrid2DGeometry.Center(cell.x, cell.y, pixelsPerCellX, pixelsPerCellY)
                : new Vector2((cell.x + 0.5f) * W / gridWidth, (cell.y + 0.5f) * H / gridHeight));
        }

        // Editor-only path preview palette. These colors never enter the exported navigation data.
        private static readonly Color CorridorPreviewFill = new Color(0.05f, 0.72f, 0.25f, 0.23f);
        private static readonly Color RawPathPreviewColor = new Color(0.00f, 0.32f, 1.00f, 1.00f);
        private static readonly Color OptimizedPathPreviewColor = new Color(0.00f, 0.42f, 0.16f, 1.00f);
        private static readonly Color PathPreviewOutline = new Color(0.02f, 0.08f, 0.10f, 0.70f);

        private void DrawTestCorridor()
        {
            if (tool != Tool.PathTest || !showCorridor || testCorridor == null ||
                testPath == null || topology == NRGridTopology2D.Hex6) return;

            // Each cell is painted at most once: overlapping 5x5 neighborhoods must not
            // accumulate opacity and create uneven bright/dark green patches.
            const int maxShown = 3000;
            var drawnCells = new HashSet<int>();
            float sx = W * zoom / gridWidth;
            float sy = H * zoom / gridHeight;
            Handles.BeginGUI();
            foreach (int id in testPath)
            {
                int x = id % gridWidth, y = id / gridWidth;
                for (int dy = -2; dy <= 2; dy++)
                for (int dx = -2; dx <= 2; dx++)
                {
                    int cx = x + dx, cy = y + dy;
                    if (cx < 0 || cx >= gridWidth || cy < 0 || cy >= gridHeight) continue;
                    int cellId = cy * gridWidth + cx;
                    if (drawnCells.Contains(cellId) || !testCorridor.CanStand(cx, cy)) continue;
                    drawnCells.Add(cellId);
                    Vector2 center = TestCellToLocal(new Vector2Int(cx, cy));
                    Rect r = new Rect(center.x - sx * 0.5f, center.y - sy * 0.5f, sx, sy);
                    Handles.DrawSolidRectangleWithOutline(r, CorridorPreviewFill, Color.clear);
                    if (drawnCells.Count >= maxShown) break;
                }
                if (drawnCells.Count >= maxShown) break;
            }
            Handles.EndGUI();
        }

        private void DrawTestPath()
        {
            if (tool != Tool.PathTest || !testStart.HasValue) return;
            Handles.BeginGUI();
            if (testPath != null && testPath.Count > 1)
            {
                Vector3[] points = new Vector3[testPath.Count];
                for (int i = 0; i < testPath.Count; i++)
                {
                    int id = testPath[i];
                    Vector2 p = TestCellToLocal(new Vector2Int(id % gridWidth, id / gridWidth));
                    points[i] = new Vector3(p.x, p.y, 0f);
                }
                // A subtle dark underlay keeps saturated blue visible over sand and foliage.
                Handles.color = PathPreviewOutline;
                Handles.DrawAAPolyLine(5.5f, points);
                Handles.color = RawPathPreviewColor;
                Handles.DrawAAPolyLine(3.5f, points);
            }
            if (optimizedTestPath != null && optimizedTestPath.Count > 1)
            {
                var points = new Vector3[optimizedTestPath.Count];
                for (int i = 0; i < points.Length; i++)
                {
                    Vector2 p = PixelToLocal(new Vector2(optimizedTestPath[i].x * W / gridWidth,
                        optimizedTestPath[i].y * H / gridHeight));
                    points[i] = new Vector3(p.x, p.y, 0);
                }
                Handles.color = PathPreviewOutline;
                Handles.DrawAAPolyLine(6.5f, points);
                Handles.color = OptimizedPathPreviewColor;
                Handles.DrawAAPolyLine(4.5f, points);
            }
            DrawTestPoint(testStart.Value, new Color(0.10f, 0.85f, 0.20f, 1f), "S");
            if (testGoal.HasValue) DrawTestPoint(testGoal.Value, Color.cyan, "G");
            Handles.EndGUI();
        }

        private void DrawTestPoint(Vector2Int cell, Color color, string label)
        {
            Vector2 p = TestCellToLocal(cell);
            Handles.color = PathPreviewOutline;
            Handles.DrawSolidDisc(p, Vector3.forward, 7.5f);
            Handles.color = color;
            Handles.DrawSolidDisc(p, Vector3.forward, 5.5f);
            Handles.Label(p + new Vector2(8f, -8f), label, EditorStyles.boldLabel);
        }

        // The same sampling is used for preview, export and A* test.
        private byte[] BuildWalkableBits()
        {
            if (!walkableBitsDirty && cachedWalkableBits != null) return cachedWalkableBits;
            byte[] computed = BuildWalkableBitsUncached();
            cachedWalkableBits = computed;
            walkableBitsDirty = false;
            return computed;
        }

        private byte[] BuildWalkableBitsUncached()
        {
            if (topology == NRGridTopology2D.Hex6) return BuildHexWalkableBits();
            if (mask == null || gridWidth <= 0 || gridHeight <= 0)
                throw new InvalidOperationException("导航遮罩或网格未初始化");
            int gw = gridWidth, gh = gridHeight;
            int count = checked(gw * gh);
            byte[] bits = new byte[(count + 7) / 8];
            int stride = W + 1;
            int[] prefix = new int[checked((W + 1) * (H + 1))];
            for (int y = 0; y < H; y++)
            {
                int rowSum = 0;
                for (int x = 0; x < W; x++)
                {
                    if (IsBlocked(mask[y * W + x])) rowSum++;
                    prefix[(y + 1) * stride + x + 1] = prefix[y * stride + x + 1] + rowSum;
                }
            }
            for (int y = 0; y < gh; y++)
            {
                int y0 = Mathf.Clamp(y * pixelsPerCellY, 0, H);
                int y1 = Mathf.Min(H, (y + 1) * pixelsPerCellY);
                for (int x = 0; x < gw; x++)
                {
                    int x0 = Mathf.Clamp(x * pixelsPerCellX, 0, W);
                    int x1 = Mathf.Min(W, (x + 1) * pixelsPerCellX);
                    if (x1 <= x0 || y1 <= y0) continue;
                    int blocked = prefix[y1 * stride + x1] - prefix[y0 * stride + x1]
                        - prefix[y1 * stride + x0] + prefix[y0 * stride + x0];
                    int area = (x1 - x0) * (y1 - y0);
                    bool cellBlocked = conservativeSampling
                        ? blocked > 0
                        : (long)blocked * 100 >= (long)blockedCoverageThreshold * area;
                    if (!cellBlocked)
                    {
                        int i = y * gw + x;
                        bits[i >> 3] |= (byte)(1 << (i & 7));
                    }
                }
            }
            return bits;
        }

        // 六边形内的原图像素参与判定；中心超出原图的边缘单元默认不可通行。
        private byte[] BuildHexWalkableBits()
        {
            int count = checked(gridWidth * gridHeight);
            byte[] bits = new byte[(count + 7) / 8];
            for (int row = 0; row < gridHeight; row++)
            for (int col = 0; col < gridWidth; col++)
            {
                Vector2 center = NRHexGrid2DGeometry.Center(col, row, pixelsPerCellX, pixelsPerCellY);
                if (center.x < 0 || center.y < 0 || center.x >= W || center.y >= H) continue;
                int minX = Mathf.Max(0, Mathf.FloorToInt(center.x - pixelsPerCellX * 0.5f));
                int maxX = Mathf.Min(W - 1, Mathf.CeilToInt(center.x + pixelsPerCellX * 0.5f));
                int minY = Mathf.Max(0, Mathf.FloorToInt(center.y - pixelsPerCellY * 0.5f));
                int maxY = Mathf.Min(H - 1, Mathf.CeilToInt(center.y + pixelsPerCellY * 0.5f));
                int red = 0, area = 0;
                for (int y = minY; y <= maxY; y++)
                for (int x = minX; x <= maxX; x++)
                {
                    if (!NRHexGrid2DGeometry.Contains(new Vector2(x + 0.5f, y + 0.5f),
                        center, pixelsPerCellX, pixelsPerCellY)) continue;
                    area++;
                    if (IsBlocked(mask[y * W + x])) red++;
                }
                if (area == 0) continue;
                bool blocked = conservativeSampling ? red > 0 :
                    (long)red * 100 >= (long)blockedCoverageThreshold * area;
                if (!blocked)
                {
                    int id = row * gridWidth + col;
                    bits[id >> 3] |= (byte)(1 << (id & 7));
                }
            }
            return bits;
        }

        private void InvalidateFinalGrid()
        {
            finalGridDirty = true;
            hexPreviewDirty = true;
            walkableBitsDirty = true;
            cachedWalkableBits = null;
            InvalidateTestPath();
            Repaint();
        }

        private void EnsureFinalGridTexture()
        {
            if (!finalGridDirty) return;
            finalGridDirty = false;
            if (finalGridTexture != null) DestroyImmediate(finalGridTexture);
            finalGridTexture = null;
            if (mask == null || gridWidth <= 0 || gridHeight <= 0) return;
            // Preview one pixel per navigation cell; never allocate an image-sized copy.
            byte[] bits = BuildWalkableBits();
            finalGridTexture = new Texture2D(gridWidth, gridHeight, TextureFormat.RGBA32, false);
            finalGridTexture.filterMode = FilterMode.Point;
            finalGridTexture.wrapMode = TextureWrapMode.Clamp;
            Color32[] colors = new Color32[gridWidth * gridHeight];
            for (int i = 0; i < colors.Length; i++)
                colors[i] = (bits[i >> 3] & (1 << (i & 7))) != 0 ? White : Red;
            finalGridTexture.SetPixels32(colors);
            finalGridTexture.Apply(false, false);
        }

        // Fill only white components fully enclosed by red; edge-connected white stays white.
        private void FillSmallWhiteHoles()
        {
            if (mask == null) return;
            bool[] visited = new bool[mask.Length];
            int[] queue = new int[mask.Length];
            int filled = 0;
            for (int i = 0; i < mask.Length; i++)
            {
                if (visited[i] || IsBlocked(mask[i])) continue;
                int head = 0, tail = 0;
                bool touchesBoundary = false;
                visited[i] = true;
                queue[tail++] = i;
                while (head < tail)
                {
                    int p = queue[head++];
                    int x = p % W, y = p / W;
                    if (x == 0 || x == W - 1 || y == 0 || y == H - 1)
                        touchesBoundary = true;
                    if (x > 0) Visit(p - 1);
                    if (x < W - 1) Visit(p + 1);
                    if (y > 0) Visit(p - W);
                    if (y < H - 1) Visit(p + W);
                }
                if (!touchesBoundary && tail <= whiteHoleThreshold)
                {
                    for (int j = 0; j < tail; j++) mask[queue[j]] = Red;
                    filled += tail;
                }
                void Visit(int n)
                {
                    if (visited[n] || IsBlocked(mask[n])) return;
                    visited[n] = true;
                    queue[tail++] = n;
                }
            }
            if (filled > 0) Commit();
            status = "已填补封闭白洞 " + filled.ToString("N0") + " 像素（Ctrl+Z 撤销）";
        }

        private NRMovementRules2D CurrentMovementRules()
        {
            return new NRMovementRules2D
            {
                Topology = topology,
                AllowDiagonal = topology == NRGridTopology2D.Square8,
                CornerRule = cornerRule,
                DiagonalCostMode = diagonalCostMode
            };
        }

        private void WriteNavigationGrid(string path)
        {
            byte[] bits = BuildWalkableBits();
            NRNavigationBinary2D.Write(path, mapId, gridWidth, gridHeight,
                worldOrigin, new Vector2(worldSize.x * pixelsPerCellX / W, worldSize.y * pixelsPerCellY / H), bits, CurrentMovementRules());
        }

    }

}
#endif
