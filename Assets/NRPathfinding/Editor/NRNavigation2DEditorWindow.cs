
#if UNITY_EDITOR
using System;
using System.Collections.Generic;
using System.IO;
using UnityEditor;
using UnityEngine;

namespace NRPathfinding.Editor
{
    public sealed class NRNavigation2DEditorWindow : EditorWindow
    {
        private NRNavigation2DDocument document;
        private NRNavigationOverride2D manualData;
        private NRWalkabilityData2D autoData;
        private NRWalkabilityData2D bakedData;

        private string currentFilePath;
        private string mapId = "NewMap";

        private Vector2 origin = Vector2.zero;
        private Vector2 cellSize = Vector2.one;
        private int width = 20;
        private int height = 20;

        private bool isDirty;
        private bool paintMode;
        private bool showGrid = true;

        private NRWalkabilityOverride brushMode =
            NRWalkabilityOverride.Blocked;

        // Collider2D 烘焙
        [SerializeField]
        private LayerMask obstacleLayers;

        private SerializedObject serializedWindow;
        private SerializedProperty obstacleLayerProperty;

        private float obstaclePadding;

        // 图片分析
        private Texture2D sourceTexture;
        private Rect imageWorldRect =
            new Rect(0, 0, 100, 80);

        private Color blockedColor =
            new Color(0.1f, 0.55f, 0.7f);

        private float colorTolerance = 0.18f;

        // 防止一次绘制重复处理同一个格子
        private Vector2Int lastPaintedCell =
            new Vector2Int(int.MinValue, int.MinValue);

        private const int MaxPreviewCells = 10000;

        [MenuItem("NRPathfinding/Navigation 2D Editor")]
        public static void Open()
        {
            GetWindow<NRNavigation2DEditorWindow>(
                "NR Navigation 2D");
        }

        private void OnEnable()
        {
            SceneView.duringSceneGui += OnSceneGUI;

            serializedWindow = new SerializedObject(this);
            obstacleLayerProperty =
                serializedWindow.FindProperty(
                    "obstacleLayers");
        }

        private void OnDisable()
        {
            SceneView.duringSceneGui -= OnSceneGUI;
        }

        private void OnGUI()
        {
            EditorGUILayout.LabelField(
                "NRPathfinding - 2D Navigation Editor",
                EditorStyles.boldLabel);

            EditorGUILayout.Space(8);
            DrawDocumentControls();

            if (document == null)
            {
                EditorGUILayout.HelpBox(
                    "请先创建或打开导航文档。",
                    MessageType.Info);
                return;
            }

            EditorGUILayout.Space(10);
            DrawDocumentInfo();

            EditorGUILayout.Space(12);
            DrawColliderBakeControls();

            EditorGUILayout.Space(12);
            DrawImageAnalysisControls();

            EditorGUILayout.Space(12);
            DrawBrushControls();
        }

        // =====================================
        // 文档操作
        // =====================================

        private void DrawDocumentControls()
        {
            EditorGUILayout.BeginHorizontal();

            if (GUILayout.Button("新建文档"))
                CreateDocument();

            if (GUILayout.Button("打开 JSON"))
                OpenDocument();

            EditorGUILayout.EndHorizontal();

            using (new EditorGUI.DisabledScope(
                document == null))
            {
                if (GUILayout.Button("保存 JSON"))
                    SaveDocument();
            }
        }

        private void CreateDocument()
        {
            if (!ConfirmDiscardChanges())
                return;

            document = new NRNavigation2DDocument
            {
                Version = 1,
                MapId = "NewMap",
                OriginX = 0,
                OriginY = 0,
                CellSizeX = 1,
                CellSizeY = 1,
                Width = 20,
                Height = 20,
                ManualOverrides =
                    new List<NRNavigationCellOverrideRecord>()
            };

            currentFilePath = null;
            LoadFieldsFromDocument();

            manualData = new NRNavigationOverride2D(
                width, height);

            autoData = null;
            bakedData = null;

            paintMode = false;
            isDirty = true;

            Repaint();
            SceneView.RepaintAll();
        }

        private void OpenDocument()
        {
            if (!ConfirmDiscardChanges())
                return;

            string path = EditorUtility.OpenFilePanel(
                "打开导航文档",
                Application.dataPath,
                "json");

            if (string.IsNullOrEmpty(path))
                return;

            try
            {
                NRNavigation2DDocument loaded =
                    NRNavigation2DJsonSerializer.Load(path);

                if (!ValidateDocument(loaded))
                    return;

                if (loaded.ManualOverrides == null)
                {
                    loaded.ManualOverrides =
                        new List<NRNavigationCellOverrideRecord>();
                }

                NRNavigationOverride2D restored =
                    new NRNavigationOverride2D(
                        loaded.Width,
                        loaded.Height);

                restored.ImportRecords(
                    loaded.ManualOverrides);

                document = loaded;
                manualData = restored;

                currentFilePath = path;
                LoadFieldsFromDocument();

                autoData = null;
                bakedData = null;

                paintMode = false;
                isDirty = false;

                Repaint();
                SceneView.RepaintAll();
            }
            catch (Exception ex)
            {
                EditorUtility.DisplayDialog(
                    "打开失败",
                    ex.Message,
                    "确定");
            }
        }

        private void SaveDocument()
        {
            if (document == null ||
                !ValidateFields())
                return;

            string path = currentFilePath;

            if (string.IsNullOrEmpty(path))
            {
                path = EditorUtility.SaveFilePanelInProject(
                    "保存导航文档",
                    mapId + ".navedit",
                    "json",
                    "选择项目内的保存位置。");
            }

            if (string.IsNullOrEmpty(path))
                return;

            try
            {
                ApplyFieldsToDocument();

                string absolutePath =
                    Path.GetFullPath(path);

                NRNavigation2DJsonSerializer.Save(
                    absolutePath,
                    document);

                currentFilePath = absolutePath;
                isDirty = false;

                AssetDatabase.Refresh();

                Debug.Log(
                    "导航文档保存成功：" +
                    absolutePath);
            }
            catch (Exception ex)
            {
                EditorUtility.DisplayDialog(
                    "保存失败",
                    ex.Message,
                    "确定");
            }
        }

        // =====================================
        // 地图配置
        // =====================================

        private void DrawDocumentInfo()
        {
            EditorGUILayout.LabelField(
                "地图配置",
                EditorStyles.boldLabel);

            EditorGUI.BeginChangeCheck();

            mapId = EditorGUILayout.TextField(
                "地图 ID", mapId);

            bool hasOverrides =
                CountManualOverrides() > 0;

            using (new EditorGUI.DisabledScope(
                hasOverrides))
            {
                origin = EditorGUILayout.Vector2Field(
                    "世界原点", origin);

                cellSize = EditorGUILayout.Vector2Field(
                    "格子尺寸", cellSize);

                width = EditorGUILayout.IntField(
                    "网格宽度", width);

                height = EditorGUILayout.IntField(
                    "网格高度", height);
            }

            if (EditorGUI.EndChangeCheck())
            {
                isDirty = true;

                // 空间配置变化时，旧自动数据失效
                autoData = null;
                bakedData = null;

                SceneView.RepaintAll();
            }

            EditorGUILayout.Space(8);

            EditorGUILayout.LabelField(
                "人工覆盖数量",
                CountManualOverrides().ToString());

            EditorGUILayout.LabelField(
                "当前文件",
                string.IsNullOrEmpty(currentFilePath)
                    ? "尚未保存"
                    : currentFilePath);

            if (hasOverrides)
            {
                EditorGUILayout.HelpBox(
                    "存在人工绘制数据，已锁定空间参数。" +
                    "如需重新设置网格，可先备份文档，" +
                    "然后清除人工覆盖。",
                    MessageType.Info);

                if (GUILayout.Button(
                    "清除全部人工覆盖（不可撤销）"))
                {
                    ClearAllManualOverrides();
                }
            }

            if (isDirty)
            {
                EditorGUILayout.HelpBox(
                    "当前文档存在未保存的修改。",
                    MessageType.Warning);
            }
        }

        private void ClearAllManualOverrides()
        {
            bool confirmed =
                EditorUtility.DisplayDialog(
                    "确认清除",
                    "将清除当前文档全部人工覆盖。" +
                    "此操作尚不支持 Undo，建议先备份 JSON。",
                    "确认清除",
                    "取消");

            if (!confirmed)
                return;

            manualData.ClearAll();

            document.ManualOverrides.Clear();

            isDirty = true;

            RebuildMergedData();

            Repaint();
            SceneView.RepaintAll();
        }

        // =====================================
        // Collider2D 自动粗烘焙
        // =====================================

        private void DrawColliderBakeControls()
        {
            EditorGUILayout.LabelField(
                "Collider2D 自动粗烘焙",
                EditorStyles.boldLabel);

            serializedWindow.Update();

            EditorGUILayout.PropertyField(
                obstacleLayerProperty,
                new GUIContent("障碍 Layer"));

            serializedWindow.ApplyModifiedProperties();

            obstaclePadding = EditorGUILayout.FloatField(
                "障碍安全边距",
                obstaclePadding);

            if (GUILayout.Button("根据 Collider2D 烘焙"))
            {
                RunColliderBake();
            }
        }

        private void RunColliderBake()
        {
            if (!ValidateFields())
                return;

            if (obstacleLayers.value == 0)
            {
                EditorUtility.DisplayDialog(
                    "未设置障碍 Layer",
                    "请先选择参与检测的 Layer。",
                    "确定");
                return;
            }

            if (obstaclePadding < 0f ||
                !IsFinite(obstaclePadding))
            {
                EditorUtility.DisplayDialog(
                    "参数错误",
                    "安全边距必须为有限非负数。",
                    "确定");
                return;
            }

            try
            {
                NRGrid2DSpace space =
                    new NRGrid2DSpace(
                        origin, cellSize);

                autoData =
                    NRNavigation2DAutoBaker.Bake(
                        space,
                        width,
                        height,
                        obstacleLayers,
                        obstaclePadding);

                RebuildMergedData();

                Debug.Log(
                    "Collider2D 烘焙完成：" +
                    autoData.CellCount + " 格");

                Repaint();
                SceneView.RepaintAll();
            }
            catch (Exception ex)
            {
                EditorUtility.DisplayDialog(
                    "烘焙失败",
                    ex.Message,
                    "确定");
            }
        }

        // =====================================
        // 图片自动分析
        // =====================================

        private void DrawImageAnalysisControls()
        {
            EditorGUILayout.LabelField(
                "整张图片自动分析",
                EditorStyles.boldLabel);

            sourceTexture = (Texture2D)
                EditorGUILayout.ObjectField(
                    "地图 Texture2D",
                    sourceTexture,
                    typeof(Texture2D),
                    false);

            imageWorldRect = EditorGUILayout.RectField(
                "图片世界范围",
                imageWorldRect);

            blockedColor = EditorGUILayout.ColorField(
                "障碍参考颜色",
                blockedColor);

            colorTolerance = EditorGUILayout.Slider(
                "颜色容差",
                colorTolerance,
                0f,
                1f);

            EditorGUILayout.HelpBox(
                "第一版使用颜色相似度分析。" +
                "适合识别海水等颜色明显的区域，" +
                "不能准确理解房屋、石头等复杂物体。",
                MessageType.Info);

            if (GUILayout.Button(
                "分析图片生成初始导航"))
            {
                RunImageAnalysis();
            }
        }

        private void RunImageAnalysis()
        {
            if (!ValidateFields())
                return;

            if (sourceTexture == null)
            {
                EditorUtility.DisplayDialog(
                    "未选择图片",
                    "请先选择 Texture2D。",
                    "确定");
                return;
            }

            try
            {
                NRGrid2DSpace space =
                    new NRGrid2DSpace(
                        origin, cellSize);

                autoData =
                    NRImageNavigationAnalyzer.Analyze(
                        sourceTexture,
                        space,
                        width,
                        height,
                        imageWorldRect,
                        blockedColor,
                        colorTolerance);

                RebuildMergedData();

                Debug.Log(
                    "图片分析完成：" +
                    autoData.CellCount + " 格");

                Repaint();
                SceneView.RepaintAll();
            }
            catch (Exception ex)
            {
                EditorUtility.DisplayDialog(
                    "图片分析失败",
                    ex.Message,
                    "确定");
            }
        }

        // =====================================
        // 画笔
        // =====================================

        private void DrawBrushControls()
        {
            EditorGUILayout.LabelField(
                "导航画笔",
                EditorStyles.boldLabel);

            showGrid = EditorGUILayout.Toggle(
                "显示导航网格",
                showGrid);

            bool nextPaintMode =
                EditorGUILayout.Toggle(
                    "启用绘制模式",
                    paintMode);

            if (nextPaintMode != paintMode)
            {
                if (nextPaintMode && !ValidateFields())
                {
                    paintMode = false;
                }
                else
                {
                    // 开启画笔时不重建人工数据
                    paintMode = nextPaintMode;
                }

                SceneView.RepaintAll();
            }

            brushMode =
                (NRWalkabilityOverride)
                EditorGUILayout.EnumPopup(
                    "画笔类型",
                    brushMode);

            EditorGUILayout.HelpBox(
                "Blocked：人工禁止通行\n" +
                "Walkable：人工允许通行\n" +
                "None：清除人工修改\n\n" +
                "在 Scene 视图中使用鼠标左键绘制。",
                MessageType.Info);
        }

        // =====================================
        // 数据同步
        // =====================================

        private void LoadFieldsFromDocument()
        {
            mapId = document.MapId;

            origin = new Vector2(
                document.OriginX,
                document.OriginY);

            cellSize = new Vector2(
                document.CellSizeX,
                document.CellSizeY);

            width = document.Width;
            height = document.Height;
        }

        private void ApplyFieldsToDocument()
        {
            document.MapId = mapId;
            document.OriginX = origin.x;
            document.OriginY = origin.y;
            document.CellSizeX = cellSize.x;
            document.CellSizeY = cellSize.y;
            document.Width = width;
            document.Height = height;

            if (document.ManualOverrides == null)
            {
                document.ManualOverrides =
                    new List<NRNavigationCellOverrideRecord>();
            }

            manualData.ExportRecords(
                document.ManualOverrides);
        }

        private void RebuildMergedData()
        {
            if (autoData == null || manualData == null)
            {
                bakedData = null;
                return;
            }

            bakedData = NRGrid2DMaskBaker.Bake(
                autoData,
                manualData);
        }

        private int CountManualOverrides()
        {
            return document?.ManualOverrides?.Count ?? 0;
        }

        // =====================================
        // 验证
        // =====================================

        private bool ValidateFields()
        {
            if (document == null ||
                string.IsNullOrWhiteSpace(mapId) ||
                width <= 0 ||
                height <= 0 ||
                cellSize.x <= 0 ||
                cellSize.y <= 0 ||
                !IsFinite(origin.x) ||
                !IsFinite(origin.y) ||
                !IsFinite(cellSize.x) ||
                !IsFinite(cellSize.y))
            {
                EditorUtility.DisplayDialog(
                    "配置无效",
                    "请检查地图 ID、网格尺寸和世界原点。",
                    "确定");
                return false;
            }

            if (CountManualOverrides() > 0)
            {
                bool spatialChanged =
                    width != document.Width ||
                    height != document.Height ||
                    origin.x != document.OriginX ||
                    origin.y != document.OriginY ||
                    cellSize.x != document.CellSizeX ||
                    cellSize.y != document.CellSizeY;

                if (spatialChanged)
                {
                    EditorUtility.DisplayDialog(
                        "空间配置变更",
                        "存在人工覆盖数据，" +
                        "不能直接修改网格空间参数。",
                        "确定");
                    return false;
                }
            }

            if (manualData == null ||
                manualData.Width != width ||
                manualData.Height != height)
            {
                EditorUtility.DisplayDialog(
                    "数据尺寸不匹配",
                    "当前人工数据与网格尺寸不一致。" +
                    "请重新打开文档或创建新文档。",
                    "确定");
                return false;
            }

            return true;
        }

        private bool ValidateDocument(
            NRNavigation2DDocument loaded)
        {
            return loaded != null &&
                   loaded.Width > 0 &&
                   loaded.Height > 0 &&
                   loaded.CellSizeX > 0 &&
                   loaded.CellSizeY > 0 &&
                   IsFinite(loaded.OriginX) &&
                   IsFinite(loaded.OriginY) &&
                   IsFinite(loaded.CellSizeX) &&
                   IsFinite(loaded.CellSizeY) &&
                   !string.IsNullOrWhiteSpace(loaded.MapId);
        }

        private static bool IsFinite(float value)
        {
            return !float.IsNaN(value) &&
                   !float.IsInfinity(value);
        }

        private bool ConfirmDiscardChanges()
        {
            if (!isDirty)
                return true;

            return EditorUtility.DisplayDialog(
                "未保存的修改",
                "当前修改尚未保存，是否放弃？",
                "放弃修改",
                "取消");
        }

        // =====================================
        // Scene 视图绘制
        // =====================================

        private void OnSceneGUI(SceneView sceneView)
        {
            if (document == null ||
                manualData == null ||
                !showGrid)
                return;

            if (width <= 0 ||
                height <= 0 ||
                cellSize.x <= 0 ||
                cellSize.y <= 0 ||
                !IsFinite(cellSize.x) ||
                !IsFinite(cellSize.y) ||
                !IsFinite(origin.x) ||
                !IsFinite(origin.y))
                return;

            if (manualData.Width != width ||
                manualData.Height != height)
                return;

            NRGrid2DSpace space =
                new NRGrid2DSpace(
                    origin, cellSize);

            DrawNavigationGrid(space);

            if (!paintMode)
                return;

            Event e = Event.current;

            if (e.alt)
                return;

            if (e.type == EventType.Layout)
            {
                HandleUtility.AddDefaultControl(
                    GUIUtility.GetControlID(
                        FocusType.Passive));
            }

            if (e.button != 0)
                return;

            if (e.type != EventType.MouseDown &&
                e.type != EventType.MouseDrag)
            {
                if (e.type == EventType.MouseUp)
                {
                    lastPaintedCell =
                        new Vector2Int(
                            int.MinValue,
                            int.MinValue);
                }

                return;
            }

            Ray ray =
                HandleUtility.GUIPointToWorldRay(
                    e.mousePosition);

            Plane plane =
                new Plane(
                    Vector3.forward,
                    Vector3.zero);

            if (!plane.Raycast(
                ray,
                out float distance))
                return;

            Vector3 world =
                ray.GetPoint(distance);

            Vector2Int grid =
                space.WorldToGrid(
                    new Vector2(
                        world.x,
                        world.y));

            if (grid.x < 0 ||
                grid.x >= width ||
                grid.y < 0 ||
                grid.y >= height)
                return;

            if (grid == lastPaintedCell)
            {
                e.Use();
                return;
            }

            lastPaintedCell = grid;

            NRWalkabilityOverride previous =
                manualData.Get(
                    grid.x,
                    grid.y);

            if (previous != brushMode)
            {
                manualData.Set(
                    grid.x,
                    grid.y,
                    brushMode);

                manualData.ExportRecords(
                    document.ManualOverrides);

                isDirty = true;

                RebuildMergedData();

                Repaint();
                sceneView.Repaint();
            }

            e.Use();
        }

        private void DrawNavigationGrid(
            NRGrid2DSpace space)
        {
            long totalCells =
                (long)width * height;

            if (totalCells > MaxPreviewCells)
                return;

            Vector2 size = space.CellSize;

            for (int y = 0; y < height; y++)
            {
                for (int x = 0; x < width; x++)
                {
                    Vector2 center =
                        space.GridToWorld(x, y);

                    Vector3 position =
                        new Vector3(
                            center.x,
                            center.y,
                            0f);

                    NRWalkabilityOverride state =
                        manualData.Get(x, y);

                    bool hasAuto =
                        autoData != null &&
                        autoData.Width == width &&
                        autoData.Height == height;

                    Color fillColor;

                    switch (state)
                    {
                        case NRWalkabilityOverride.Walkable:
                            fillColor = new Color(
                                0f, 1f, 0f, 0.55f);
                            break;

                        case NRWalkabilityOverride.Blocked:
                            fillColor = new Color(
                                1f, 0f, 0f, 0.55f);
                            break;

                        default:
                            if (!hasAuto)
                            {
                                fillColor = new Color(
                                    0.5f, 0.5f, 0.5f, 0.08f);
                            }
                            else
                            {
                                fillColor =
                                    autoData.IsWalkable(x, y)
                                        ? new Color(
                                            1f, 1f, 1f, 0.10f)
                                        : new Color(
                                            1f, 0.25f, 0f, 0.30f);
                            }
                            break;
                    }

                    Vector3[] corners =
                    {
                        position + new Vector3(
                            -size.x * 0.5f,
                            -size.y * 0.5f,
                            0f),

                        position + new Vector3(
                            -size.x * 0.5f,
                            size.y * 0.5f,
                            0f),

                        position + new Vector3(
                            size.x * 0.5f,
                            size.y * 0.5f,
                            0f),

                        position + new Vector3(
                            size.x * 0.5f,
                            -size.y * 0.5f,
                            0f)
                    };

                    Handles.DrawSolidRectangleWithOutline(
                        corners,
                        fillColor,
                        new Color(
                            1f, 1f, 1f, 0.12f));
                }
            }
        }
    }
}
#endif
