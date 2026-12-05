using System;
using System.Collections.Generic;
using UnityEngine;

namespace NRPathfinding
{
    /// <summary>
    /// 独立的连续路径跟随器。输入世界坐标路点，不依赖 Editor、A* 或 ScriptableObject。
    /// 这里只负责运动；路径有效性由导航层验证，物理碰撞由项目自己的角色控制器负责。
    /// </summary>
    public sealed class NRPathFollower2D : MonoBehaviour
    {
        [SerializeField, Min(0.01f)] private float speed = 3f;
        [SerializeField, Min(0.001f)] private float arrivalTolerance = 0.035f;
        [SerializeField] private bool rotateTowardsMovement = false;
        [SerializeField, Min(0f)] private float turnSpeedDegrees = 540f;
        private readonly List<Vector2> waypoints = new List<Vector2>();
        private int nextWaypoint;
        private bool moveOnParentPlane;
        public bool IsMoving => nextWaypoint < waypoints.Count;
        public event Action OnArrived;

        public void SetWaypoints(IReadOnlyList<Vector2> worldWaypoints)
        {
            if (worldWaypoints == null) throw new ArgumentNullException(nameof(worldWaypoints));
            moveOnParentPlane = false;
            CopyWaypoints(worldWaypoints);
        }

        /// <summary>路点是父节点本地坐标。Canvas 地图用这个，上下方向才和画面一致。</summary>
        public void SetLocalWaypoints(IReadOnlyList<Vector2> parentLocalWaypoints)
        {
            if (parentLocalWaypoints == null) throw new ArgumentNullException(nameof(parentLocalWaypoints));
            moveOnParentPlane = true;
            CopyWaypoints(parentLocalWaypoints);
        }

        private void CopyWaypoints(IReadOnlyList<Vector2> source)
        {
            waypoints.Clear();
            for (int i = 0; i < source.Count; i++) waypoints.Add(source[i]);
            nextWaypoint = 0;
            SkipReached();
        }

        public void Stop()
        {
            waypoints.Clear();
            nextWaypoint = 0;
        }

        private void Update()
        {
            if (!IsMoving) return;
            float remaining = StepBudget();
            Vector2 current = CurrentPoint();
            Vector2 moved = Vector2.zero;
            float tolerance = arrivalTolerance;
            while (remaining > 0f && nextWaypoint < waypoints.Count)
            {
                Vector2 destination = waypoints[nextWaypoint];
                Vector2 delta = destination - current;
                float distance = delta.magnitude;
                if (distance <= tolerance)
                {
                    nextWaypoint++;
                    continue;
                }
                if (distance <= remaining)
                {
                    moved += delta;
                    current = destination;
                    remaining -= distance;
                    nextWaypoint++;
                    continue;
                }
                Vector2 step = delta / distance * remaining;
                moved += step;
                current += step;
                remaining = 0f;
            }
            ApplyPoint(current);
            if (rotateTowardsMovement && moved.sqrMagnitude > 0.000001f)
            {
                float angle = Mathf.Atan2(moved.y, moved.x) * Mathf.Rad2Deg;
                Quaternion target = Quaternion.Euler(0f, 0f, angle);
                transform.rotation = Quaternion.RotateTowards(transform.rotation, target, turnSpeedDegrees * Time.deltaTime);
            }
            if (nextWaypoint >= waypoints.Count && waypoints.Count > 0)
            {
                waypoints.Clear();
                nextWaypoint = 0;
                OnArrived?.Invoke();
            }
        }

        private Vector2 CurrentPoint()
        {
            return moveOnParentPlane ? (Vector2)transform.localPosition : (Vector2)transform.position;
        }

        private void ApplyPoint(Vector2 point)
        {
            if (moveOnParentPlane)
                transform.localPosition = new Vector3(point.x, point.y, 0f);
            else
                transform.position = new Vector3(point.x, point.y, transform.position.z);
        }

        private float StepBudget()
        {
            float step = speed * Time.deltaTime;
            if (!moveOnParentPlane || transform.parent == null) return step;
            float scale = transform.parent.lossyScale.x;
            if (scale > 0.0001f && scale < 0.5f) return step / scale;
            Canvas canvas = GetComponentInParent<Canvas>();
            Camera cam = canvas != null ? canvas.worldCamera : null;
            if (cam == null && Camera.allCamerasCount > 0) cam = Camera.allCameras[0];
            if (canvas != null && cam != null && !cam.orthographic && cam.pixelHeight > 1 && canvas.planeDistance > 0.01f)
            {
                float worldPerPixel = 2f * canvas.planeDistance * Mathf.Tan(cam.fieldOfView * 0.5f * Mathf.Deg2Rad) / cam.pixelHeight;
                if (worldPerPixel > 0.0001f) return step / worldPerPixel;
            }
            return scale > 0.0001f ? step / scale : step;
        }

        private void SkipReached()
        {
            while (nextWaypoint < waypoints.Count &&
                   Vector2.Distance(CurrentPoint(), waypoints[nextWaypoint]) <= arrivalTolerance)
                nextWaypoint++;
            if (nextWaypoint >= waypoints.Count && waypoints.Count > 0)
            {
                waypoints.Clear();
                nextWaypoint = 0;
                OnArrived?.Invoke();
            }
        }
    }
}
