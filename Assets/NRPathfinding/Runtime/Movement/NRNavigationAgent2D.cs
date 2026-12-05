using System;
using UnityEngine;

namespace NRPathfinding
{
    /// <summary>
    /// 单个角色的寻路入口。多个角色可以共用同一个 Manager。
    /// 跟随器负责移动，这个组件负责请求和到达状态。
    /// MoveTo 先入队，本帧结束前按 Manager 的时间预算计算，避免上百个角色在同一帧里各搜一次。
    /// </summary>
    [DisallowMultipleComponent]
    [RequireComponent(typeof(NRPathFollower2D))]
    public sealed class NRNavigationAgent2D : MonoBehaviour, INRNavigationMoveClient
    {
        public enum NavigationState { Idle, Moving, Arrived, Failed, Stopped }

        [SerializeField] private NRNavigationManager2D navigation;
        [SerializeField] private bool stopOnDisable = true;
        private NRPathFollower2D follower;
        private int requestVersion;
        private NavigationState state = NavigationState.Idle;
        private Vector2 destination;

        public NRNavigationManager2D Navigation => navigation;
        public NRPathFollower2D Follower => follower;
        public NavigationState State => state;
        public bool IsMoving => follower != null && follower.IsMoving;
        public Vector2 Destination => destination;
        public int RequestVersion => requestVersion;
        public event Action<NRNavigationAgent2D> Arrived;
        public event Action<NRNavigationAgent2D> PathFailed;
        public event Action<NRNavigationAgent2D> Stopped;

        private void Awake() { follower = GetComponent<NRPathFollower2D>(); }
        private void OnEnable()
        {
            if (follower == null) follower = GetComponent<NRPathFollower2D>();
            follower.OnArrived += HandleFollowerArrived;
        }
        private void OnDisable()
        {
            requestVersion++;
            if (navigation != null && follower != null)
            {
                navigation.CancelScheduled(follower);
                navigation.ForgetWalking(follower);
            }
            if (follower != null)
            {
                follower.OnArrived -= HandleFollowerArrived;
                if (stopOnDisable) follower.Stop();
            }
            if (state == NavigationState.Moving) state = NavigationState.Stopped;
        }

        public void SetNavigation(NRNavigationManager2D manager) { navigation = manager; }

        public bool MoveTo(Vector2 worldDestination)
        {
            requestVersion++;
            destination = worldDestination;
            if (follower == null) follower = GetComponent<NRPathFollower2D>();
            if (navigation == null || !navigation.IsInitialized)
            {
                follower.Stop();
                state = NavigationState.Failed;
                PathFailed?.Invoke(this);
                return false;
            }
            // Cancel old motion before a new request. A failed new request must not
            // accidentally leave the agent following an obsolete destination.
            follower.Stop();
            bool accepted = navigation.ScheduleMove(follower, worldDestination, requestVersion, this);
            if (!accepted)
            {
                state = NavigationState.Failed;
                PathFailed?.Invoke(this);
                return false;
            }
            // 路点在本帧 LateUpdate 才装上。这里先记为移动中，失败回调会再改成 Failed。
            state = NavigationState.Moving;
            return true;
        }

        /// <summary>Manager 算完一条排队请求。过期的 ticket 直接丢掉。</summary>
        public void OnMoveResolved(int ticket, bool found)
        {
            if (ticket != requestVersion) return;
            if (state == NavigationState.Stopped) return;
            if (!found)
            {
                state = NavigationState.Failed;
                PathFailed?.Invoke(this);
                return;
            }
            if (state == NavigationState.Arrived) return;
            state = follower != null && follower.IsMoving ? NavigationState.Moving : NavigationState.Arrived;
            if (state == NavigationState.Arrived) Arrived?.Invoke(this);
        }

        public void Stop()
        {
            requestVersion++;
            if (follower == null) follower = GetComponent<NRPathFollower2D>();
            if (navigation != null) navigation.Stop(follower);
            else follower.Stop();
            state = NavigationState.Stopped;
            Stopped?.Invoke(this);
        }

        private void HandleFollowerArrived()
        {
            // Ignore stale callbacks after a Stop or a cancelled request.
            if (state == NavigationState.Stopped || state == NavigationState.Failed) return;
            state = NavigationState.Arrived;
            Arrived?.Invoke(this);
        }
    }
}
