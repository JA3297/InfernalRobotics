using System;
using System.Collections.Generic;
using System.Linq;

using UnityEngine;

using InfernalRobotics_v3.Command;
using InfernalRobotics_v3.Interfaces;

namespace InfernalRobotics_v3.IK
{
	[KSPAddon(KSPAddon.Startup.Flight, false)]
	public class NativeIKModule : MonoBehaviour, IIKModule
	{
		private class IKGroupState
		{
			public IServoGroup Group;
			public List<IServo> Servos = new List<IServo>();
			public Transform TargetTransform;
			public Vector3 TargetPosition;
			public Quaternion TargetRotation = Quaternion.identity;
			public bool LimitStep = true;
			public bool DirectMode = true;
			public bool ShowPosition;
			public int EndEffectorConnectorIndex;
		}

		private readonly Dictionary<IServoGroup, IKGroupState> _states = new Dictionary<IServoGroup, IKGroupState>();
		private IServoGroup _activeGroup;
		private static Transform _axisHelper;

		private void Start()
		{
			Controller.RegisterIKModule(this);
		}

		private void OnDestroy()
		{
			if(Controller._IKModule == this)
				Controller.RegisterIKModule(null);

			if(_axisHelper != null)
			{
				Destroy(_axisHelper.gameObject);
				_axisHelper = null;
			}
		}

		private void FixedUpdate()
		{
			if(_activeGroup == null)
				return;

			var state = GetOrCreateState(_activeGroup);
			if(state.DirectMode)
				SolveInternal(state, 2);
		}

		public void Reset()
		{
			_states.Clear();
			_activeGroup = null;
		}

		public bool SelectActiveGroup(IServoGroup g)
		{
			_activeGroup = g;
			if(g == null)
				return true;

			var state = GetOrCreateState(g);
			if(state.Servos.Count == 0)
				return false;

			var ee = GetEndEffectorTransform(state);
			state.TargetPosition = ee.position;
			state.TargetRotation = ee.rotation;
			return true;
		}

		public void SetLimiter(IServoGroup g, bool active)
		{
			GetOrCreateState(g).LimitStep = active;
		}

		public bool GetLimiter(IServoGroup g)
		{
			return GetOrCreateState(g).LimitStep;
		}

		public void SetDirectMode(IServoGroup g, bool active)
		{
			GetOrCreateState(g).DirectMode = active;
		}

		public bool GetDirectMode(IServoGroup g)
		{
			return GetOrCreateState(g).DirectMode;
		}

		public void Relax(IServoGroup g, int factor)
		{
			foreach(var servo in g.Servos)
				servo.SetRelaxMode(Mathf.Clamp01(factor / 100f));
		}

		public void SelectEndEffector(IServoGroup g)
		{
			var state = GetOrCreateState(g);
			var connectors = GetConnectorCandidates(state);
			if(connectors.Count == 0)
				return;
			state.EndEffectorConnectorIndex = (state.EndEffectorConnectorIndex + 1) % connectors.Count;
		}

		public void SetShowPosition(IServoGroup g, bool show)
		{
			GetOrCreateState(g).ShowPosition = show;
		}

		public bool GetShowPosition(IServoGroup g)
		{
			return GetOrCreateState(g).ShowPosition;
		}

		public void Action1(IServoGroup g)
		{
			var state = GetOrCreateState(g);
			var ee = GetEndEffectorTransform(state);
			state.TargetPosition = ee.position;
			state.TargetRotation = ee.rotation;
		}

		public void Action2(IServoGroup g)
		{
			Solve(g);
		}

		public void SetTargetPosition(IServoGroup g, Vector3 worldPosition)
		{
			GetOrCreateState(g).TargetPosition = worldPosition;
		}

		public void SetTargetRotation(IServoGroup g, Quaternion worldRotation)
		{
			GetOrCreateState(g).TargetRotation = worldRotation;
		}

		public void SetTargetTransform(IServoGroup g, Transform worldTarget)
		{
			GetOrCreateState(g).TargetTransform = worldTarget;
		}

		public Vector3 GetTargetPosition(IServoGroup g)
		{
			return GetOrCreateState(g).TargetPosition;
		}

		public Quaternion GetTargetRotation(IServoGroup g)
		{
			return GetOrCreateState(g).TargetRotation;
		}

		public void Solve(IServoGroup g)
		{
			SolveInternal(GetOrCreateState(g), 5);
		}

		private IKGroupState GetOrCreateState(IServoGroup g)
		{
			IKGroupState state;
			if(!_states.TryGetValue(g, out state))
			{
				state = new IKGroupState { Group = g };
				_states.Add(g, state);
				RefreshServos(state);
			}

			if(state.Servos.Count != g.Servos.Count)
				RefreshServos(state);

			if(state.TargetTransform != null)
			{
				state.TargetPosition = state.TargetTransform.position;
				state.TargetRotation = state.TargetTransform.rotation;
			}

			return state;
		}

		private static void RefreshServos(IKGroupState state)
		{
			state.Servos = state.Group.Servos.Where(s => !s.IsFreeMoving && s.IsServo).ToList();
			state.EndEffectorConnectorIndex = 0;
		}

		private void SolveInternal(IKGroupState state, int iterations)
		{
			if(state.Servos.Count == 0)
				return;

			for(var iter = 0; iter < iterations; iter++)
			{
				for(var i = state.Servos.Count - 1; i >= 0; i--)
				{
					var servo = state.Servos[i];
					var axis = GetServoAxis(servo);
					var pivot = servo.HostPart.transform.position;
					var endPos = GetEndEffectorTransform(state).position;

					if(servo.IsRotational)
					{
						var toEnd = Vector3.ProjectOnPlane(endPos - pivot, axis);
						var toTarget = Vector3.ProjectOnPlane(state.TargetPosition - pivot, axis);
						if((toEnd.sqrMagnitude < 1e-5f) || (toTarget.sqrMagnitude < 1e-5f))
							continue;

						var delta = Vector3.SignedAngle(toEnd, toTarget, axis);
						MoveServo(servo, servo.CommandedPosition + delta, state.LimitStep);
					}
					else
					{
						var delta = Vector3.Dot(state.TargetPosition - endPos, axis);
						MoveServo(servo, servo.CommandedPosition + delta, state.LimitStep);
					}
				}
			}

			ApplyOrientationPass(state);
			DrawTargetIfNeeded(state);
		}

		private static void MoveServo(IServo servo, float targetPosition, bool limited)
		{
			var min = servo.IsLimited ? servo.MinPositionLimit : servo.MinPosition;
			var max = servo.IsLimited ? servo.MaxPositionLimit : servo.MaxPosition;
			var clamped = Mathf.Clamp(targetPosition, min, max);
			var speed = limited ? servo.DefaultSpeed : Mathf.Max(servo.DefaultSpeed, servo.MaxSpeed);
			servo.MoveTo(clamped, speed);
		}

		private static Vector3 GetServoAxis(IServo servo)
		{
			if(_axisHelper == null)
			{
				var go = new GameObject("IKAxisHelper");
				go.hideFlags = HideFlags.HideAndDontSave;
				_axisHelper = go.transform;
			}

			servo.DoTransformStuff(_axisHelper);
			return _axisHelper.forward.normalized;
		}

		private static List<Transform> GetConnectorCandidates(IKGroupState state)
		{
			var candidates = new List<Transform>();
			if(state.Servos.Count == 0)
				return candidates;

			var part = state.Servos[state.Servos.Count - 1].HostPart;
			candidates.Add(part.transform);
			foreach(var node in part.attachNodes)
			{
				if(node == null)
					continue;
				if(node.nodeTransform != null)
					candidates.Add(node.nodeTransform);
			}
			return candidates;
		}

		private static Transform GetEndEffectorTransform(IKGroupState state)
		{
			var connectors = GetConnectorCandidates(state);
			if(connectors.Count == 0)
				return state.Servos[state.Servos.Count - 1].HostPart.transform;

			state.EndEffectorConnectorIndex = Mathf.Clamp(state.EndEffectorConnectorIndex, 0, connectors.Count - 1);
			return connectors[state.EndEffectorConnectorIndex];
		}

		private static void ApplyOrientationPass(IKGroupState state)
		{
			var end = GetEndEffectorTransform(state);
			var error = state.TargetRotation * Quaternion.Inverse(end.rotation);
			float angle;
			Vector3 axis;
			error.ToAngleAxis(out angle, out axis);
			if(angle > 180f)
				angle -= 360f;

			if(Mathf.Abs(angle) < 0.5f)
				return;

			for(var i = state.Servos.Count - 1; i >= 0; i--)
			{
				var servo = state.Servos[i];
				if(!servo.IsRotational)
					continue;

				var servoAxis = GetServoAxis(servo);
				var influence = Vector3.Dot(axis.normalized, servoAxis);
				if(Mathf.Abs(influence) < 0.05f)
					continue;

				MoveServo(servo, servo.CommandedPosition + (angle * influence * 0.2f), true);
			}
		}

		private static void DrawTargetIfNeeded(IKGroupState state)
		{
			if(!state.ShowPosition)
				return;

			var end = GetEndEffectorTransform(state);
			Debug.DrawLine(end.position, state.TargetPosition, Color.cyan, Time.fixedDeltaTime, false);
		}
	}
}
